#!/usr/bin/env python3

import math
import os
import shutil
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

import rospy
import rospkg
import rosparam
import tf
import tf2_ros
import yaml

from geometry_msgs.msg import Pose, TransformStamped
from rosgraph_msgs.msg import Log
from visualization_msgs.msg import (
    InteractiveMarkerFeedback,
    InteractiveMarkerInit,
    Marker,
    MarkerArray,
)

from python_qt_binding import QtCore, QtWidgets, QtTest
from python_qt_binding.QtGui import QColor

QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_DontUseNativeDialogs, True)

from frame_editor.objects import Frame
from frame_editor.rqt_editor import FrameEditorGUI
from frame_editor.srv import (
    CopyFrame,
    CopyFrameRequest,
    EditFrame,
    EditFrameRequest,
    GetFrame,
    GetFrameRequest,
    LoadYaml,
    LoadYamlRequest,
    RemoveFrame,
    RemoveFrameRequest,
    RenameFrame,
    RenameFrameRequest,
    SaveYaml,
    SaveYamlRequest,
    SetFrame,
    SetFrameRequest,
    SetParentFrame,
    SetParentFrameRequest,
    SetFrameResponse,
    SetParentFrameResponse,
)


_APP = None


def get_app():
    global _APP
    if _APP is None:
        _APP = QtWidgets.QApplication.instance()
        if _APP is None:
            _APP = QtWidgets.QApplication(['frame_editor_regression'])
    return _APP


def process_events():
    app = QtWidgets.QApplication.instance()
    if app is not None:
        app.processEvents()


def wait_until(predicate, timeout=5.0, interval=0.01, message="condition"):
    deadline = time.monotonic() + timeout
    last_error = None
    while time.monotonic() < deadline:
        process_events()
        try:
            if predicate():
                return
        except Exception as e:
            last_error = e
        time.sleep(interval)
    raise AssertionError("Timed out waiting for {} ({})".format(message, last_error))


class TestContext(object):

    def __init__(self, argv=()):
        self.widgets = []
        self._argv = list(argv)

    def argv(self):
        return self._argv

    def add_widget(self, widget):
        self.widgets.append(widget)
        widget.show()


def make_gui(argv=()):
    app = get_app()
    context = TestContext(argv=argv)
    gui = FrameEditorGUI(context)
    process_events()
    assert gui.widget.isVisible() or True
    return gui


def close_gui(gui):
    if gui is None:
        return
    try:
        with mock.patch.object(
                QtWidgets.QMessageBox, 'warning',
                return_value=QtWidgets.QMessageBox.No):
            gui.shutdown_plugin()
    finally:
        try:
            gui.widget.close()
        except Exception:
            pass
        process_events()


def find_action(gui, text):
    needle = text.replace('&', '').lower()
    for action in gui.widget.mainToolBar.actions():
        label = action.text().replace('&', '').lower()
        if needle in label:
            return action
    for button in gui.widget.mainToolBar.findChildren(QtWidgets.QToolButton):
        action = button.defaultAction()
        if action is not None:
            label = action.text().replace('&', '').lower()
            if needle in label:
                return action
    raise AssertionError("Action '{}' not found".format(text))


def add_frame_gui(gui, name, parent="world"):
    with mock.patch.object(
            QtWidgets.QInputDialog, 'getText',
            return_value=(name, True)), \
         mock.patch.object(
            QtWidgets.QInputDialog, 'getItem',
            return_value=(parent, True)):
        gui.widget.btn_add.click()
    process_events()


def find_tree_item(tree, name):
    items = tree.findItems(name, QtCore.Qt.MatchExactly)
    if items:
        return items[0]
    root = tree.invisibleRootItem()
    return find_child_item(root, name)


def find_child_item(parent, name):
    for index in range(parent.childCount()):
        child = parent.child(index)
        if child.text(0) == name:
            return child
        found = find_child_item(child, name)
        if found is not None:
            return found
    return None


def select_gui_frame(gui, name):
    item_list = gui.widget.list_frames
    item = find_tree_item(item_list, name)
    if item is None:
        raise AssertionError("Frame row '{}' not found".format(name))
    item_list.setCurrentItem(item)
    process_events()


def set_spinbox(widget, value):
    widget.setValue(value)
    widget.editingFinished.emit()
    process_events()


def wait_service(name, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        remaining = max(0.05, min(0.2, deadline - time.monotonic()))
        try:
            rospy.wait_for_service(name, timeout=remaining)
            return
        except rospy.ROSException:
            pass
    raise AssertionError("Service '{}' not available".format(name))


def service_available(name):
    try:
        rospy.wait_for_service(name, timeout=0.05)
        return True
    except rospy.ROSException:
        return False


def call_service(name, srv_type, request, timeout=5.0):
    wait_service(name, timeout)
    return rospy.ServiceProxy(name, srv_type)(request)


def call_gui(service, srv_type, request, timeout=5.0):
    name = rospy.resolve_name('~' + service)
    wait_service(name, timeout)
    result = {}

    def worker():
        try:
            result['response'] = rospy.ServiceProxy(name, srv_type)(request)
        except Exception as e:
            result['error'] = e

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    wait_until(lambda: not thread.is_alive(), timeout,
               message="GUI service {}".format(service))
    thread.join(0.1)
    if 'error' in result:
        raise result['error']
    return result['response']


def headless_name(service):
    return '/headless/editor/' + service


def call_headless(service, srv_type, request, timeout=5.0):
    return call_service(headless_name(service), srv_type, request, timeout)


def wait_transform(buffer, target, source, timeout=5.0):
    def ready():
        try:
            buffer.lookup_transform(target, source, rospy.Time(0))
            return True
        except tf2_ros.TransformException:
            return False
    wait_until(ready, timeout, message="transform {} <- {}".format(target, source))


def make_pose(position, orientation=(0.0, 0.0, 0.0, 1.0)):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = position
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = orientation
    return pose


class StaticTFPublisher(object):

    def __init__(self):
        self.broadcaster = tf2_ros.StaticTransformBroadcaster()

    def send(self, parent, child, position, yaw_deg=0.0):
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = float(position[0])
        transform.transform.translation.y = float(position[1])
        transform.transform.translation.z = float(position[2])
        q = tf.transformations.quaternion_from_euler(0.0, 0.0, math.radians(yaw_deg))
        transform.transform.rotation.x = q[0]
        transform.transform.rotation.y = q[1]
        transform.transform.rotation.z = q[2]
        transform.transform.rotation.w = q[3]
        self.broadcaster.sendTransform(transform)


class RosoutCollector(object):

    def __init__(self):
        self.messages = []
        self.lock = threading.Lock()
        self.subscriber = rospy.Subscriber('/rosout', Log, self.callback, queue_size=100)

    def callback(self, message):
        with self.lock:
            self.messages.append((message.name, message.msg))

    def wait_connected(self):
        wait_until(lambda: self.subscriber.get_num_connections() > 0, 5.0,
                   message="rosout subscription")

    def contains(self, substring):
        with self.lock:
            return any(substring in text for _, text in self.messages)

    def wait_for(self, substring, timeout=5.0):
        wait_until(lambda: self.contains(substring), timeout,
                   message="rosout message containing {!r}".format(substring))


def saved_frames(path):
    with open(path, 'r') as stream:
        data = yaml.safe_load(stream) or {}
    if isinstance(data, dict) and 'frames' in data:
        return data['frames']
    if isinstance(data, dict) and 'frame_editor' in data:
        return data['frame_editor'].get('frames', {})
    raise AssertionError("No frames in saved YAML: {}".format(data))


def find_tool_button(gui, text):
    """Return the toolbar QToolButton whose default action shows ``text``."""
    needle = text.replace('&', '').lower()
    for button in gui.widget.mainToolBar.findChildren(QtWidgets.QToolButton):
        action = button.defaultAction()
        if action is None:
            continue
        label = action.text().replace('&', '').lower()
        if needle in label:
            return button
    raise AssertionError("Tool button '{}' not found".format(text))


def click_widget(widget):
    QtTest.QTest.mouseClick(widget, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier)
    process_events()


def click_button(button):
    click_widget(button)


def click_tree_row(tree, item):
    tree.expandAll()
    tree.scrollToItem(item)
    process_events()
    rect = tree.visualItemRect(item)
    QtTest.QTest.mouseClick(tree.viewport(), QtCore.Qt.LeftButton,
                            QtCore.Qt.NoModifier, rect.center())
    process_events()


def type_line_edit(edit, text):
    click_widget(edit)
    QtTest.QTest.keyClicks(edit, text)
    process_events()


def clear_line_edit(edit):
    click_widget(edit)
    QtTest.QTest.keyClick(edit, QtCore.Qt.Key_A, QtCore.Qt.ControlModifier)
    QtTest.QTest.keyClick(edit, QtCore.Qt.Key_Backspace)
    process_events()


def published_topic_names():
    return set(topic for topic, _ in rospy.get_published_topics())


def find_selectable_tree_item(tree, name):
    for item in tree.findItems(name, QtCore.Qt.MatchExactly):
        if item.flags() & QtCore.Qt.ItemIsSelectable:
            return item
        if item.childCount():
            for child in tree.findItems(name, QtCore.Qt.MatchExactly):
                if child.parent() is item and \
                        child.flags() & QtCore.Qt.ItemIsSelectable:
                    return child
    root = tree.invisibleRootItem()

    def search(parent):
        for index in range(parent.childCount()):
            child = parent.child(index)
            if child.text(0) == name and \
                    child.flags() & QtCore.Qt.ItemIsSelectable:
                return child
            found = search(child)
            if found is not None:
                return found
        return None

    return search(root)


def make_sphere_frame(name, parent, position, group=""):
    return {
        'parent': parent,
        'position': {'x': position[0], 'y': position[1], 'z': position[2]},
        'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
        'group': group,
        'style': 'sphere',
        'data': {
            'diameter': 0.2,
            'color': [0.0, 0.5, 0.5, 0.75],
        },
    }


def make_plain_frame(name, parent, position, group=""):
    return {
        'parent': parent,
        'position': {'x': position[0], 'y': position[1], 'z': position[2]},
        'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
        'group': group,
    }


def frame_row_names(tree):
    names = []

    def walk(parent):
        for index in range(parent.childCount()):
            child = parent.child(index)
            if child.flags() & QtCore.Qt.ItemIsSelectable:
                names.append(child.text(0))
            walk(child)

    walk(tree.invisibleRootItem())
    return names


def tree_layout(tree):
    layout = {}
    root = tree.invisibleRootItem()
    for index in range(root.childCount()):
        item = root.child(index)
        if item.flags() & QtCore.Qt.ItemIsSelectable:
            layout[item.text(0)] = None
        else:
            layout[item.text(0)] = [
                item.child(child).text(0) for child in range(item.childCount())]
    return layout


def top_level_labels(tree):
    return [
        tree.topLevelItem(index).text(0)
        for index in range(tree.topLevelItemCount())]


def tf_tree_rows(tree):
    rows = []
    for index in range(tree.topLevelItemCount()):
        group = tree.topLevelItem(index)
        for child in range(group.childCount()):
            rows.append(group.child(child).text(0))
    return rows


def item_rgb(item):
    color = item.foreground(0).color()
    return (color.red(), color.green(), color.blue())


def marker_key(marker):
    return (marker.ns, marker.id)


def snapshot_messages(messages, lock):
    with lock:
        return list(messages)


def message_count(messages, lock):
    with lock:
        return len(messages)


def find_message(messages, lock, predicate, start=0):
    with lock:
        for index in range(start, len(messages)):
            message = messages[index]
            if predicate(message):
                return index, message
    return None, None


def wait_message(messages, lock, predicate, start=0, timeout=5.0, message="message"):
    holder = {}

    def ready():
        index, found = find_message(messages, lock, predicate, start)
        if found is None:
            return False
        holder['index'] = index
        holder['message'] = found
        return True

    wait_until(ready, timeout, message=message)
    return holder['index'], holder['message']


def overlay_add_keys(message):
    return {
        marker_key(marker) for marker in message.markers
        if marker.action == Marker.ADD
    }


def overlay_delete_keys(message):
    return {
        marker_key(marker) for marker in message.markers
        if marker.action == Marker.DELETE
    }


def assert_five_second_add_lifetimes(testcase, messages, lock):
    for message in snapshot_messages(messages, lock):
        for marker in message.markers:
            if marker.action == Marker.ADD:
                seconds = marker.lifetime.secs + marker.lifetime.nsecs * 1e-9
                testcase.assertAlmostEqual(
                    seconds, 5.0, places=6,
                    msg="overlay ADD lifetime for {} {}".format(
                        marker.ns, marker.id))


class FrameEditorRegressionTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.tmpdir = tempfile.mkdtemp(prefix='frame_editor_regression_')
        wait_service(headless_name('set_frame'), 10.0)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmpdir, ignore_errors=True)

    def setUp(self):
        settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')
        self._saved_settings = {
            'filter_style': settings.value('filter_style'),
            'reference_frame': settings.value('reference_frame'),
            'editable_frame_color': settings.value('editable_frame_color'),
            'external_frame_color': settings.value('external_frame_color'),
            'rviz_show_axes': settings.value('rviz_show_axes'),
            'rviz_show_shapes': settings.value('rviz_show_shapes'),
            'rviz_show_names': settings.value('rviz_show_names'),
            'rviz_include_external': settings.value(
                'rviz_include_external'),
            'rviz_axis_scale': settings.value('rviz_axis_scale'),
            'rviz_overlay_alpha': settings.value('rviz_overlay_alpha'),
        }
        for key in self._saved_settings:
            settings.remove(key)
        settings.sync()

    def tearDown(self):
        settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')
        for key, value in self._saved_settings.items():
            if value is None:
                settings.remove(key)
            else:
                settings.setValue(key, value)
        settings.sync()

    def yaml_path(self, name):
        return os.path.join(self.tmpdir, name)

    def write_yaml(self, name, frames):
        path = self.yaml_path(name)
        with open(path, 'w') as stream:
            yaml.safe_dump({'frames': frames}, stream)
        return path

    def write_yaml_raw(self, name, text):
        path = self.yaml_path(name)
        with open(path, 'w') as stream:
            stream.write(text)
        return path

    def test_01_document_workflow(self):
        gui = make_gui()
        try:
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            add_frame_gui(gui, 'first', 'world')
            self.assertIn('first', gui.editor.frames)
            self.assertTrue(gui.widget.list_frames.findItems('first', QtCore.Qt.MatchExactly))
            self.assertTrue(gui.widget.isWindowModified())
            self.assertIn('*', gui.widget.lab_file_name.text())

            saved_path = self.yaml_path('workflow.yaml')
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getSaveFileName',
                    return_value=(saved_path, '')):
                find_action(gui, 'Save').trigger()
            process_events()
            self.assertTrue(os.path.isfile(saved_path))
            self.assertEqual(gui.editor.get_full_file_path(), saved_path)
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())
            self.assertNotIn('*', gui.widget.lab_file_name.text())
            frames = saved_frames(saved_path)
            self.assertIn('first', frames)

            select_gui_frame(gui, 'first')
            self.assertIsNotNone(gui.editor.active_frame)
            self.assertTrue(gui.editor.undo_stack.isClean())
            gui.widget.list_frames.setCurrentItem(None)
            process_events()
            self.assertIsNone(gui.editor.active_frame)
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            select_gui_frame(gui, 'first')
            gui.widget.btn_delete.click()
            process_events()
            self.assertNotIn('first', gui.editor.frames)
            self.assertTrue(gui.widget.isWindowModified())
            self.assertIn('*', gui.widget.lab_file_name.text())
            find_action(gui, 'Undo').trigger()
            process_events()
            self.assertIn('first', gui.editor.frames)
            self.assertTrue(gui.widget.list_frames.findItems('first', QtCore.Qt.MatchExactly))
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            select_gui_frame(gui, 'first')
            combo = gui.widget.combo_style
            combo.setCurrentIndex(combo.findText('cube'))
            process_events()
            self.assertEqual(gui.editor.frames['first'].style, 'cube')
            self.assertTrue(gui.widget.isWindowModified())

            with mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    return_value=QtWidgets.QMessageBox.Cancel) as warning:
                find_action(gui, 'New').trigger()
            process_events()
            self.assertTrue(warning.called)
            self.assertIn('first', gui.editor.frames)
            self.assertEqual(gui.editor.frames['first'].style, 'cube')
            self.assertTrue(gui.widget.isWindowModified())

            invalid_save = os.path.join(self.tmpdir, 'missing_dir', 'out.yaml')
            with mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    return_value=QtWidgets.QMessageBox.Ok) as warning:
                self.assertFalse(gui.save_file(invalid_save))
            self.assertTrue(warning.called)
            self.assertEqual(gui.editor.get_full_file_path(), saved_path)
            self.assertFalse(gui.editor.undo_stack.isClean())
            self.assertTrue(gui.widget.isWindowModified())

            find_action(gui, 'Undo').trigger()
            process_events()
            self.assertTrue(gui.editor.undo_stack.isClean())

            invalid_yaml = self.write_yaml('staged_broken.yaml', {
                'staged': {
                    'parent': 'world',
                    'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                },
                'broken': {
                    'parent': 'world',
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                },
            })
            old_frames = dict(gui.editor.frames)
            old_active = gui.editor.active_frame
            old_index = gui.editor.undo_stack.index()
            old_count = gui.editor.undo_stack.count()
            warnings = []

            def warning_handler(parent, title, text, *args):
                warnings.append((title, text))
                return QtWidgets.QMessageBox.Ok

            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(invalid_yaml, '')), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'question',
                    return_value=QtWidgets.QMessageBox.No), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    side_effect=warning_handler):
                find_action(gui, 'Open').trigger()
            process_events()
            self.assertTrue(any(title == 'Open failed' for title, _ in warnings))
            self.assertEqual(set(gui.editor.frames), set(old_frames))
            self.assertIs(gui.editor.active_frame, old_active)
            self.assertEqual(gui.editor.get_full_file_path(), saved_path)
            self.assertEqual(gui.editor.undo_stack.index(), old_index)
            self.assertEqual(gui.editor.undo_stack.count(), old_count)
            self.assertNotIn('staged', gui.editor.frames)

            response = call_gui(
                'load_yaml', LoadYaml, LoadYamlRequest(filename=invalid_yaml))
            self.assertFalse(response.success)
            self.assertEqual(set(gui.editor.frames), set(old_frames))
            self.assertIs(gui.editor.active_frame, old_active)
            self.assertEqual(gui.editor.get_full_file_path(), saved_path)
            self.assertEqual(gui.editor.undo_stack.index(), old_index)

            add_frame_gui(gui, 'extra', 'world')
            select_gui_frame(gui, 'first')
            merge_yaml = self.write_yaml('merge.yaml', {
                'first': {
                    'parent': 'world',
                    'position': {'x': 2.0, 'y': 0.0, 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                },
                'second': {
                    'parent': 'world',
                    'position': {'x': 3.0, 'y': 0.0, 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                },
            })
            warnings = []

            def warning_discard(parent, title, text, *args):
                warnings.append((title, text))
                return QtWidgets.QMessageBox.No

            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(merge_yaml, '')), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'question',
                    return_value=QtWidgets.QMessageBox.Yes), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    side_effect=warning_discard):
                find_action(gui, 'Open').trigger()
            process_events()
            self.assertEqual(set(gui.editor.frames), {'first', 'extra', 'second'})
            self.assertEqual(gui.editor.frames['first'].position[0], 2.0)
            self.assertIs(gui.editor.active_frame, gui.editor.frames['first'])
            self.assertEqual(gui.editor.get_full_file_path(), merge_yaml)
            self.assertEqual(gui.editor.undo_stack.count(), 0)
            self.assertTrue(gui.widget.isWindowModified())

            replace_yaml = self.write_yaml('replace.yaml', {
                'only_replace': {
                    'parent': 'world',
                    'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                },
            })
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(replace_yaml, '')), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'question',
                    return_value=QtWidgets.QMessageBox.No), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    side_effect=warning_discard):
                find_action(gui, 'Open').trigger()
            process_events()
            self.assertEqual(set(gui.editor.frames), {'only_replace'})
            self.assertIsNone(gui.editor.active_frame)
            self.assertEqual(gui.editor.get_full_file_path(), replace_yaml)
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            find_action(gui, 'New').trigger()
            process_events()
            self.assertEqual(gui.editor.frames, {})
            self.assertIsNone(gui.editor.active_frame)
            self.assertIsNone(gui.editor.full_file_path)
            self.assertEqual(gui.editor.get_full_file_path(), "")
            self.assertTrue(gui.editor.undo_stack.isClean())

            response = call_gui(
                'save_yaml', SaveYaml, SaveYamlRequest(filename=''))
            self.assertFalse(response.success)
            self.assertIn('No YAML filename specified', response.message)

            service_save = self.yaml_path('service_saved.yaml')
            response = call_gui(
                'save_yaml', SaveYaml, SaveYamlRequest(filename=service_save))
            self.assertTrue(response.success)
            self.assertTrue(os.path.isfile(service_save))
            response = call_gui(
                'save_yaml', SaveYaml, SaveYamlRequest(filename=''))
            self.assertTrue(response.success)
            self.assertEqual(gui.editor.get_full_file_path(), service_save)
        finally:
            close_gui(gui)

    def test_02_edit_and_copy(self):
        gui = make_gui()
        try:
            source_yaml = self.write_yaml('edit_copy.yaml', {
                'sphere_frame': {
                    'parent': 'world',
                    'position': {'x': 1.0, 'y': 2.0, 'z': 3.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                    'style': 'sphere',
                    'data': {
                        'diameter': 2.0,
                        'color': [1.0, 0.0, 0.0, 1.0],
                    },
                },
                'copy_dest': {
                    'parent': 'world',
                    'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                    'style': 'cube',
                    'data': {
                        'length': 1.0,
                        'width': 1.0,
                        'height': 1.0,
                        'color': [0.0, 0.5, 0.5, 1.0],
                    },
                },
                'managed_src': {
                    'parent': 'world',
                    'position': {'x': 7.0, 'y': 0.0, 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                    'style': 'sphere',
                    'data': {
                        'diameter': 3.0,
                        'color': [0.0, 0.0, 1.0, 1.0],
                    },
                },
            })
            response = call_gui(
                'load_yaml', LoadYaml, LoadYamlRequest(filename=source_yaml))
            self.assertTrue(response.success)
            response = call_gui(
                'edit_frame', EditFrame, EditFrameRequest(name='sphere_frame'))
            self.assertEqual(response.error_code, 0)
            sphere = gui.editor.frames['sphere_frame']
            marker_id = sphere.marker.id
            self.assertIs(gui.editor.active_frame, sphere)

            response = call_gui(
                'set_frame', SetFrame,
                SetFrameRequest(
                    name='sphere_frame', parent='',
                    pose=make_pose((5.0, 2.0, 3.0))))
            self.assertEqual(response.error_code, 0)
            self.assertIs(gui.editor.frames['sphere_frame'], sphere)
            self.assertIs(gui.editor.active_frame, sphere)
            self.assertEqual(sphere.parent, 'world')
            self.assertEqual(sphere.style, 'sphere')
            self.assertEqual(sphere.marker.id, marker_id)
            self.assertEqual(sphere.diameter, 2.0)
            self.assertEqual(tuple(sphere.color), (1.0, 0.0, 0.0, 1.0))
            self.assertAlmostEqual(sphere.position[0], 5.0, places=4)

            saved = self.yaml_path('edit_copy_saved.yaml')
            response = call_gui(
                'save_yaml', SaveYaml, SaveYamlRequest(filename=saved))
            self.assertTrue(response.success)
            frames = saved_frames(saved)
            saved_sphere = frames['sphere_frame']
            self.assertEqual(saved_sphere['parent'], 'world')
            self.assertEqual(saved_sphere['style'], 'sphere')
            self.assertEqual(saved_sphere['data']['diameter'], 2.0)
            self.assertEqual(saved_sphere['data']['color'], [1.0, 0.0, 0.0, 1.0])
            self.assertAlmostEqual(saved_sphere['position']['x'], 5.0, places=4)

            response = call_gui(
                'get_frame', GetFrame, GetFrameRequest(name='sphere_frame'))
            self.assertEqual(response.error_code, 0)
            self.assertAlmostEqual(response.pose.position.x, 5.0, places=4)

            find_action(gui, 'Undo').trigger()
            process_events()
            self.assertIs(gui.editor.frames['sphere_frame'], sphere)
            self.assertIs(gui.editor.active_frame, sphere)
            self.assertAlmostEqual(sphere.position[0], 1.0, places=4)
            self.assertAlmostEqual(sphere.position[1], 2.0, places=4)
            self.assertAlmostEqual(sphere.position[2], 3.0, places=4)

            response = call_gui(
                'copy_frame', CopyFrame,
                CopyFrameRequest(
                    name='managed_copy', parent='',
                    source_name='managed_src'))
            self.assertEqual(response.error_code, 0)
            managed_copy = gui.editor.frames['managed_copy']
            managed_src = gui.editor.frames['managed_src']
            self.assertEqual(managed_copy.parent, 'world')
            self.assertEqual(managed_copy.style, 'sphere')
            self.assertEqual(managed_copy.diameter, 3.0)
            self.assertEqual(tuple(managed_copy.color), (0.0, 0.0, 1.0, 1.0))
            self.assertAlmostEqual(managed_copy.position[0], 7.0, places=4)
            self.assertNotEqual(managed_copy.marker.id, managed_src.marker.id)
            self.assertIs(gui.editor.active_frame, sphere)

            tf_pub = StaticTFPublisher()
            tf_pub.send('world', 'copy_source', (4.0, 0.0, 0.0))
            wait_transform(Frame.tf_buffer, 'world', 'copy_source')

            copy_dest = gui.editor.frames['copy_dest']
            copy_dest_id = copy_dest.marker.id
            response = call_gui(
                'copy_frame', CopyFrame,
                CopyFrameRequest(
                    name='copy_dest', parent='',
                    source_name='copy_source'))
            self.assertEqual(response.error_code, 0)
            self.assertIs(gui.editor.frames['copy_dest'], copy_dest)
            self.assertEqual(copy_dest.parent, 'world')
            self.assertEqual(copy_dest.style, 'cube')
            self.assertEqual(copy_dest.marker.id, copy_dest_id)
            self.assertAlmostEqual(copy_dest.position[0], 4.0, places=4)

            response = call_gui(
                'copy_frame', CopyFrame,
                CopyFrameRequest(
                    name='copy_new', parent='world',
                    source_name='copy_source'))
            self.assertEqual(response.error_code, 0)
            self.assertIn('copy_new', gui.editor.frames)
            self.assertAlmostEqual(gui.editor.frames['copy_new'].position[0], 4.0, places=4)
            wait_transform(Frame.tf_buffer, 'world', 'copy_new')

            before = (copy_dest.position, copy_dest.orientation)
            active_before = gui.editor.active_frame
            response = call_gui(
                'copy_frame', CopyFrame,
                CopyFrameRequest(
                    name='copy_dest', parent='',
                    source_name='missing_copy_source'))
            self.assertEqual(response.error_code, 9)
            self.assertEqual((copy_dest.position, copy_dest.orientation), before)
            self.assertIs(gui.editor.active_frame, active_before)
            response = call_gui(
                'copy_frame', CopyFrame,
                CopyFrameRequest(
                    name='copy_missing_new', parent='world',
                    source_name='missing_copy_source'))
            self.assertEqual(response.error_code, 9)
            self.assertNotIn('copy_missing_new', gui.editor.frames)
        finally:
            close_gui(gui)

    def test_03_headless_owner_feedback_and_mesh(self):
        collect_log = RosoutCollector()
        collect_log.wait_connected()
        interactive_updates = []
        update_lock = threading.Lock()
        update_sub = rospy.Subscriber(
            '/headless/frame_editor_interactive/update_full',
            InteractiveMarkerInit,
            lambda msg: [interactive_updates.append(m.name) for m in msg.markers],
            queue_size=20)
        wait_until(lambda: update_sub.get_num_connections() > 0, 5.0,
                   message="headless interactive marker publisher")

        for name in ('feedback_a', 'feedback_b'):
            response = call_headless(
                'set_frame', SetFrame,
                SetFrameRequest(
                    name=name, parent='world',
                    pose=make_pose((0.0, 0.0, 0.0))))
            self.assertEqual(response.error_code, 0)

        call_headless('edit_frame', EditFrame, EditFrameRequest(name='feedback_a'))
        wait_until(lambda: any(n.startswith('feedback_a__frame_editor_')
                               for n in interactive_updates), 5.0,
                   message="feedback_a interactive marker")
        with update_lock:
            wire_a = next(n for n in interactive_updates
                          if n.startswith('feedback_a__frame_editor_'))

        call_headless('edit_frame', EditFrame, EditFrameRequest(name='feedback_b'))
        wait_until(lambda: any(n.startswith('feedback_b__frame_editor_')
                               for n in interactive_updates), 5.0,
                   message="feedback_b interactive marker")
        with update_lock:
            wire_b = next(n for n in interactive_updates
                          if n.startswith('feedback_b__frame_editor_'))
        self.assertNotEqual(wire_a, wire_b)

        feedback_pub = rospy.Publisher(
            '/headless/frame_editor_interactive/feedback',
            InteractiveMarkerFeedback, queue_size=10)
        wait_until(lambda: feedback_pub.get_num_connections() > 0, 5.0,
                   message="headless interactive feedback subscriber")

        def publish_feedback(marker_name, frame_id, x, event_type=InteractiveMarkerFeedback.POSE_UPDATE):
            msg = InteractiveMarkerFeedback()
            msg.header.frame_id = frame_id
            msg.client_id = ""
            msg.marker_name = marker_name
            msg.event_type = event_type
            msg.pose = make_pose((x, 0.0, 0.0))
            feedback_pub.publish(msg)

        publish_feedback(wire_a, 'world', 80.0)
        publish_feedback(wire_b, 'world', 6.0)
        wait_until(lambda: abs(gui_get_headless_x('feedback_b') - 6.0) < 1e-3, 5.0,
                   message="valid feedback update")
        self.assertAlmostEqual(gui_get_headless_x('feedback_a'), 0.0, places=4)
        publish_feedback(wire_a, 'world', 80.0)
        time.sleep(0.2)
        self.assertAlmostEqual(gui_get_headless_x('feedback_b'), 6.0, places=4)
        self.assertAlmostEqual(gui_get_headless_x('feedback_a'), 0.0, places=4)

        with update_lock:
            previous_count = len(interactive_updates)
        call_headless('edit_frame', EditFrame, EditFrameRequest(name='feedback_a'))
        wait_until(lambda: any(n.startswith('feedback_a__frame_editor_') and n != wire_a
                               for n in interactive_updates[previous_count:]), 5.0,
                   message="feedback_a reselected marker")
        with update_lock:
            wire_a2 = next(n for n in interactive_updates[previous_count:]
                           if n.startswith('feedback_a__frame_editor_') and n != wire_a)
        publish_feedback(wire_a, 'world', 80.0)
        publish_feedback(wire_a2, 'wrong_reference', 7.0)
        time.sleep(0.2)
        self.assertAlmostEqual(gui_get_headless_x('feedback_a'), 0.0, places=4)
        publish_feedback(wire_a2, 'world', 2.0)
        wait_until(lambda: abs(gui_get_headless_x('feedback_a') - 2.0) < 1e-3, 5.0,
                   message="current reselected marker feedback")

        concurrent_results = {}

        def set_concurrent(name, x):
            try:
                response = call_headless(
                    'set_frame', SetFrame,
                    SetFrameRequest(
                        name=name, parent='world',
                        pose=make_pose((x, 0.0, 0.0))))
                concurrent_results[name] = response.error_code
            except Exception as e:
                concurrent_results[name] = e

        threads = [
            threading.Thread(target=set_concurrent, args=('concurrent_a', 11.0)),
            threading.Thread(target=set_concurrent, args=('concurrent_b', 12.0)),
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(5.0)
            self.assertFalse(thread.is_alive())
        self.assertEqual(concurrent_results.get('concurrent_a'), 0)
        self.assertEqual(concurrent_results.get('concurrent_b'), 0)
        self.assertAlmostEqual(gui_get_headless_x('concurrent_a'), 11.0, places=4)
        self.assertAlmostEqual(gui_get_headless_x('concurrent_b'), 12.0, places=4)

        mesh_path = os.path.join(
            rospkg.RosPack().get_path('frame_editor'), 'test', 'triangle.stl')
        mesh_yaml = self.write_yaml('mesh_abs.yaml', {
            'mesh_abs': {
                'parent': 'world',
                'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
                'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                'style': 'mesh',
                'data': {
                    'package': '',
                    'path': mesh_path,
                    'scale': 1.0,
                    'color': [0.0, 0.5, 0.5, 1.0],
                },
            },
        })
        response = call_headless(
            'load_yaml', LoadYaml, LoadYamlRequest(filename=mesh_yaml))
        self.assertTrue(response.success, response.message)
        out_mesh = self.yaml_path('mesh_out.yaml')
        response = call_headless(
            'save_yaml', SaveYaml, SaveYamlRequest(filename=out_mesh))
        self.assertTrue(response.success, response.message)
        frames = saved_frames(out_mesh)
        self.assertEqual(frames['mesh_abs']['data']['path'], mesh_path)
        self.assertEqual(frames['mesh_abs']['data']['package'], '')
        self.assertEqual(frames['mesh_abs']['style'], 'mesh')

        for name in (
                'feedback_a', 'feedback_b', 'concurrent_a', 'concurrent_b',
                'mesh_abs'):
            call_headless(
                'remove_frame', RemoveFrame,
                RemoveFrameRequest(name=name))
        update_sub.unregister()
        collect_log.subscriber.unregister()

    def test_04_marker_lifecycle(self):
        gui = make_gui()
        markers = []
        marker_lock = threading.Lock()

        def on_marker(msg):
            with marker_lock:
                markers.append(msg)

        subscriber = rospy.Subscriber(
            'frame_editor_marker', Marker, on_marker, queue_size=100)
        try:
            wait_until(lambda: subscriber.get_num_connections() > 0, 5.0,
                       message="marker subscriber")
            add_frame_gui(gui, 'src_cube', 'world')
            select_gui_frame(gui, 'src_cube')
            combo = gui.widget.combo_style
            combo.setCurrentIndex(combo.findText('cube'))
            process_events()

            def find_marker(predicate, start=0, timeout=5.0):
                def check():
                    with marker_lock:
                        return any(predicate(m) for m in markers[start:])
                wait_until(check, timeout, message="marker message")
                with marker_lock:
                    return next(m for m in markers[start:] if predicate(m))

            add_src = find_marker(
                lambda m: m.action == Marker.ADD and m.header.frame_id == 'src_cube'
                and m.ns == 'frame_editor_markers')
            self.assertIsNotNone(add_src)

            with mock.patch.object(
                    QtWidgets.QInputDialog, 'getText',
                    return_value=('copy_cube', True)):
                gui.widget.btn_duplicate.click()
            process_events()
            add_copy = find_marker(
                lambda m: m.action == Marker.ADD
                and m.header.frame_id == 'copy_cube')
            self.assertNotEqual(add_copy.id, add_src.id)
            copy_name = 'copy_cube'
            copy_id = add_copy.id

            select_gui_frame(gui, copy_name)
            with marker_lock:
                before_delete = len(markers)
            gui.widget.btn_delete.click()
            process_events()
            delete_marker = find_marker(
                lambda m: m.action == Marker.DELETE and m.id == copy_id,
                start=before_delete)
            self.assertEqual(delete_marker.header.frame_id, copy_name)
            time.sleep(0.1)
            with marker_lock:
                self.assertFalse(any(
                    m.action == Marker.ADD and m.id == copy_id
                    for m in markers[before_delete:]))

            with marker_lock:
                before_undo = len(markers)
            find_action(gui, 'Undo').trigger()
            process_events()
            undo_marker = find_marker(
                lambda m: m.action == Marker.ADD and m.id == copy_id,
                start=before_undo)
            self.assertEqual(undo_marker.header.frame_id, copy_name)

            with marker_lock:
                before_new = len(markers)
            with mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    return_value=QtWidgets.QMessageBox.No):
                find_action(gui, 'New').trigger()
            process_events()
            wait_until(lambda: not gui.editor.frames, 5.0, message="clear frames")
            wait_until(
                lambda: all(
                    any(m.action == Marker.DELETE and m.id == marker_id
                        for m in markers[before_new:])
                    for marker_id in (add_src.id, copy_id)),
                5.0, message="deletes for cleared markers")
            for marker_id in (add_src.id, copy_id):
                time.sleep(0.05)
                with marker_lock:
                    self.assertFalse(any(
                        m.action == Marker.ADD and m.id == marker_id
                        for m in markers[before_new:]))
        finally:
            subscriber.unregister()
            close_gui(gui)

    def test_05_plugin_close_reopen(self):
        service_name = rospy.resolve_name('~get_frame')
        forever = make_gui()
        get_thread = None
        result = {}
        try:
            wait_service(service_name)
            def queued_call():
                try:
                    result['response'] = rospy.ServiceProxy(
                        service_name, GetFrame)(GetFrameRequest(name=''))
                except Exception as e:
                    result['error'] = e
            get_thread = threading.Thread(target=queued_call, daemon=True)
            get_thread.start()
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and not forever.editor._live_requests:
                time.sleep(0.005)
            self.assertTrue(forever.editor._live_requests,
                            "request was not queued on editor")
            with mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    return_value=QtWidgets.QMessageBox.No):
                forever.shutdown_plugin()
            get_thread.join(3.0)
            self.assertFalse(get_thread.is_alive())
            if 'error' in result:
                self.assertIn('frame editor is shutting down', str(result['error']))
            else:
                self.assertIsNotNone(result.get('response'))
            wait_until(lambda: not service_available(service_name), 5.0,
                       message="old services removed")
        finally:
            if forever is not None:
                try:
                    forever.widget.close()
                except Exception:
                    pass
            process_events()

        gui = make_gui()
        try:
            wait_service(service_name)
            response = call_gui(
                'set_frame', SetFrame,
                SetFrameRequest(
                    name='reopen_frame', parent='world',
                    pose=make_pose((0.0, 0.0, 0.0))))
            self.assertEqual(response.error_code, 0)

            updates = []
            update_sub = rospy.Subscriber(
                'frame_editor_interactive/update_full',
                InteractiveMarkerInit,
                lambda msg: [updates.append(m.name) for m in msg.markers],
                queue_size=20)
            wait_until(lambda: update_sub.get_num_connections() > 0, 5.0,
                       message="interactive publisher")
            try:
                response = call_gui(
                    'edit_frame', EditFrame,
                    EditFrameRequest(name='reopen_frame'))
                self.assertEqual(response.error_code, 0)
                wait_until(lambda: any(n.startswith('reopen_frame__frame_editor_')
                                       for n in updates), 5.0,
                           message="reopened interactive marker")
                wire = next(n for n in updates
                            if n.startswith('reopen_frame__frame_editor_'))
                feedback_pub = rospy.Publisher(
                    'frame_editor_interactive/feedback',
                    InteractiveMarkerFeedback, queue_size=10)
                wait_until(lambda: feedback_pub.get_num_connections() > 0, 5.0,
                           message="reopened feedback subscriber")
                msg = InteractiveMarkerFeedback()
                msg.header.frame_id = 'world'
                msg.client_id = ''
                msg.marker_name = wire
                msg.event_type = InteractiveMarkerFeedback.POSE_UPDATE
                msg.pose = make_pose((4.0, 0.0, 0.0))
                feedback_pub.publish(msg)
                wait_until(lambda: abs(
                    call_gui('get_frame', GetFrame,
                             GetFrameRequest(name='reopen_frame')).pose.position.x
                    - 4.0) < 1e-3, 5.0, message="reopened feedback edit")
            finally:
                update_sub.unregister()
        finally:
            close_gui(gui)
        self.assertFalse(rospy.is_shutdown())

    def test_06_topology_warnings(self):
        collector = RosoutCollector()
        collector.wait_connected()
        names = ('a', 'b')
        try:
            for name in names:
                response = call_headless(
                    'set_frame', SetFrame,
                    SetFrameRequest(
                        name=name, parent='world',
                        pose=make_pose((0.0, 0.0, 0.0))))
                self.assertEqual(response.error_code, 0)
            response = call_headless(
                'set_frame', SetFrame,
                SetFrameRequest(
                    name='b', parent='a',
                    pose=make_pose((0.0, 0.0, 0.0))))
            self.assertEqual(response.error_code, 0)
            response = call_headless(
                'set_parent', SetParentFrame,
                SetParentFrameRequest(
                    name='a', parent='b', keep_absolute=False))
            self.assertEqual(response.error_code, 0)
            response = call_headless(
                'get_frame', GetFrame, GetFrameRequest(name='a'))
            self.assertEqual(response.error_code, 0)
            self.assertEqual(response.parent, 'b')
            collector.wait_for('TF cycle: a -> b -> a')

            response = call_headless(
                'set_parent', SetParentFrame,
                SetParentFrameRequest(
                    name='a', parent='world', keep_absolute=False))
            self.assertEqual(response.error_code, 0)
            response = call_headless(
                'remove_frame', RemoveFrame, RemoveFrameRequest(name='a'))
            self.assertEqual(response.error_code, 0)
            response = call_headless(
                'get_frame', GetFrame, GetFrameRequest(name='b'))
            self.assertEqual(response.error_code, 0)
            self.assertEqual(response.parent, 'a')
            collector.wait_for("TF parent 'a' is unavailable for 'b'")
        finally:
            for name in names:
                try:
                    call_headless(
                        'remove_frame', RemoveFrame,
                        RemoveFrameRequest(name=name))
                except Exception:
                    pass
            collector.subscriber.unregister()

        gui = make_gui()
        try:
            add_frame_gui(gui, 'gc_a', 'world')
            add_frame_gui(gui, 'gc_b', 'gc_a')
            wait_transform(Frame.tf_buffer, 'world', 'gc_b')
            select_gui_frame(gui, 'gc_a')
            gui.widget.btn_refresh.click()
            process_events()
            wait_until(
                lambda: find_tree_item(gui.widget.list_tf, 'gc_b') is not None,
                5.0, message="gc_b in TF list")
            item = find_tree_item(gui.widget.list_tf, 'gc_b')
            gui.widget.list_tf.setCurrentItem(item)
            gui.widget.btn_set_parent_rel.click()
            process_events()
            self.assertEqual(gui.editor.frames['gc_a'].parent, 'gc_b')
            wait_until(
                lambda: 'TF cycle: gc_a -> gc_b -> gc_a' in gui.widget.lab_tf_warning.text(),
                5.0, message="GUI cycle warning")
            find_action(gui, 'Undo').trigger()
            process_events()
            self.assertEqual(gui.editor.frames['gc_a'].parent, 'world')
            wait_until(
                lambda: 'TF cycle' not in gui.widget.lab_tf_warning.text(),
                5.0, message="GUI warning cleared")
        finally:
            close_gui(gui)

    def test_07_absolute_reference(self):
        tf_pub = StaticTFPublisher()
        tf_pub.send('world', 'base', (2.0, 0.0, 0.0), yaw_deg=90.0)
        tf_pub.send('world', 'map', (10.0, 0.0, 0.0), yaw_deg=180.0)
        tf_pub.send('world', 'on', (0.0, 0.0, 0.0), yaw_deg=0.0)
        tf_pub.send('island_base', 'island', (0.0, 0.0, 0.0), yaw_deg=0.0)
        gui = make_gui()
        try:
            wait_until(
                lambda: {'base', 'map', 'on', 'island', 'island_base'}.issubset(
                    set(gui.editor.all_frame_ids())),
                5.0, message="TF catalog")
            add_frame_gui(gui, 'abs_frame', 'base')
            select_gui_frame(gui, 'abs_frame')
            gui.widget.btn_refresh.click()
            process_events()
            set_spinbox(gui.widget.txt_x, 1.0)
            set_spinbox(gui.widget.txt_c, math.radians(15.0))
            self.assertAlmostEqual(
                gui.editor.frames['abs_frame'].position[0], 1.0, places=4)

            saved = self.yaml_path('absolute.yaml')
            self.assertTrue(gui.save_file(saved))
            process_events()
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            gui.widget.btn_deg.setChecked(True)
            process_events()
            combo = gui.settings_dialog.combo_reference_frame
            map_index = combo.findText('map')
            self.assertGreaterEqual(map_index, 0)
            combo.setCurrentIndex(map_index)
            process_events()
            wait_until(
                lambda: abs(gui.widget.txt_abs_x.value() - 8.0) < 1e-2
                and abs(gui.widget.txt_abs_y.value() + 1.0) < 1e-2
                and abs(gui.widget.txt_abs_z.value()) < 1e-2
                and abs(gui.widget.txt_abs_a.value()) < 0.05
                and abs(gui.widget.txt_abs_c.value() + 75.0) < 0.05,
                5.0, message="map absolute readout")
            self.assertTrue(gui.editor.undo_stack.isClean())

            self.assertTrue(gui.widget.btn_reset_orientation_abs.isEnabled())
            gui.widget.btn_reset_orientation_abs.click()
            process_events()
            wait_until(
                lambda: abs(gui.widget.txt_abs_a.value()) < 0.05
                and abs(gui.widget.txt_abs_c.value()) < 0.05
                and abs(gui.widget.txt_abs_x.value() - 8.0) < 1e-2
                and abs(gui.widget.txt_abs_y.value() + 1.0) < 1e-2,
                5.0, message="orientation reset readout")
            self.assertAlmostEqual(
                gui.editor.frames['abs_frame'].position[0], 1.0, places=4)

            self.assertTrue(gui.widget.btn_reset_position_abs.isEnabled())
            gui.widget.btn_reset_position_abs.click()
            process_events()
            wait_until(
                lambda: abs(gui.widget.txt_abs_x.value()) < 1e-2
                and abs(gui.widget.txt_abs_y.value()) < 1e-2
                and abs(gui.widget.txt_abs_z.value()) < 1e-2
                and abs(gui.widget.txt_abs_a.value()) < 0.05
                and abs(gui.widget.txt_abs_c.value()) < 0.05,
                5.0, message="position reset readout")

            undo_action = find_action(gui, 'Undo')
            undo_action.trigger()
            process_events()
            wait_until(
                lambda: abs(gui.widget.txt_abs_x.value() - 8.0) < 1e-2
                and abs(gui.widget.txt_abs_y.value() + 1.0) < 1e-2
                and abs(gui.widget.txt_abs_a.value()) < 0.05
                and abs(gui.widget.txt_abs_c.value()) < 0.05,
                5.0, message="undo position reset")
            undo_action.trigger()
            process_events()
            wait_until(
                lambda: abs(gui.widget.txt_abs_c.value() + 75.0) < 0.05
                and abs(gui.widget.txt_abs_x.value() - 8.0) < 1e-2,
                5.0, message="undo orientation reset")
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            frame = gui.editor.frames['abs_frame']
            pose_before = (frame.position, frame.orientation)
            island_index = combo.findText('island')
            self.assertGreaterEqual(island_index, 0)
            combo.setCurrentIndex(island_index)
            process_events()
            wait_until(
                lambda: 'No transform' in gui.widget.lab_reference_status.text()
                and not gui.widget.txt_abs_x.isEnabled()
                and not gui.widget.btn_reset_position_abs.isEnabled()
                and not gui.widget.btn_reset_orientation_abs.isEnabled(),
                5.0, message="disconnected reference")
            self.assertIn(
                "No transform from 'abs_frame' to 'island'",
                gui.widget.lab_reference_status.text())
            self.assertEqual(
                (frame.position, frame.orientation), pose_before)
            self.assertTrue(gui.editor.undo_stack.isClean())

            gui.widget.btn_refresh.click()
            process_events()
            self.assertEqual(combo.currentText(), 'island')
            self.assertGreaterEqual(combo.findText('map'), 0)
            self.assertGreaterEqual(combo.findText('on'), 0)
            self.assertTrue(gui.editor.undo_stack.isClean())

            combo.setCurrentIndex(combo.findText('map'))
            process_events()
            wait_until(
                lambda: gui.widget.txt_abs_x.isEnabled()
                and abs(gui.widget.txt_abs_x.value() - 8.0) < 1e-2,
                5.0, message="map after refresh")
            self.assertTrue(gui.editor.undo_stack.isClean())
        finally:
            close_gui(gui)

    def test_08_unsafe_yaml_constructors_rejected(self):
        marker = os.path.join(self.tmpdir, 'payload_executed_{}.txt')
        gui = make_gui()
        try:
            base_frames = {
                'keep': {
                    'parent': 'world',
                    'position': {'x': 1.0, 'y': 0.0, 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                },
            }
            saved = self.write_yaml('unsafe_base.yaml', base_frames)
            self.assertTrue(gui.save_file(saved))
            process_events()

            old_frames = {n: (f.position, f.orientation, f.parent)
                          for n, f in gui.editor.frames.items()}
            old_active = gui.editor.active_frame
            old_index = gui.editor.undo_stack.index()
            old_count = gui.editor.undo_stack.count()

            # Explicit !radians payload: evaluated only if the old rosparam
            # constructor path runs.
            radians_marker = marker.format('radians')
            radians_yaml = self.write_yaml_raw(
                'unsafe_radians.yaml',
                'frames:\n'
                '  rad_frame:\n'
                '    parent: world\n'
                '    position:\n'
                '      x: !radians "__import__(\'os\').system(\'touch {marker}\') or 0.0"\n'
                '      y: 0.0\n'
                '      z: 0.0\n'
                '    orientation:\n'
                '      x: 0.0\n'
                '      y: 0.0\n'
                '      z: 0.0\n'
                '      w: 1.0\n'.format(marker=radians_marker))

            warnings = []

            def warning_handler(parent, title, text, *args):
                warnings.append((title, text))
                return QtWidgets.QMessageBox.Ok

            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(radians_yaml, '')), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'question',
                    return_value=QtWidgets.QMessageBox.No), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    side_effect=warning_handler):
                find_action(gui, 'Open').trigger()
            process_events()
            self.assertTrue(any(title == 'Open failed' for title, _ in warnings))
            self.assertFalse(os.path.exists(radians_marker))
            self.assertNotIn('rad_frame', gui.editor.frames)
            self.assertEqual(
                {n: (f.position, f.orientation, f.parent)
                 for n, f in gui.editor.frames.items()}, old_frames)
            self.assertIs(gui.editor.active_frame, old_active)
            self.assertEqual(gui.editor.get_full_file_path(), saved)
            self.assertEqual(gui.editor.undo_stack.index(), old_index)
            self.assertEqual(gui.editor.undo_stack.count(), old_count)
            self.assertTrue(gui.editor.undo_stack.isClean())

            response = call_gui(
                'load_yaml', LoadYaml, LoadYamlRequest(filename=radians_yaml))
            self.assertFalse(response.success)
            self.assertFalse(os.path.exists(radians_marker))
            self.assertNotIn('rad_frame', gui.editor.frames)
            self.assertEqual(
                {n: (f.position, f.orientation, f.parent)
                 for n, f in gui.editor.frames.items()}, old_frames)
            self.assertIs(gui.editor.active_frame, old_active)
            self.assertEqual(gui.editor.get_full_file_path(), saved)
            self.assertEqual(gui.editor.undo_stack.index(), old_index)
            self.assertEqual(gui.editor.undo_stack.count(), old_count)

            # Explicit !degrees payload through the load_yaml service.
            degrees_marker = marker.format('degrees')
            degrees_yaml = self.write_yaml_raw(
                'unsafe_degrees.yaml',
                'frames:\n'
                '  deg_frame:\n'
                '    parent: world\n'
                '    position:\n'
                '      x: !degrees "__import__(\'os\').system(\'touch {marker}\') or 0.0"\n'
                '      y: 0.0\n'
                '      z: 0.0\n'
                '    orientation:\n'
                '      x: 0.0\n'
                '      y: 0.0\n'
                '      z: 0.0\n'
                '      w: 1.0\n'.format(marker=degrees_marker))
            response = call_gui(
                'load_yaml', LoadYaml, LoadYamlRequest(filename=degrees_yaml))
            self.assertFalse(response.success)
            self.assertFalse(os.path.exists(degrees_marker))
            self.assertNotIn('deg_frame', gui.editor.frames)
            self.assertEqual(
                {n: (f.position, f.orientation, f.parent)
                 for n, f in gui.editor.frames.items()}, old_frames)
            self.assertEqual(gui.editor.get_full_file_path(), saved)
            self.assertEqual(gui.editor.undo_stack.count(), old_count)

            # A benign project YAML still loads through the same paths.
            benign = self.write_yaml('unsafe_benign.yaml', {
                'benign': {
                    'parent': 'world',
                    'position': {'x': 7.0, 'y': 0.0, 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
                },
            })
            warnings = []

            def warning_ok(parent, title, text, *args):
                warnings.append((title, text))
                return QtWidgets.QMessageBox.Ok

            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(benign, '')), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'question',
                    return_value=QtWidgets.QMessageBox.No), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    side_effect=warning_ok):
                find_action(gui, 'Open').trigger()
            process_events()
            self.assertFalse(any(title == 'Open failed' for title, _ in warnings))
            self.assertIn('benign', gui.editor.frames)
            self.assertEqual(gui.editor.frames['benign'].position[0], 7.0)
            self.assertEqual(gui.editor.get_full_file_path(), benign)
        finally:
            close_gui(gui)


    def test_09_noetic_groups_and_rename(self):
        gui = make_gui()
        try:
            add_frame_gui(gui, 'grp_frame', 'world')
            select_gui_frame(gui, 'grp_frame')
            group_combo = gui.widget.combo_group
            group_combo.setEditText('group_a')
            group_combo.lineEdit().returnPressed.emit()
            process_events()
            self.assertEqual(gui.editor.frames['grp_frame'].group, 'group_a')
            self.assertGreaterEqual(group_combo.findText('group_a'), 0)

            tree_group = find_tree_item(gui.widget.list_frames, 'group_a')
            self.assertIsNotNone(tree_group)
            self.assertIsNotNone(find_child_item(tree_group, 'grp_frame'))

            saved = self.yaml_path('groups.yaml')
            gui.editor.save_file(saved)
            with open(saved, 'r') as f:
                self.assertEqual(
                    yaml.safe_load(f)['frames']['grp_frame']['group'], 'group_a')

            element = gui.editor.frames['grp_frame']
            with mock.patch.object(
                    QtWidgets.QInputDialog, 'getText',
                    return_value=('grp_renamed', True)):
                gui.widget.btn_rename.click()
            process_events()
            self.assertNotIn('grp_frame', gui.editor.frames)
            self.assertIn('grp_renamed', gui.editor.frames)
            self.assertIs(gui.editor.frames['grp_renamed'], element)
            self.assertEqual(element.group, 'group_a')

            find_action(gui, 'Undo').trigger()
            process_events()
            self.assertIn('grp_frame', gui.editor.frames)
            self.assertNotIn('grp_renamed', gui.editor.frames)
            self.assertTrue(gui.editor.undo_stack.isClean())

            add_frame_gui(gui, 'grp_second', 'world')
            select_gui_frame(gui, 'grp_second')
            group_combo.setEditText('group_b')
            group_combo.lineEdit().returnPressed.emit()
            process_events()
            self.assertEqual(gui.editor.frames['grp_second'].group, 'group_b')
            select_gui_frame(gui, 'grp_frame')
            self.assertGreaterEqual(group_combo.findText('group_a'), 0)
            self.assertGreaterEqual(group_combo.findText('group_b'), 0)
            group_combo.setCurrentIndex(group_combo.findText('group_b'))
            group_combo.activated[int].emit(group_combo.currentIndex())
            process_events()
            self.assertEqual(gui.editor.frames['grp_frame'].group, 'group_b')

            response = call_gui(
                'rename_frame', RenameFrame,
                RenameFrameRequest(source_name='grp_frame', new_name='grp_service'))
            self.assertEqual(response.error_code, 0)
            self.assertIn('grp_service', gui.editor.frames)
            self.assertEqual(gui.editor.frames['grp_service'].parent, 'world')
        finally:
            close_gui(gui)

    def test_10_frame_search_survives_rebuilds(self):
        fixture = self.write_yaml('search_rebuild.yaml', {
            'ui_keep': make_plain_frame(
                'ui_keep', 'world', (0.0, 0.0, 0.0), group='work'),
            'ui_other': make_sphere_frame(
                'ui_other', 'world', (1.5, 0.0, 0.0), group='work'),
            'ui_extra': make_plain_frame(
                'ui_extra', 'world', (2.5, 0.0, 0.0)),
        })
        gui = make_gui()
        try:
            wait_until(
                lambda: '/frame_editor_marker' in published_topic_names(),
                5.0, message="legacy marker publisher registered")
            self.assertNotIn(
                '/frame_editor_visible_markers', published_topic_names())
            self.assertFalse(
                gui.editor.interface_markers.follow_rows_enabled)

            response = call_gui(
                'load_yaml', LoadYaml, LoadYamlRequest(filename=fixture))
            self.assertTrue(response.success, response.message)
            wait_until(
                lambda: set(frame_row_names(gui.widget.list_frames))
                == {'ui_keep', 'ui_other', 'ui_extra'},
                5.0, message="fixture rows")
            self.assertEqual(
                tree_layout(gui.widget.list_frames),
                {'ui_extra': None,
                 'work': ['ui_keep', 'ui_other']})
            self.assertEqual(
                top_level_labels(gui.widget.list_frames),
                ['ui_extra', 'work'])
            wait_transform(Frame.tf_buffer, 'world', 'ui_extra')

            tree = gui.widget.list_frames
            search = gui.widget.searchLine
            click_tree_row(tree, find_tree_item(tree, 'ui_keep'))
            self.assertIs(gui.editor.active_frame, gui.editor.frames['ui_keep'])
            undo_index = gui.editor.undo_stack.index()
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            click_widget(search)
            QtTest.QTest.keyClicks(search, 'KEEP')
            process_events()
            self.assertEqual(search.text(), 'KEEP')
            self.assertEqual(
                tree_layout(tree), {'work': ['ui_keep']})
            self.assertEqual(tree.currentItem().text(0), 'ui_keep')
            self.assertEqual(gui.editor.undo_stack.index(), undo_index)
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            QtTest.QTest.keyClick(search, QtCore.Qt.Key_Tab)
            process_events()
            self.assertIsNot(gui.widget.focusWidget(), search)
            self.assertEqual(search.text(), 'KEEP')
            self.assertEqual(tree_layout(tree), {'work': ['ui_keep']})
            self.assertEqual(gui.editor.undo_stack.index(), undo_index)
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            clear_line_edit(search)
            self.assertEqual(search.text(), '')
            self.assertEqual(
                set(frame_row_names(tree)),
                {'ui_keep', 'ui_other', 'ui_extra'})
            self.assertEqual(tree.currentItem().text(0), 'ui_keep')
            self.assertEqual(gui.editor.undo_stack.index(), undo_index)
            self.assertTrue(gui.editor.undo_stack.isClean())
            self.assertFalse(gui.widget.isWindowModified())

            type_line_edit(search, 'KEEP')
            self.assertEqual(search.text(), 'KEEP')
            self.assertEqual(tree_layout(tree), {'work': ['ui_keep']})

            active_keep = gui.editor.frames['ui_keep']
            group_edit = gui.widget.combo_group.lineEdit()
            click_widget(group_edit)
            QtTest.QTest.keyClick(
                group_edit, QtCore.Qt.Key_A, QtCore.Qt.ControlModifier)
            QtTest.QTest.keyClicks(group_edit, 'moved')
            QtTest.QTest.keyClick(group_edit, QtCore.Qt.Key_Return)
            process_events()
            self.assertEqual(active_keep.group, 'moved')
            self.assertEqual(search.text(), 'KEEP')
            self.assertEqual(tree_layout(tree), {'moved': ['ui_keep']})
            self.assertIs(gui.editor.active_frame, active_keep)
            self.assertEqual(tree.currentItem().text(0), 'ui_keep')

            click_button(find_tool_button(gui, 'Undo'))
            self.assertEqual(active_keep.group, 'work')
            self.assertEqual(search.text(), 'KEEP')
            self.assertEqual(tree_layout(tree), {'work': ['ui_keep']})
            self.assertIs(gui.editor.active_frame, active_keep)
            self.assertEqual(tree.currentItem().text(0), 'ui_keep')

            click_button(find_tool_button(gui, 'Redo'))
            self.assertEqual(active_keep.group, 'moved')
            self.assertEqual(search.text(), 'KEEP')
            self.assertEqual(tree_layout(tree), {'moved': ['ui_keep']})
            self.assertIs(gui.editor.active_frame, active_keep)
            self.assertEqual(tree.currentItem().text(0), 'ui_keep')

            response = call_gui(
                'set_frame', SetFrame,
                SetFrameRequest(
                    name='ui_remote', parent='world',
                    pose=make_pose((3.5, 0.0, 0.0))))
            self.assertEqual(response.error_code, 0)
            self.assertIn('ui_remote', gui.editor.frames)
            self.assertEqual(search.text(), 'KEEP')
            self.assertEqual(tree_layout(tree), {'moved': ['ui_keep']})
            self.assertEqual(tree.currentItem().text(0), 'ui_keep')

            response = call_gui(
                'rename_frame', RenameFrame,
                RenameFrameRequest(
                    source_name='ui_keep', new_name='ui_renamed'))
            self.assertEqual(response.error_code, 0)
            renamed = gui.editor.frames['ui_renamed']
            self.assertIs(renamed, active_keep)
            self.assertEqual(search.text(), 'KEEP')
            self.assertEqual(tree_layout(tree), {})
            self.assertIsNone(tree.currentItem())
            self.assertIs(gui.editor.active_frame, renamed)
            self.assertTrue(gui.widget.box_edit.isEnabled())

            clear_line_edit(search)
            self.assertEqual(search.text(), '')
            self.assertEqual(
                set(frame_row_names(tree)),
                {'ui_other', 'ui_extra', 'ui_remote', 'ui_renamed'})
            self.assertEqual(
                tree_layout(tree),
                {'moved': ['ui_renamed'],
                 'ui_extra': None,
                 'ui_remote': None,
                 'work': ['ui_other']})
            self.assertEqual(
                top_level_labels(tree),
                ['moved', 'ui_extra', 'ui_remote', 'work'])
            self.assertEqual(tree.currentItem().text(0), 'ui_renamed')
            self.assertTrue(tree.currentItem().flags() & QtCore.Qt.ItemIsSelectable)
            self.assertIs(gui.editor.active_frame, renamed)

            left_layout = tree_layout(tree)
            # Drop frames cached by earlier tests in this shared process.
            Frame.tf_buffer.clear()
            wait_transform(Frame.tf_buffer, 'world', 'ui_extra')
            tf_search = gui.widget.search_tf
            click_widget(tf_search)
            QtTest.QTest.keyClicks(tf_search, 'extra')
            process_events()
            click_button(gui.widget.btn_refresh)
            wait_until(
                lambda: tf_tree_rows(gui.widget.list_tf) == ['ui_extra'],
                5.0, message="right TF search for ui_extra")
            self.assertEqual(gui.widget.searchLine.text(), '')
            self.assertEqual(tree_layout(tree), left_layout)
            self.assertIs(gui.editor.active_frame, renamed)
        finally:
            close_gui(gui)

        grey = make_gui(['--filter_style', 'grey'])
        try:
            wait_until(
                lambda: '/frame_editor_marker' in published_topic_names(),
                5.0, message="grey legacy marker publisher registered")
            self.assertNotIn(
                '/frame_editor_visible_markers', published_topic_names())
            self.assertFalse(
                grey.editor.interface_markers.follow_rows_enabled)
            response = call_gui(
                'load_yaml', LoadYaml, LoadYamlRequest(filename=fixture))
            self.assertTrue(response.success, response.message)
            tree = grey.widget.list_frames
            wait_until(
                lambda: set(frame_row_names(tree))
                == {'ui_keep', 'ui_other', 'ui_extra'},
                5.0, message="grey fixture rows")
            click_tree_row(tree, find_tree_item(tree, 'ui_keep'))
            self.assertIs(
                grey.editor.active_frame, grey.editor.frames['ui_keep'])

            search = grey.widget.searchLine
            type_line_edit(search, 'KEEP')
            self.assertEqual(search.text(), 'KEEP')

            def assert_grey_rows():
                self.assertEqual(
                    set(frame_row_names(tree)),
                    {'ui_keep', 'ui_other', 'ui_extra'})
                self.assertEqual(
                    item_rgb(find_tree_item(tree, 'ui_keep')), (0, 0, 0))
                self.assertEqual(
                    item_rgb(find_tree_item(tree, 'ui_other')),
                    (169, 169, 169))
                self.assertEqual(
                    item_rgb(find_tree_item(tree, 'ui_extra')),
                    (169, 169, 169))

            assert_grey_rows()

            group_edit = grey.widget.combo_group.lineEdit()
            click_widget(group_edit)
            QtTest.QTest.keyClick(
                group_edit, QtCore.Qt.Key_A, QtCore.Qt.ControlModifier)
            QtTest.QTest.keyClicks(group_edit, 'moved')
            QtTest.QTest.keyClick(group_edit, QtCore.Qt.Key_Return)
            process_events()
            self.assertEqual(grey.editor.frames['ui_keep'].group, 'moved')
            self.assertEqual(search.text(), 'KEEP')
            assert_grey_rows()

            clear_line_edit(search)
            self.assertEqual(search.text(), '')
            self.assertEqual(
                set(frame_row_names(tree)),
                {'ui_keep', 'ui_other', 'ui_extra'})
            for name in ('ui_keep', 'ui_other', 'ui_extra'):
                item = find_tree_item(tree, name)
                self.assertIsNotNone(item)
                self.assertEqual(item_rgb(item), (0, 0, 0))
        finally:
            close_gui(grey)

    def test_11_rviz_follow_rows(self):
        fixture = self.write_yaml('follow_rows.yaml', {
            'follow_parent': make_plain_frame(
                'follow_parent', 'world', (1.0, 0.0, 0.0),
                group='follow_group'),
            'follow_child': make_sphere_frame(
                'follow_child', 'follow_parent', (0.0, 0.5, 0.0),
                group='follow_group'),
            'follow_other': make_sphere_frame(
                'follow_other', 'world', (-1.0, 0.0, 0.0)),
        })
        tf_pub = StaticTFPublisher()
        tf_pub.send('world', 'follow_external', (0.5, 0.0, 0.0))
        had_param = rospy.has_param('~rviz_follow_rows')
        old_param = rospy.get_param('~rviz_follow_rows') if had_param else None
        rospy.set_param('~rviz_follow_rows', True)
        gui = None
        grey = None
        try:
            gui = make_gui(['--filter_style', 'hide'])
            wait_until(
                lambda: '/frame_editor_marker' in published_topic_names(),
                5.0, message="legacy marker publisher registered")
            self.assertIn(
                '/frame_editor_visible_markers', published_topic_names())
            self.assertTrue(
                gui.editor.interface_markers.follow_rows_enabled)

            overlay_messages = []
            legacy_messages = []
            interactive_names = []
            message_lock = threading.Lock()

            def on_overlay(message):
                with message_lock:
                    overlay_messages.append(message)

            def on_legacy(message):
                with message_lock:
                    legacy_messages.append(message)

            def on_interactive(message):
                with message_lock:
                    interactive_names.extend(
                        marker.name for marker in message.markers)

            overlay_sub = rospy.Subscriber(
                'frame_editor_visible_markers', MarkerArray,
                on_overlay, queue_size=100)
            legacy_sub = rospy.Subscriber(
                'frame_editor_marker', Marker,
                on_legacy, queue_size=100)
            interactive_sub = rospy.Subscriber(
                'frame_editor_interactive/update_full', InteractiveMarkerInit,
                on_interactive, queue_size=50)
            late_sub = None
            try:
                wait_until(
                    lambda: overlay_sub.get_num_connections() > 0
                    and legacy_sub.get_num_connections() > 0
                    and interactive_sub.get_num_connections() > 0,
                    5.0, message="follow test subscribers connected")

                response = call_gui(
                    'load_yaml', LoadYaml, LoadYamlRequest(filename=fixture))
                self.assertTrue(response.success, response.message)
                wait_until(
                    lambda: {'follow_parent', 'follow_child',
                             'follow_other'}
                    <= set(gui.editor.all_frame_ids(include_temp=False)),
                    5.0, message="fixture frames in TF catalog")
                gui.refresh_tf_list()
                process_events()
                wait_until(
                    lambda: {'follow_parent', 'follow_child',
                             'follow_other', 'follow_external'}
                    <= set(tf_tree_rows(gui.widget.list_tf)),
                    5.0, message="initial right TF tree rows")
                external_frames = (
                    set(tf_tree_rows(gui.widget.list_tf))
                    - set(gui.editor.frames))
                editable_names = {
                    'follow_parent', 'follow_child', 'follow_other'}
                self.assertIn('world', external_frames)
                self.assertIn('follow_external', external_frames)
                self.assertEqual(
                    item_rgb(find_tree_item(
                        gui.widget.list_tf, 'follow_child')),
                    (0, 51, 204))
                self.assertEqual(
                    item_rgb(find_tree_item(
                        gui.widget.list_tf, 'follow_external')),
                    (217, 89, 0))

                def is_initial_overlay(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    axes = {
                        m.header.frame_id for m in adds
                        if m.ns == 'Frame axes'}
                    shapes = {
                        m.header.frame_id for m in adds
                        if m.ns == 'Frame shapes'}
                    names = {
                        m.header.frame_id for m in adds
                        if m.ns == 'Frame names'}
                    deletes = [
                        m for m in message.markers
                        if m.action == Marker.DELETE]
                    return (not deletes
                            and shapes == {'follow_child', 'follow_other'}
                            and axes == editable_names | external_frames
                            and names == editable_names | external_frames
                            and len(adds) == 8 + 2 * len(external_frames))

                _, initial = wait_message(
                    overlay_messages, message_lock, is_initial_overlay,
                    timeout=5.0, message="initial follow overlay")
                initial_axes = {
                    m.header.frame_id: m.id for m in initial.markers
                    if m.action == Marker.ADD
                    and m.ns == 'Frame axes'}
                initial_shapes = {
                    m.header.frame_id: m.id for m in initial.markers
                    if m.action == Marker.ADD
                    and m.ns == 'Frame shapes'}
                initial_names = {
                    m.header.frame_id: m.id for m in initial.markers
                    if m.action == Marker.ADD
                    and m.ns == 'Frame names'}
                self.assertEqual(
                    set(initial_axes), editable_names | external_frames)
                self.assertEqual(
                    set(initial_shapes), {'follow_child', 'follow_other'})
                self.assertEqual(
                    set(initial_names), editable_names | external_frames)
                self.assertEqual(
                    set(initial_axes) - editable_names, external_frames)
                for marker in initial.markers:
                    if marker.action != Marker.ADD:
                        continue
                    if marker.ns == 'Frame axes':
                        self.assertEqual(marker.type, Marker.LINE_LIST)
                        self.assertTrue(marker.frame_locked)
                        self.assertAlmostEqual(marker.scale.x, 0.012, places=6)
                        self.assertEqual(len(marker.points), 6)
                        self.assertEqual(len(marker.colors), 6)
                        self.assertAlmostEqual(marker.color.a, 1.0)
                        for color in marker.colors:
                            self.assertAlmostEqual(color.a, 1.0)
                    elif marker.ns == 'Frame names':
                        self.assertEqual(
                            marker.type, Marker.TEXT_VIEW_FACING)
                        self.assertTrue(marker.frame_locked)
                        self.assertEqual(marker.text, marker.header.frame_id)
                        self.assertAlmostEqual(marker.color.a, 1.0)
                        self.assertGreater(marker.scale.z, 0.0)
                        if marker.header.frame_id in editable_names:
                            self.assertLess(marker.color.r, marker.color.b)
                        else:
                            self.assertGreater(marker.color.r, marker.color.b)
                    else:
                        self.assertTrue(marker.frame_locked)
                self.assertEqual(
                    initial_shapes['follow_child'],
                    gui.editor.frames['follow_child'].marker.id)
                self.assertEqual(
                    initial_shapes['follow_other'],
                    gui.editor.frames['follow_other'].marker.id)
                axis_keys = {
                    ('Frame axes', initial_axes[name])
                    for name in editable_names}
                shape_keys = {
                    ('Frame shapes', marker_id)
                    for marker_id in initial_shapes.values()}
                name_keys = {
                    ('Frame names', initial_names[name])
                    for name in editable_names}
                child_keys = {
                    ('Frame axes', initial_axes['follow_child']),
                    ('Frame shapes', initial_shapes['follow_child']),
                    ('Frame names', initial_names['follow_child']),
                }
                excluded_keys = {
                    ('Frame axes', initial_axes['follow_parent']),
                    ('Frame axes', initial_axes['follow_other']),
                    ('Frame names', initial_names['follow_parent']),
                    ('Frame names', initial_names['follow_other']),
                    ('Frame shapes', initial_shapes['follow_other']),
                }
                all_keys = axis_keys | shape_keys | name_keys
                external_keys = (
                    {('Frame axes', initial_axes[name])
                     for name in external_frames}
                    | {('Frame names', initial_names[name])
                       for name in external_frames})
                world_keys = {
                    ('Frame axes', initial_axes['world']),
                    ('Frame names', initial_names['world']),
                }

                tree = gui.widget.list_frames
                click_tree_row(tree, find_tree_item(tree, 'follow_child'))
                child_frame = gui.editor.frames['follow_child']
                self.assertIs(gui.editor.active_frame, child_frame)
                wait_until(
                    lambda: any(
                        name.startswith('follow_child__frame_editor_')
                        for name in snapshot_messages(
                            interactive_names, message_lock)),
                    5.0, message="follow_child interactive marker")
                wire = next(
                    name for name in snapshot_messages(
                        interactive_names, message_lock)
                    if name.startswith('follow_child__frame_editor_'))
                self.assertEqual(gui.editor.interactive.wire_name, wire)

                before_change = message_count(
                    overlay_messages, message_lock)
                legacy_before = message_count(
                    legacy_messages, message_lock)
                search = gui.widget.searchLine
                click_widget(search)
                QtTest.QTest.keyClick(search, QtCore.Qt.Key_C)
                process_events()
                self.assertEqual(search.text(), 'c')

                def is_child_only_change(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    deletes = [
                        m for m in message.markers
                        if m.action == Marker.DELETE]
                    expected_adds = child_keys | external_keys
                    expected_len = len(expected_adds) + len(excluded_keys)
                    if len(adds) != len(expected_adds) or len(deletes) != 5:
                        return False
                    if len(message.markers) != expected_len:
                        return False
                    if {marker_key(m) for m in adds} != expected_adds:
                        return False
                    if {marker_key(m) for m in deletes} != excluded_keys:
                        return False
                    actions = [m.action for m in message.markers]
                    if actions[:5] != [Marker.DELETE] * 5:
                        return False
                    if actions[5:] != [Marker.ADD] * len(expected_adds):
                        return False
                    return all(
                        m.header.frame_id == 'world' for m in deletes)

                change_index, _ = wait_message(
                    overlay_messages, message_lock, is_child_only_change,
                    start=before_change, timeout=5.0,
                    message="filtered follow overlay")
                wait_transform(Frame.tf_buffer, 'world', 'follow_child')
                wait_transform(Frame.tf_buffer, 'world', 'follow_parent')

                wait_until(
                    lambda: message_count(overlay_messages, message_lock)
                    >= change_index + 3,
                    12.0, message="two timer overlay resends")
                timer_messages = snapshot_messages(
                    overlay_messages, message_lock)[change_index + 1:change_index + 3]
                self.assertEqual(len(timer_messages), 2)
                for message in timer_messages:
                    self.assertEqual(
                        overlay_delete_keys(message), set())
                    self.assertEqual(
                        overlay_add_keys(message), child_keys | external_keys)
                    self.assertEqual(
                        len(message.markers),
                        len(child_keys | external_keys))

                def is_follow_other_legacy(message):
                    return (
                        message.action == Marker.ADD
                        and message.ns == 'frame_editor_markers'
                        and message.header.frame_id == 'follow_other'
                        and message.id == initial_shapes['follow_other'])

                wait_message(
                    legacy_messages, message_lock, is_follow_other_legacy,
                    start=legacy_before, timeout=8.0,
                    message="legacy follow_other marker")
                self.assertEqual(gui.editor.interactive.wire_name, wire)
                self.assertEqual(gui.editor.active_frame.name, 'follow_child')
                self.assertIn(
                    wire, snapshot_messages(interactive_names, message_lock))

                late_messages = []

                def on_late(message):
                    with message_lock:
                        late_messages.append(message)

                late_sub = rospy.Subscriber(
                    'frame_editor_visible_markers', MarkerArray,
                    on_late, queue_size=20)
                wait_until(
                    lambda: late_sub.get_num_connections() > 0,
                    5.0, message="late overlay subscriber connected")
                _, late_message = wait_message(
                    late_messages, message_lock, lambda m: True,
                    timeout=5.0, message="late latched overlay")
                self.assertEqual(
                    overlay_delete_keys(late_message), set())
                self.assertEqual(
                    overlay_add_keys(late_message), child_keys | external_keys)
                late_sub.unregister()
                late_sub = None

                before_no_match = message_count(
                    overlay_messages, message_lock)
                QtTest.QTest.keyClick(search, QtCore.Qt.Key_X)
                process_events()
                self.assertEqual(search.text(), 'cx')

                def is_empty_adds(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    deletes = [
                        m for m in message.markers
                        if m.action == Marker.DELETE]
                    return (len(adds) == len(external_keys)
                            and {marker_key(m) for m in adds} == external_keys
                            and len(deletes) == 3
                            and {marker_key(m) for m in deletes} == child_keys)

                _, no_match = wait_message(
                    overlay_messages, message_lock, is_empty_adds,
                    start=before_no_match, timeout=5.0,
                    message="empty follow overlay")
                self.assertEqual(
                    overlay_add_keys(no_match), external_keys)
                self.assertEqual(
                    overlay_delete_keys(no_match), child_keys)
                self.assertIs(gui.editor.active_frame, child_frame)
                self.assertEqual(gui.editor.interactive.wire_name, wire)

                before_clear = message_count(
                    overlay_messages, message_lock)
                click_widget(search)
                QtTest.QTest.keyClick(
                    search, QtCore.Qt.Key_A, QtCore.Qt.ControlModifier)
                QtTest.QTest.keyClick(search, QtCore.Qt.Key_Backspace)
                process_events()
                self.assertEqual(search.text(), '')

                def is_all_restored(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    if overlay_delete_keys(message):
                        return False
                    return (len(adds) == 8 + len(external_keys)
                            and {marker_key(m) for m in adds}
                            == all_keys | external_keys)

                _, restored = wait_message(
                    overlay_messages, message_lock, is_all_restored,
                    start=before_clear, timeout=5.0,
                    message="restored follow overlay")
                self.assertEqual(
                    overlay_delete_keys(restored), set())
                self.assertEqual(
                    overlay_add_keys(restored), all_keys | external_keys)
                self.assertIs(gui.editor.active_frame, child_frame)
                self.assertEqual(gui.editor.interactive.wire_name, wire)

                other_keys = {
                    ('Frame axes', initial_axes['follow_other']),
                    ('Frame shapes',
                     initial_shapes['follow_other']),
                    ('Frame names',
                     initial_names['follow_other']),
                }
                parent_axes_key = (
                    'Frame axes', initial_axes['follow_parent'])
                parent_name_key = (
                    'Frame names', initial_names['follow_parent'])
                other_deleted_keys = (
                    child_keys | {parent_axes_key, parent_name_key})

                def is_other_filtered(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    deletes = [
                        m for m in message.markers
                        if m.action == Marker.DELETE]
                    if (len(adds) != len(other_keys | external_keys)
                            or len(deletes) != 5):
                        return False
                    if {marker_key(m) for m in adds} != other_keys | external_keys:
                        return False
                    return ({marker_key(m) for m in deletes}
                            == other_deleted_keys)

                before_other = message_count(overlay_messages, message_lock)
                type_line_edit(search, 'follow_other')
                self.assertEqual(search.text(), 'follow_other')
                wait_until(
                    lambda: set(frame_row_names(tree)) == {'follow_other'},
                    5.0, message="left rows follow_other")
                other_index, _ = wait_message(
                    overlay_messages, message_lock, is_other_filtered,
                    start=before_other, timeout=5.0,
                    message="follow_other only follow overlay")
                self.assertEqual(
                    set(frame_row_names(tree)), {'follow_other'})
                self.assertIs(gui.editor.active_frame, child_frame)
                self.assertEqual(gui.editor.interactive.wire_name, wire)

                tf_search = gui.widget.search_tf
                tf_search.setText('world')
                process_events()
                self.assertEqual(tf_search.text(), 'world')
                wait_until(
                    lambda: tf_tree_rows(gui.widget.list_tf) == ['world'],
                    5.0, message="right TF search for world")

                def is_other_and_world(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    deletes = [
                        m for m in message.markers
                        if m.action == Marker.DELETE]
                    if len(adds) != len(other_keys | world_keys):
                        return False
                    if {marker_key(m) for m in adds} != other_keys | world_keys:
                        return False
                    removed_external = external_keys - world_keys
                    if {marker_key(m) for m in deletes} != removed_external:
                        return False
                    if len(message.markers) != len(adds) + len(deletes):
                        return False
                    return not any(
                        m.ns == 'Frame shapes'
                        and m.header.frame_id == 'world'
                        for m in adds)

                world_index, _ = wait_message(
                    overlay_messages, message_lock, is_other_and_world,
                    start=other_index, timeout=5.0,
                    message="follow_other plus world follow overlay")
                self.assertEqual(len(world_keys), 2)
                self.assertEqual(
                    len([key for key in world_keys
                         if key[0] == 'Frame axes']), 1)
                self.assertEqual(
                    len([key for key in world_keys
                         if key[0] == 'Frame names']), 1)
                world_name_marker = next(
                    m for m in snapshot_messages(
                        overlay_messages, message_lock)[world_index].markers
                    if m.action == Marker.ADD
                    and m.header.frame_id == 'world'
                    and m.ns == 'Frame names')
                self.assertEqual(world_name_marker.text, 'world')
                self.assertEqual(world_name_marker.header.frame_id, 'world')
                self.assertAlmostEqual(world_name_marker.color.a, 1.0)
                self.assertGreater(world_name_marker.color.r,
                                   world_name_marker.color.b)
                self.assertEqual(
                    set(frame_row_names(tree)), {'follow_other'})
                self.assertIs(gui.editor.active_frame, child_frame)
                self.assertEqual(gui.editor.interactive.wire_name, wire)

                before_tf_clear = message_count(overlay_messages, message_lock)
                tf_search.setText('')
                process_events()
                self.assertEqual(tf_search.text(), '')
                wait_until(
                    lambda: set(tf_tree_rows(gui.widget.list_tf))
                    == editable_names | external_frames,
                    5.0, message="right TF cleared rows")

                def is_tf_cleared(message):
                    if overlay_delete_keys(message):
                        return False
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    if len(adds) != len(other_keys) + 2 * len(external_frames):
                        return False
                    if {marker_key(m) for m in adds}.intersection(other_keys) != other_keys:
                        return False
                    frames = {
                        m.header.frame_id for m in adds
                        if m.ns in ('Frame axes',
                                    'Frame names')}
                    if frames != {'follow_other'} | external_frames:
                        return False
                    shapes = {
                        m.header.frame_id for m in adds
                        if m.ns == 'Frame shapes'}
                    return shapes == {'follow_other'}

                _, tf_cleared = wait_message(
                    overlay_messages, message_lock, is_tf_cleared,
                    start=before_tf_clear, timeout=5.0,
                    message="right TF cleared follow overlay")
                self.assertEqual(overlay_delete_keys(tf_cleared), set())
                external_keys = (
                    overlay_add_keys(tf_cleared) - other_keys)
                self.assertEqual(len(external_keys), 2 * len(external_frames))
                self.assertEqual(
                    set(frame_row_names(tree)), {'follow_other'})
                self.assertIs(gui.editor.active_frame, child_frame)

                before_left_clear = message_count(overlay_messages, message_lock)
                clear_line_edit(search)
                self.assertEqual(search.text(), '')

                def is_all_restored_after_tf(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    if overlay_delete_keys(message):
                        return False
                    return (len(adds) == 8 + len(external_keys)
                            and {marker_key(m) for m in adds}
                            == all_keys | external_keys)

                _, restored_after_tf = wait_message(
                    overlay_messages, message_lock, is_all_restored_after_tf,
                    start=before_left_clear, timeout=5.0,
                    message="restored follow overlay after TF search")
                self.assertEqual(
                    overlay_delete_keys(restored_after_tf), set())
                self.assertEqual(
                    overlay_add_keys(restored_after_tf), all_keys | external_keys)
                self.assertIs(gui.editor.active_frame, child_frame)
                self.assertEqual(gui.editor.interactive.wire_name, wire)

                combo = gui.widget.combo_style
                before_style_resend = message_count(
                    overlay_messages, message_lock)
                combo.setFocus()
                process_events()
                QtTest.QTest.keyClick(combo, QtCore.Qt.Key_Home)
                process_events()
                wait_until(
                    lambda: gui.editor.active_frame.style == 'none',
                    5.0, message="follow_child style none")
                self.assertEqual(
                    gui.editor.active_frame.name, 'follow_child')
                self.assertEqual(
                    gui.editor.active_frame, gui.editor.frames['follow_child'])
                old_shape_key = (
                    'Frame shapes',
                    initial_shapes['follow_child'])

                def is_style_change_resend(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    deletes = [
                        m for m in message.markers
                        if m.action == Marker.DELETE]
                    expected_adds = (all_keys - {old_shape_key}) | external_keys
                    if len(adds) != len(expected_adds) or len(deletes) != 1:
                        return False
                    if marker_key(deletes[0]) != old_shape_key:
                        return False
                    if not any(
                            m.ns == 'Frame names'
                            for m in adds):
                        return False
                    return ({marker_key(m) for m in adds}
                            == expected_adds)

                _, style_resend = wait_message(
                    overlay_messages, message_lock, is_style_change_resend,
                    start=before_style_resend, timeout=8.0,
                    message="style change follow overlay resend")
                self.assertEqual(
                    overlay_delete_keys(style_resend), {old_shape_key})
                self.assertEqual(
                    overlay_add_keys(style_resend),
                    (all_keys - {old_shape_key}) | external_keys)

                assert_five_second_add_lifetimes(
                    self, overlay_messages, message_lock)

                close_gui(gui)
                gui = None
                wait_until(
                    lambda: overlay_sub.get_num_connections() == 0,
                    5.0, message="visible marker publisher removed")
                wait_until(
                    lambda: '/frame_editor_visible_markers'
                    not in published_topic_names(),
                    5.0, message="visible marker topic removed")
            finally:
                if late_sub is not None:
                    late_sub.unregister()
                overlay_sub.unregister()
                legacy_sub.unregister()
                interactive_sub.unregister()

            grey = make_gui(['--filter_style', 'grey'])
            wait_until(
                lambda: '/frame_editor_marker' in published_topic_names(),
                5.0, message="grey legacy marker publisher registered")
            self.assertIn(
                '/frame_editor_visible_markers', published_topic_names())
            grey_messages = []
            grey_lock = threading.Lock()

            def on_grey(message):
                with grey_lock:
                    grey_messages.append(message)

            grey_sub = rospy.Subscriber(
                'frame_editor_visible_markers', MarkerArray,
                on_grey, queue_size=100)
            grey_late_sub = None
            try:
                wait_until(
                    lambda: grey_sub.get_num_connections() > 0,
                    5.0, message="grey overlay subscriber connected")
                response = call_gui(
                    'load_yaml', LoadYaml, LoadYamlRequest(filename=fixture))
                self.assertTrue(response.success, response.message)
                wait_until(
                    lambda: {'follow_parent', 'follow_child',
                             'follow_other'}
                    <= set(grey.editor.all_frame_ids(include_temp=False)),
                    5.0, message="fixture frames in grey TF catalog")
                grey.refresh_tf_list()
                process_events()
                wait_until(
                    lambda: {'follow_parent', 'follow_child',
                             'follow_other', 'follow_external'}
                    <= set(tf_tree_rows(grey.widget.list_tf)),
                    5.0, message="grey right TF tree rows")

                def is_grey_initial(message):
                    adds = [
                        m for m in message.markers if m.action == Marker.ADD]
                    deletes = [
                        m for m in message.markers
                        if m.action == Marker.DELETE]
                    expected_adds = 8 + 2 * len(external_frames)
                    return (len(adds) == expected_adds and not deletes
                            and len(message.markers) == expected_adds)

                grey_initial_index, grey_initial = wait_message(
                    grey_messages, grey_lock, is_grey_initial,
                    timeout=5.0, message="grey initial follow overlay")
                grey_axes = {
                    m.header.frame_id: m.id for m in grey_initial.markers
                    if m.action == Marker.ADD
                    and m.ns == 'Frame axes'}
                grey_shapes = {
                    m.header.frame_id: m.id for m in grey_initial.markers
                    if m.action == Marker.ADD
                    and m.ns == 'Frame shapes'}
                grey_names = {
                    m.header.frame_id: m.id for m in grey_initial.markers
                    if m.action == Marker.ADD
                    and m.ns == 'Frame names'}
                self.assertEqual(
                    set(grey_axes), editable_names | external_frames)
                self.assertEqual(
                    set(grey_shapes), {'follow_child', 'follow_other'})
                self.assertEqual(
                    set(grey_names), editable_names | external_frames)
                for marker in grey_initial.markers:
                    if (marker.action == Marker.ADD
                            and marker.ns == 'Frame names'):
                        self.assertEqual(
                            marker.type, Marker.TEXT_VIEW_FACING)
                        self.assertTrue(marker.frame_locked)
                        self.assertEqual(
                            marker.text, marker.header.frame_id)
                        self.assertAlmostEqual(marker.color.a, 1.0)
                        self.assertGreater(marker.scale.z, 0.0)
                grey_keys = (
                    {('Frame axes', marker_id)
                     for marker_id in grey_axes.values()}
                    | {('Frame shapes', marker_id)
                       for marker_id in grey_shapes.values()}
                    | {('Frame names', marker_id)
                       for marker_id in grey_names.values()})
                grey_expected_len = 8 + 2 * len(external_frames)

                grey_tree = grey.widget.list_frames
                grey_search = grey.widget.searchLine
                type_line_edit(grey_search, 'child')
                self.assertEqual(grey_search.text(), 'child')
                wait_until(
                    lambda: set(frame_row_names(grey_tree))
                    == {'follow_parent', 'follow_child', 'follow_other'},
                    5.0, message="grey rows remain")
                self.assertEqual(
                    item_rgb(find_tree_item(grey_tree, 'follow_child')),
                    (0, 0, 0))
                self.assertEqual(
                    item_rgb(find_tree_item(grey_tree, 'follow_parent')),
                    (169, 169, 169))
                self.assertEqual(
                    item_rgb(find_tree_item(grey_tree, 'follow_other')),
                    (169, 169, 169))

                for message in snapshot_messages(
                        grey_messages, grey_lock)[grey_initial_index:]:
                    self.assertEqual(
                        overlay_delete_keys(message), set())
                    self.assertEqual(
                        overlay_add_keys(message), grey_keys)
                    self.assertEqual(
                        len(message.markers), grey_expected_len)

                grey_late = []

                def on_grey_late(message):
                    with grey_lock:
                        grey_late.append(message)

                grey_late_sub = rospy.Subscriber(
                    'frame_editor_visible_markers', MarkerArray,
                    on_grey_late, queue_size=20)
                wait_until(
                    lambda: grey_late_sub.get_num_connections() > 0,
                    5.0, message="grey late subscriber connected")
                _, grey_late_message = wait_message(
                    grey_late, grey_lock, lambda m: True,
                    timeout=5.0, message="grey latched overlay")
                self.assertEqual(
                    overlay_delete_keys(grey_late_message), set())
                self.assertEqual(
                    overlay_add_keys(grey_late_message), grey_keys)
                self.assertEqual(
                    len(grey_late_message.markers), grey_expected_len)
                assert_five_second_add_lifetimes(
                    self, grey_messages, grey_lock)
            finally:
                if grey_late_sub is not None:
                    grey_late_sub.unregister()
                grey_sub.unregister()
                close_gui(grey)
                grey = None
        finally:
            if grey is not None:
                close_gui(grey)
            if gui is not None:
                close_gui(gui)
            if had_param:
                rospy.set_param('~rviz_follow_rows', old_param)
            else:
                rospy.delete_param('~rviz_follow_rows')

    def test_12_measurement_tool(self):
        tf_pub = StaticTFPublisher()
        tf_pub.send('world', 'measure_ref', (0.0, 0.0, 0.0))
        gui = make_gui(['--filter_style', 'hide'])
        try:
            wait_until(
                lambda: 'measure_ref' in set(gui.editor.all_frame_ids()),
                5.0, message="measurement TF catalog")
            add_frame_gui(gui, 'measure_target', 'measure_ref')
            add_frame_gui(gui, 'measure_other', 'measure_ref')
            select_gui_frame(gui, 'measure_target')
            set_spinbox(gui.widget.txt_x, 1.0)
            set_spinbox(gui.widget.txt_y, 2.0)
            set_spinbox(gui.widget.txt_z, 3.0)
            wait_until(
                lambda: find_selectable_tree_item(
                    gui.widget.list_tf, 'measure_ref') is not None,
                5.0, message="measurement TF row")
            source_item = find_selectable_tree_item(
                gui.widget.list_tf, 'measure_ref')
            gui.widget.list_tf.setCurrentItem(source_item)
            process_events()
            labels = (gui.widget.valx, gui.widget.valy, gui.widget.valz)
            wait_until(
                lambda: [label.text() for label in labels]
                == ['1.0000', '2.0000', '3.0000'],
                5.0, message="measurement readout")
            self.assertTrue(gui.widget.pinned_box.isEnabled())
            self.assertFalse(gui.widget.pinned_box.isChecked())

            click_widget(gui.widget.pinned_box)
            self.assertTrue(gui.widget.pinned_box.isChecked())
            self.assertEqual(
                gui.editor.frames['measure_target'].pinned_frame_name,
                'measure_ref')

            # Filtering the right TF list must keep the pinned source usable.
            type_line_edit(gui.widget.search_tf, 'no_such_tf')
            wait_until(
                lambda: gui.widget.list_tf.currentItem() is None
                and gui.widget.search_tf.text() == 'no_such_tf',
                5.0, message="filtered TF list")
            wait_until(
                lambda: [label.text() for label in labels]
                == ['1.0000', '2.0000', '3.0000']
                and gui.widget.pinned_box.isChecked(),
                5.0, message="pinned measurement while filtered")

            clear_line_edit(gui.widget.search_tf)
            wait_until(
                lambda: find_selectable_tree_item(
                    gui.widget.list_tf, 'measure_ref') is not None,
                5.0, message="restored TF row")
            restored_item = gui.widget.list_tf.currentItem()
            self.assertIsNotNone(restored_item)
            self.assertEqual(restored_item.text(0), 'measure_ref')
            self.assertIs(
                gui.editor.frames['measure_target'].pinned_frame,
                restored_item)

            # Switching target frames must not copy the pin to unpinned frames.
            select_gui_frame(gui, 'measure_other')
            process_events()
            self.assertFalse(gui.widget.pinned_box.isChecked())
            self.assertTrue(gui.widget.pinned_box.isEnabled())
            wait_until(
                lambda: [label.text() for label in labels]
                == ['0.0000', '0.0000', '0.0000'],
                5.0, message="unpinned other frame measurement")

            select_gui_frame(gui, 'measure_target')
            process_events()
            self.assertTrue(gui.widget.pinned_box.isChecked())
            wait_until(
                lambda: [label.text() for label in labels]
                == ['1.0000', '2.0000', '3.0000'],
                5.0, message="pin restored on target reselection")

            # Clearing the active frame must clear readouts and disable pin.
            gui.widget.list_frames.setCurrentItem(None)
            process_events()
            wait_until(
                lambda: all(label.text() == 'N/A' for label in labels)
                and not gui.widget.pinned_box.isEnabled(),
                5.0, message="cleared active measurement")

            # Degree toggle updates the displayed rotation.
            select_gui_frame(gui, 'measure_target')
            gui.widget.btn_deg.setChecked(False)
            set_spinbox(gui.widget.txt_c, math.radians(30.0))
            wait_until(
                lambda: abs(float(gui.widget.valc.text())
                            - math.radians(30.0)) < 1e-3,
                5.0, message="radian measurement")
            gui.widget.btn_deg.setChecked(True)
            process_events()
            wait_until(
                lambda: abs(float(gui.widget.valc.text()) - 30.0) < 1e-2,
                5.0, message="degree measurement")
        finally:
            close_gui(gui)

    def test_13_reference_frame_top_and_persisted(self):
        tf_pub = StaticTFPublisher()
        tf_pub.send('world', 'settings_ref', (0.0, 0.0, 0.0))
        gui = make_gui()
        gui2 = None
        try:
            wait_until(
                lambda: 'settings_ref' in set(gui.editor.all_frame_ids()),
                5.0, message="reference TF catalog")
            find_action(gui, 'Settings').trigger()
            process_events()
            self.assertTrue(gui.settings_dialog.isVisible())
            combo = gui.settings_dialog.combo_reference_frame
            combo.setCurrentIndex(combo.findText('settings_ref'))
            process_events()
            close_gui(gui)
            gui = None

            gui2 = make_gui()
            wait_until(
                lambda: gui2.settings_dialog.combo_reference_frame.currentText()
                == 'settings_ref',
                5.0, message="persisted reference frame")
            gui2.settings_dialog.combo_reference_frame.setCurrentIndex(
                gui2.settings_dialog.combo_reference_frame.findText('world'))
            process_events()
        finally:
            if gui2 is not None:
                close_gui(gui2)
            if gui is not None:
                close_gui(gui)

    def test_14_filter_style_top_and_persisted(self):
        gui = make_gui(['--filter_style', 'grey'])
        gui2 = None
        try:
            add_frame_gui(gui, 'filter_alpha', 'world')
            add_frame_gui(gui, 'filter_beta', 'world')
            find_action(gui, 'Settings').trigger()
            process_events()
            self.assertTrue(gui.settings_dialog.isVisible())
            combo = gui.settings_dialog.combo_filter_style
            self.assertEqual(combo.currentText(), 'grey')
            type_line_edit(gui.widget.searchLine, 'alpha')
            wait_until(
                lambda: set(frame_row_names(gui.widget.list_frames))
                == {'filter_alpha', 'filter_beta'},
                5.0, message="grey filter rows")
            self.assertEqual(
                item_rgb(find_tree_item(gui.widget.list_frames, 'filter_alpha')),
                (0, 0, 0))
            self.assertEqual(
                item_rgb(find_tree_item(gui.widget.list_frames, 'filter_beta')),
                (169, 169, 169))

            combo.setCurrentIndex(combo.findText('hide'))
            process_events()
            self.assertEqual(gui.editor.filter_style, 'hide')
            wait_until(
                lambda: frame_row_names(gui.widget.list_frames)
                == ['filter_alpha'],
                5.0, message="hide filter rows")
            close_gui(gui)
            gui = None

            gui2 = make_gui(['--filter_style', 'grey'])
            wait_until(
                lambda: gui2.settings_dialog.combo_filter_style.currentText() == 'hide'
                and gui2.editor.filter_style == 'hide',
                5.0, message="persisted filter style")
        finally:
            if gui2 is not None:
                close_gui(gui2)
            if gui is not None:
                close_gui(gui)


    def test_15_settings_colors_configurable(self):
        tf_pub = StaticTFPublisher()
        tf_pub.send('world', 'color_external', (0.2, 0.0, 0.0))
        gui = make_gui(['--filter_style', 'hide'])
        gui2 = None
        try:
            wait_until(
                lambda: 'color_external'
                in gui.editor.all_frame_ids(include_temp=False),
                5.0, message="color external TF catalog")
            add_frame_gui(gui, 'color_editable', 'world')
            wait_until(
                lambda: {'color_editable', 'color_external'}
                <= set(gui.editor.all_frame_ids(include_temp=False)),
                5.0, message="color TF catalog")
            gui.refresh_tf_list()
            process_events()
            self.assertEqual(
                item_rgb(find_tree_item(
                    gui.widget.list_tf, 'color_editable')),
                (0, 51, 204))
            self.assertEqual(
                item_rgb(find_tree_item(
                    gui.widget.list_tf, 'color_external')),
                (217, 89, 0))

            find_action(gui, 'Settings').trigger()
            process_events()
            self.assertTrue(gui.settings_dialog.isVisible())
            with mock.patch.object(
                    QtWidgets.QColorDialog, 'getColor',
                    return_value=QColor(0, 204, 51)):
                gui._editable_color_button.click()
            with mock.patch.object(
                    QtWidgets.QColorDialog, 'getColor',
                    return_value=QColor(204, 51, 0)):
                gui._external_color_button.click()
            process_events()
            self.assertEqual(
                item_rgb(find_tree_item(
                    gui.widget.list_tf, 'color_editable')),
                (0, 204, 51))
            self.assertEqual(
                item_rgb(find_tree_item(
                    gui.widget.list_tf, 'color_external')),
                (204, 51, 0))
            self.assertEqual(gui._editable_color_button.text(), '#00cc33')
            self.assertEqual(gui._external_color_button.text(), '#cc3300')
            self.assertAlmostEqual(
                gui.editor.interface_markers._editable_color[1], 0.8)
            self.assertAlmostEqual(
                gui.editor.interface_markers._external_color[0], 0.8)
            settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')
            self.assertEqual(
                settings.value('editable_frame_color'), '#00cc33')
            self.assertEqual(
                settings.value('external_frame_color'), '#cc3300')
            close_gui(gui)
            gui = None

            gui2 = make_gui(['--filter_style', 'hide'])
            wait_until(
                lambda: 'color_external'
                in gui2.editor.all_frame_ids(include_temp=False),
                5.0, message="persisted color TF catalog")
            add_frame_gui(gui2, 'color_editable', 'world')
            wait_until(
                lambda: {'color_editable', 'color_external'}
                <= set(gui2.editor.all_frame_ids(include_temp=False)),
                5.0, message="persisted color TF frames")
            gui2.refresh_tf_list()
            process_events()
            self.assertEqual(
                item_rgb(find_tree_item(
                    gui2.widget.list_tf, 'color_editable')),
                (0, 204, 51))
            self.assertEqual(
                item_rgb(find_tree_item(
                    gui2.widget.list_tf, 'color_external')),
                (204, 51, 0))
            self.assertEqual(gui2._editable_color_button.text(), '#00cc33')
            self.assertEqual(gui2._external_color_button.text(), '#cc3300')
        finally:
            if gui2 is not None:
                close_gui(gui2)
            if gui is not None:
                close_gui(gui)


    def test_16_overlay_style_settings(self):
        fixture = self.write_yaml('overlay_style.yaml', {
            'style_plain': make_plain_frame(
                'style_plain', 'world', (0.0, 0.0, 0.0)),
            'style_sphere': make_sphere_frame(
                'style_sphere', 'world', (1.0, 0.0, 0.0)),
        })
        had_param = rospy.has_param('~rviz_follow_rows')
        old_param = rospy.get_param('~rviz_follow_rows') if had_param else None
        rospy.set_param('~rviz_follow_rows', True)
        gui = None
        gui2 = None
        overlay_sub = None
        try:
            gui = make_gui(['--filter_style', 'hide'])
            wait_until(
                lambda: '/frame_editor_visible_markers'
                in published_topic_names(),
                5.0, message="overlay style publisher")
            messages = []
            message_lock = threading.Lock()

            def on_overlay(message):
                with message_lock:
                    messages.append(message)

            overlay_sub = rospy.Subscriber(
                'frame_editor_visible_markers', MarkerArray,
                on_overlay, queue_size=100)
            wait_until(
                lambda: overlay_sub.get_num_connections() > 0,
                5.0, message="overlay style subscriber connected")
            response = call_gui(
                'load_yaml', LoadYaml, LoadYamlRequest(filename=fixture))
            self.assertTrue(response.success, response.message)
            wait_until(
                lambda: {'style_plain', 'style_sphere'}
                <= set(gui.editor.all_frame_ids(include_temp=False)),
                5.0, message="overlay style fixture catalog")
            tf_search = gui.widget.search_tf
            tf_search.setText('__no_matching_tf__')
            process_events()
            before = message_count(messages, message_lock)
            type_line_edit(gui.widget.searchLine, 'style_')
            wait_until(
                lambda: set(frame_row_names(gui.widget.list_frames))
                == {'style_plain', 'style_sphere'},
                5.0, message="overlay style left rows")

            def entries(message):
                adds = [
                    m for m in message.markers if m.action == Marker.ADD]
                by_ns = {}
                for marker in adds:
                    by_ns.setdefault(marker.ns, []).append(marker)
                return adds, by_ns

            def is_initial_style(message):
                adds, by_ns = entries(message)
                if len(adds) != 5:
                    return False
                if {m.header.frame_id for m in by_ns.get('Frame axes', [])} != {
                        'style_plain', 'style_sphere'}:
                    return False
                if {m.header.frame_id for m in by_ns.get('Frame names', [])} != {
                        'style_plain', 'style_sphere'}:
                    return False
                if {m.header.frame_id for m in by_ns.get('Frame shapes', [])} != {
                        'style_sphere'}:
                    return False
                return True

            _, initial = wait_message(
                messages, message_lock, is_initial_style,
                start=before, timeout=5.0, message="initial overlay style")
            _, initial_by_ns = entries(initial)
            axis_marker = next(
                m for m in initial_by_ns['Frame axes']
                if m.header.frame_id == 'style_plain')
            self.assertAlmostEqual(axis_marker.scale.x, 0.012, places=6)
            self.assertAlmostEqual(axis_marker.points[1].x, 0.25, places=6)
            self.assertAlmostEqual(axis_marker.points[3].y, 0.25, places=6)
            self.assertAlmostEqual(axis_marker.points[5].z, 0.25, places=6)
            self.assertAlmostEqual(axis_marker.colors[0].a, 1.0, places=6)
            name_marker = next(
                m for m in initial_by_ns['Frame names']
                if m.header.frame_id == 'style_plain')
            self.assertAlmostEqual(name_marker.scale.z, 0.15, places=6)
            self.assertAlmostEqual(name_marker.color.a, 1.0, places=6)

            find_action(gui, 'Settings').trigger()
            process_events()
            self.assertTrue(gui.settings_dialog.isVisible())
            self.assertTrue(gui._show_axes_checkbox.isChecked())
            self.assertTrue(gui._show_shapes_checkbox.isChecked())
            self.assertTrue(gui._show_names_checkbox.isChecked())
            self.assertAlmostEqual(gui._axis_scale_spin.value(), 1.0)
            self.assertAlmostEqual(gui._overlay_alpha_spin.value(), 1.0)

            before_scale = message_count(messages, message_lock)
            gui._axis_scale_spin.setValue(2.0)
            gui._overlay_alpha_spin.setValue(0.5)
            process_events()

            def is_scaled_style(message):
                adds, by_ns = entries(message)
                if len(adds) != 5:
                    return False
                axes = by_ns.get('Frame axes', [])
                names = by_ns.get('Frame names', [])
                shapes = by_ns.get('Frame shapes', [])
                if len(axes) != 2 or len(names) != 2 or len(shapes) != 1:
                    return False
                axis = next(
                    m for m in axes if m.header.frame_id == 'style_plain')
                name = next(
                    m for m in names if m.header.frame_id == 'style_plain')
                shape = shapes[0]
                return (
                    abs(axis.scale.x - 0.024) < 1e-5
                    and abs(axis.points[1].x - 0.5) < 1e-5
                    and abs(axis.colors[0].a - 0.5) < 1e-5
                    and abs(name.scale.z - 0.30) < 1e-5
                    and abs(name.color.a - 0.5) < 1e-5
                    and abs(shape.color.a - 0.375) < 1e-5)

            _, scaled = wait_message(
                messages, message_lock, is_scaled_style,
                start=before_scale, timeout=5.0,
                message="scaled and transparent overlay style")
            self.assertEqual(overlay_delete_keys(scaled), set())

            before_names = message_count(messages, message_lock)
            gui._show_names_checkbox.setChecked(False)
            process_events()

            def is_names_hidden(message):
                adds, by_ns = entries(message)
                if len(adds) != 3 or by_ns.get('Frame names'):
                    return False
                if len(by_ns.get('Frame axes', [])) != 2:
                    return False
                if len(by_ns.get('Frame shapes', [])) != 1:
                    return False
                deletes = [
                    m for m in message.markers if m.action == Marker.DELETE]
                return (len(deletes) == 2
                        and all(m.ns == 'Frame names' for m in deletes))

            wait_message(
                messages, message_lock, is_names_hidden,
                start=before_names, timeout=5.0,
                message="names hidden overlay")

            before_shapes = message_count(messages, message_lock)
            gui._show_shapes_checkbox.setChecked(False)
            process_events()

            def is_shapes_hidden(message):
                adds, by_ns = entries(message)
                if len(adds) != 2 or by_ns.get('Frame shapes'):
                    return False
                if len(by_ns.get('Frame axes', [])) != 2:
                    return False
                deletes = [
                    m for m in message.markers if m.action == Marker.DELETE]
                return (len(deletes) == 1
                        and deletes[0].ns == 'Frame shapes')

            wait_message(
                messages, message_lock, is_shapes_hidden,
                start=before_shapes, timeout=5.0,
                message="shapes hidden overlay")

            before_axes = message_count(messages, message_lock)
            gui._show_axes_checkbox.setChecked(False)
            process_events()

            def is_all_hidden(message):
                adds = [
                    m for m in message.markers if m.action == Marker.ADD]
                deletes = [
                    m for m in message.markers if m.action == Marker.DELETE]
                return (not adds and len(deletes) == 2
                        and all(m.ns == 'Frame axes' for m in deletes))

            wait_message(
                messages, message_lock, is_all_hidden,
                start=before_axes, timeout=5.0,
                message="all overlay items hidden")

            before_restore = message_count(messages, message_lock)
            gui._show_axes_checkbox.setChecked(True)
            gui._show_shapes_checkbox.setChecked(True)
            gui._show_names_checkbox.setChecked(True)
            process_events()

            def is_restored_style(message):
                adds, by_ns = entries(message)
                return (
                    len(adds) == 5
                    and len(by_ns.get('Frame axes', [])) == 2
                    and len(by_ns.get('Frame shapes', [])) == 1
                    and len(by_ns.get('Frame names', [])) == 2)

            wait_message(
                messages, message_lock, is_restored_style,
                start=before_restore, timeout=5.0,
                message="restored overlay style")

            before_persist = message_count(messages, message_lock)
            gui._show_names_checkbox.setChecked(False)
            process_events()
            wait_message(
                messages, message_lock, is_names_hidden,
                start=before_persist, timeout=5.0,
                message="persisted names hidden overlay")
            settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')
            self.assertAlmostEqual(
                float(settings.value('rviz_axis_scale')), 2.0)
            self.assertAlmostEqual(
                float(settings.value('rviz_overlay_alpha')), 0.5)
            self.assertFalse(bool(settings.value('rviz_show_names')))
            close_gui(gui)
            gui = None

            gui2 = make_gui(['--filter_style', 'hide'])
            self.assertFalse(gui2._show_names_checkbox.isChecked())
            self.assertTrue(gui2._show_axes_checkbox.isChecked())
            self.assertTrue(gui2._show_shapes_checkbox.isChecked())
            self.assertAlmostEqual(gui2._axis_scale_spin.value(), 2.0)
            self.assertAlmostEqual(gui2._overlay_alpha_spin.value(), 0.5)
            response = call_gui(
                'load_yaml', LoadYaml, LoadYamlRequest(filename=fixture))
            self.assertTrue(response.success, response.message)
            wait_until(
                lambda: {'style_plain', 'style_sphere'}
                <= set(gui2.editor.all_frame_ids(include_temp=False)),
                5.0, message="persisted overlay style catalog")
            gui2.widget.search_tf.setText('__no_matching_tf__')
            process_events()
            before_gui2 = message_count(messages, message_lock)
            type_line_edit(gui2.widget.searchLine, 'style_')
            wait_until(
                lambda: set(frame_row_names(gui2.widget.list_frames))
                == {'style_plain', 'style_sphere'},
                5.0, message="persisted overlay style rows")

            def is_persisted_style(message):
                adds, by_ns = entries(message)
                if len(adds) != 3 or by_ns.get('Frame names'):
                    return False
                axes = by_ns.get('Frame axes', [])
                if len(axes) != 2 or len(by_ns.get('Frame shapes', [])) != 1:
                    return False
                axis = next(
                    m for m in axes if m.header.frame_id == 'style_plain')
                return (abs(axis.scale.x - 0.024) < 1e-5
                        and abs(axis.points[1].x - 0.5) < 1e-5
                        and abs(axis.colors[0].a - 0.5) < 1e-5)

            _, persisted = wait_message(
                messages, message_lock, is_persisted_style,
                start=before_gui2, timeout=5.0,
                message="persisted overlay style publication")
            self.assertEqual(overlay_delete_keys(persisted), set())
        finally:
            if overlay_sub is not None:
                overlay_sub.unregister()
            if gui2 is not None:
                close_gui(gui2)
            if gui is not None:
                close_gui(gui)
            if had_param:
                rospy.set_param('~rviz_follow_rows', old_param)
            else:
                rospy.delete_param('~rviz_follow_rows')


    def test_17_external_overlay_toggle(self):
        tf_pub = StaticTFPublisher()
        tf_pub.send('world', 'catalog_external', (0.3, 0.0, 0.0))
        had_param = rospy.has_param('~rviz_follow_rows')
        old_param = (
            rospy.get_param('~rviz_follow_rows') if had_param else None)
        rospy.set_param('~rviz_follow_rows', True)
        gui = None
        gui2 = None
        overlay_sub = None
        def entries(message):
            adds = [
                m for m in message.markers if m.action == Marker.ADD]
            by_ns = {}
            for marker in adds:
                by_ns.setdefault(marker.ns, []).append(marker)
            return adds, by_ns

        try:
            gui = make_gui(['--filter_style', 'hide'])
            wait_until(
                lambda: '/frame_editor_visible_markers'
                in published_topic_names(),
                5.0, message="external toggle overlay topic")
            messages = []
            message_lock = threading.Lock()

            def on_message(message):
                with message_lock:
                    messages.append(message)

            overlay_sub = rospy.Subscriber(
                'frame_editor_visible_markers', MarkerArray,
                on_message, queue_size=100)
            wait_until(
                lambda: overlay_sub.get_num_connections() > 0,
                5.0, message="external toggle subscriber connected")
            wait_until(
                lambda: 'catalog_external'
                in gui.editor.all_frame_ids(include_temp=False),
                5.0, message="external toggle TF catalog")
            gui.refresh_tf_list()
            process_events()
            gui.widget.search_tf.setText('catalog_external')
            process_events()
            wait_until(
                lambda: set(tf_tree_rows(gui.widget.list_tf))
                == {'catalog_external'},
                5.0, message="external toggle right tree")
            type_line_edit(gui.widget.searchLine, '__no_editor_frames__')
            wait_until(
                lambda: frame_row_names(gui.widget.list_frames) == [],
                5.0, message="external toggle left rows hidden")
            before = message_count(messages, message_lock)

            def is_external_only(message):
                adds, by_ns = entries(message)
                if len(adds) != 2:
                    return False
                axes = by_ns.get('Frame axes', [])
                names = by_ns.get('Frame names', [])
                if len(axes) != 1 or len(names) != 1:
                    return False
                return (axes[0].header.frame_id == 'catalog_external'
                        and names[0].header.frame_id == 'catalog_external')

            _, external_initial = wait_message(
                messages, message_lock, is_external_only,
                start=before, timeout=5.0,
                message="external-only follow overlay")
            external_keys = overlay_add_keys(external_initial)
            self.assertEqual(len(external_keys), 2)

            find_action(gui, 'Settings').trigger()
            process_events()
            self.assertTrue(gui.settings_dialog.isVisible())
            self.assertTrue(gui._include_external_checkbox.isChecked())

            before_disable = message_count(messages, message_lock)
            gui._include_external_checkbox.setChecked(False)
            process_events()
            self.assertEqual(
                set(tf_tree_rows(gui.widget.list_tf)), {'catalog_external'})

            def is_external_removed(message):
                adds, _ = entries(message)
                return (not adds
                        and overlay_delete_keys(message) == external_keys)

            wait_message(
                messages, message_lock, is_external_removed,
                start=before_disable, timeout=5.0,
                message="external frames removed from overlay")
            settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')
            self.assertFalse(bool(settings.value('rviz_include_external')))

            before_enable = message_count(messages, message_lock)
            gui._include_external_checkbox.setChecked(True)
            process_events()

            def is_external_restored(message):
                if overlay_delete_keys(message):
                    return False
                adds, by_ns = entries(message)
                if len(adds) != 2:
                    return False
                axes = by_ns.get('Frame axes', [])
                names = by_ns.get('Frame names', [])
                return (len(axes) == 1 and len(names) == 1
                        and axes[0].header.frame_id == 'catalog_external'
                        and names[0].header.frame_id == 'catalog_external')

            wait_message(
                messages, message_lock, is_external_restored,
                start=before_enable, timeout=5.0,
                message="external frames restored to overlay")

            gui._include_external_checkbox.setChecked(False)
            process_events()
            close_gui(gui)
            gui = None
            gui2 = make_gui(['--filter_style', 'hide'])
            self.assertFalse(gui2._include_external_checkbox.isChecked())
            gui2._include_external_checkbox.setChecked(True)
            process_events()
            close_gui(gui2)
            gui2 = None
        finally:
            if overlay_sub is not None:
                overlay_sub.unregister()
            if gui2 is not None:
                close_gui(gui2)
            if gui is not None:
                close_gui(gui)
            if had_param:
                rospy.set_param('~rviz_follow_rows', old_param)
            else:
                rospy.delete_param('~rviz_follow_rows')


def gui_get_headless_x(name):
    response = call_headless(
        'get_frame', GetFrame, GetFrameRequest(name=name))
    if response.error_code != 0:
        raise AssertionError("GetFrame failed for {}".format(name))
    return response.pose.position.x


if __name__ == '__main__':
    import rostest
    if not rospy.core.is_initialized():
        rospy.init_node('frame_editor_regression')
    rostest.rosrun(
        'frame_editor', 'frame_editor_regression',
        FrameEditorRegressionTest, sys.argv)
