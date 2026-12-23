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

from geometry_msgs.msg import (
    Pose, PoseStamped, Transform, TransformStamped, Twist, Vector3)
from nav_msgs.msg import Path as NavPath
from rosgraph_msgs.msg import Log
from trajectory_msgs.msg import (
    MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint)
from visualization_msgs.msg import (
    InteractiveMarkerFeedback,
    InteractiveMarkerInit,
    Marker,
    MarkerArray,
)

from python_qt_binding import QtCore, QtWidgets, QtTest
from python_qt_binding.QtGui import QColor

QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_DontUseNativeDialogs, True)

from frame_editor.editor import FrameEditor
from frame_editor.objects import Frame
from frame_editor.path_preview import build_preview, sample_preview
from frame_editor.paths import (
    CartesianPath,
    CartesianSample,
    FramePath,
    read_paths,
    write_paths,
)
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
    SendPath,
    SendPathRequest,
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


def pump(seconds=0.3):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        process_events()
        time.sleep(0.01)
    process_events()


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


def schedule_modal(handler):
    def attempt():
        dialog = QtWidgets.QApplication.activeModalWidget()
        if dialog is None:
            QtCore.QTimer.singleShot(5, attempt)
            return
        handler(dialog)
    QtCore.QTimer.singleShot(0, attempt)


def click_dialog_button(dialog, which):
    box = dialog.findChild(QtWidgets.QDialogButtonBox)
    button = box.button(which)
    if button is None:
        raise AssertionError("Dialog button not found")
    click_button(button)


def click_dialog_ok(dialog):
    click_dialog_button(dialog, QtWidgets.QDialogButtonBox.Ok)


def answer_input_dialog(text):
    def handler(dialog):
        edit = dialog.findChild(QtWidgets.QLineEdit)
        edit.setText(text)
        click_dialog_ok(dialog)
    return handler


def click_button_with_dialog(button, handler):
    schedule_modal(handler)
    click_button(button)
    process_events()


def click_table_cell(table, row, column, fraction=0.5):
    index = table.model().index(row, column)
    table.scrollTo(index)
    process_events()
    rect = table.visualRect(index)
    point = QtCore.QPoint(
        rect.left() + max(2, int(rect.width() * fraction)),
        rect.center().y())
    QtTest.QTest.mouseClick(
        table.viewport(), QtCore.Qt.LeftButton,
        QtCore.Qt.NoModifier, point)
    process_events()


def click_table_checkbox(table, row):
    index = table.model().index(row, 0)
    table.scrollTo(index)
    process_events()
    rect = table.visualRect(index)
    point = QtCore.QPoint(rect.left() + 10, rect.center().y())
    QtTest.QTest.mouseClick(
        table.viewport(), QtCore.Qt.LeftButton,
        QtCore.Qt.NoModifier, point)
    process_events()


def select_route_row(panel, row):
    click_table_cell(panel.route_list, row, 1)


def add_frame_waypoint_via_ui(panel, name):
    def handler(dialog):
        dialog.combo.setEditText(name)
        click_dialog_ok(dialog)
    click_button_with_dialog(panel.btn_add_frame, handler)


def fill_sample_dialog(
        dialog, time_s=None, position=None, orientation=None, velocity=None):
    if time_s is not None:
        dialog.edit_time.setText(str(time_s))
    for edits, values in (
            (dialog.position_edits, position),
            (dialog.orientation_edits, orientation),
            (dialog.velocity_edits, velocity)):
        if values is not None:
            for edit, value in zip(edits, values):
                edit.setText(str(value))


def add_sample_via_ui(panel, **fields):
    def handler(dialog):
        fill_sample_dialog(dialog, **fields)
        click_dialog_ok(dialog)
    click_button_with_dialog(panel.btn_add_sample, handler)


def edit_sample_via_ui(panel, **fields):
    def handler(dialog):
        fill_sample_dialog(dialog, **fields)
        click_dialog_ok(dialog)
    click_button_with_dialog(panel.btn_edit_sample, handler)


def message_has_add(message, namespace=None, marker_id=None):
    for marker in message.markers:
        if marker.action != Marker.ADD:
            continue
        if namespace is not None and marker.ns != namespace:
            continue
        if marker_id is not None and marker.id != marker_id:
            continue
        return True
    return False


def message_add_markers(message):
    return [
        marker for marker in message.markers
        if marker.action == Marker.ADD]


def preview_triad_position(message):
    for marker in message.markers:
        if marker.action == Marker.ADD and \
                marker.ns == 'Path preview' and marker.id == 0:
            return (
                marker.pose.position.x,
                marker.pose.position.y,
                marker.pose.position.z)
    return None


def make_trajectory_message(joint_names, points, frame_id='world'):
    message = MultiDOFJointTrajectory()
    message.header.frame_id = frame_id
    message.joint_names = list(joint_names)
    for time_s, position, orientation, velocity in points:
        point = MultiDOFJointTrajectoryPoint()
        point.time_from_start = rospy.Duration.from_sec(float(time_s))
        transform = Transform()
        transform.translation = Vector3(*position)
        transform.rotation.x = orientation[0]
        transform.rotation.y = orientation[1]
        transform.rotation.z = orientation[2]
        transform.rotation.w = orientation[3]
        twist = Twist()
        twist.linear = Vector3(*velocity)
        twist.angular = Vector3(0.1, 0.2, 0.3)
        point.transforms = [transform]
        point.velocities = [twist]
        point.accelerations = []
        message.points.append(point)
    return message


def publish_until(publisher, message, done, timeout=4.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        publisher.publish(message)
        process_events()
        if done():
            return True
        time.sleep(0.03)
    process_events()
    return bool(done())


def close_enough(first, second, places=5):
    return all(
        abs(float(a) - float(b)) < 10.0 ** (-places)
        for a, b in zip(first, second))


def quaternion_close(first, second, places=6):
    dot = abs(sum(float(a) * float(b) for a, b in zip(first, second)))
    return abs(dot - 1.0) < 10.0 ** (-places)


class MarkerPublisherCollector(object):
    """Simple marker collector used by the paths tests."""

    def __init__(self, topic):
        self.topic = topic
        self.messages = []
        self.lock = threading.Lock()
        self.subscriber = rospy.Subscriber(
            topic, MarkerArray, self._callback, queue_size=200)

    def _callback(self, message):
        with self.lock:
            self.messages.append(message)

    def wait_connected(self, timeout=5.0):
        wait_until(
            lambda: self.subscriber.get_num_connections() > 0,
            timeout, message="marker subscription {}".format(self.topic))

    def start(self):
        with self.lock:
            return len(self.messages)

    def snapshot(self):
        with self.lock:
            return list(self.messages)

    def wait_for(self, predicate, start=0, timeout=5.0, message="marker"):
        return wait_message(
            self.messages, self.lock, predicate, start, timeout, message)

    def close(self):
        try:
            self.subscriber.unregister()
        except Exception:
            pass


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
            'rviz_path_scale': settings.value('rviz_path_scale'),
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
            self.assertAlmostEqual(gui._path_scale_spin.value(), 1.0)
            self.assertAlmostEqual(gui._overlay_alpha_spin.value(), 1.0)

            before_scale = message_count(messages, message_lock)
            gui._axis_scale_spin.setValue(2.0)
            gui._path_scale_spin.setValue(0.5)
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
                float(settings.value('rviz_path_scale')), 0.5)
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
            self.assertAlmostEqual(gui2._path_scale_spin.value(), 0.5)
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


    def test_18_paths_file_and_live_frame_overlay(self):
        tf_pub = StaticTFPublisher()
        tf_pub.send('world', 'paths_external', (2.0, 1.0, 0.0))
        wait_transform(Frame.tf_buffer, 'world', 'paths_external')
        gui = None
        routes_sub = None
        preview_sub = None
        saved_path = self.yaml_path('paths_overlay')
        saved_file = saved_path + '.yaml'
        try:
            gui = make_gui()
            panel = gui.interface_paths
            routes_sub = MarkerPublisherCollector('/frame_editor_paths')
            preview_sub = MarkerPublisherCollector(
                '/frame_editor_path_preview')
            gui.widget.editor_tabs.setCurrentWidget(
                gui.widget.paths_page)
            process_events()
            routes_sub.wait_connected()
            preview_sub.wait_connected()

            add_frame_gui(gui, 'paths_start', 'world')
            add_frame_gui(gui, 'paths_middle', 'world')
            call_gui(
                'set_frame', SetFrame,
                SetFrameRequest(
                    name='paths_start', parent='world',
                    pose=make_pose((0.0, 0.0, 0.0))))
            call_gui(
                'set_frame', SetFrame,
                SetFrameRequest(
                    name='paths_middle', parent='world',
                    pose=make_pose((1.0, 0.0, 0.0))))
            wait_transform(Frame.tf_buffer, 'world', 'paths_start')
            wait_transform(Frame.tf_buffer, 'world', 'paths_middle')
            process_events()
            undo_count = gui.editor.undo_stack.count()

            self.assertEqual(panel.route_list.rowCount(), 0)
            self.assertFalse(panel.is_dirty())
            click_button(panel.btn_new_frame_path)
            self.assertEqual(panel.route_list.rowCount(), 1)
            self.assertEqual(panel._routes[0].path.name, 'New path')
            self.assertEqual(
                panel.route_list.item(0, 0).checkState(),
                QtCore.Qt.Checked)
            self.assertIn('*', panel.lab_file_name.text())

            add_frame_waypoint_via_ui(panel, 'paths_start')
            add_frame_waypoint_via_ui(panel, 'paths_middle')
            add_frame_waypoint_via_ui(panel, 'paths_start')
            add_frame_waypoint_via_ui(panel, 'paths_external')
            self.assertEqual(
                panel._routes[0].path.waypoints,
                ('paths_start', 'paths_middle', 'paths_start',
                 'paths_external'))
            click_table_cell(panel.waypoint_table, 3, 1)
            click_button(panel.btn_move_up)
            self.assertEqual(
                panel._routes[0].path.waypoints,
                ('paths_start', 'paths_middle', 'paths_external',
                 'paths_start'))
            wait_until(
                lambda: all(
                    panel.waypoint_table.item(row, 2).text() == 'OK'
                    for row in range(panel.waypoint_table.rowCount())),
                5.0, message="frame waypoint statuses resolved")

            click_button(panel.btn_new_cartesian_path)
            self.assertEqual(panel.route_list.rowCount(), 2)
            self.assertEqual(
                panel._routes[1].path.name, 'New trajectory')
            self.assertEqual(
                panel._routes[1].path.reference_frame, 'world')
            for _ in range(2):
                click_button_with_dialog(
                    panel.btn_add_sample, lambda dialog: click_dialog_ok(dialog))
            self.assertEqual(len(panel._routes[1].path.samples), 2)
            self.assertEqual(
                [sample.time_s
                 for sample in panel._routes[1].path.samples],
                [0.0, 1.0])

            select_route_row(panel, 0)
            frames_ns = panel._routes[0].namespace
            cart_ns = panel._routes[1].namespace
            routes_sub.wait_for(
                lambda message: message_has_add(message, frames_ns, 0),
                0, 5.0, "frame route markers")
            routes_sub.wait_for(
                lambda message: message_has_add(message, cart_ns, 0),
                0, 5.0, "cartesian route markers")

            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getSaveFileName',
                    return_value=(saved_path, '')):
                click_button(panel.btn_save_as)
            self.assertTrue(os.path.isfile(saved_file))
            self.assertEqual(panel._full_file_path, saved_file)
            self.assertIn(os.path.basename(saved_file),
                          panel.lab_file_name.text())
            self.assertNotIn('*', panel.lab_file_name.text())
            self.assertEqual(gui.editor.undo_stack.count(), undo_count)
            with open(saved_file, 'r') as stream:
                saved_data = yaml.safe_load(stream)
            self.assertEqual(saved_data['version'], 1)
            self.assertEqual(
                [path['name'] for path in saved_data['paths']],
                ['New path', 'New trajectory'])
            self.assertEqual(
                saved_data['paths'][0]['waypoints'],
                ['paths_start', 'paths_middle', 'paths_external',
                 'paths_start'])
            self.assertEqual(saved_data['paths'][0]['kind'], 'frames')
            self.assertEqual(saved_data['paths'][0]['duration_s'], 6.0)
            self.assertEqual(
                saved_data['paths'][1]['kind'], 'cartesian')
            self.assertEqual(
                len(saved_data['paths'][1]['samples']), 2)

            # Unchecking the Cartesian row deletes only its marker keys.
            delete_start = routes_sub.start()
            click_table_checkbox(panel.route_list, 1)
            self.assertEqual(
                panel.route_list.item(0, 0).checkState(),
                QtCore.Qt.Checked)
            self.assertEqual(
                panel.route_list.item(1, 0).checkState(),
                QtCore.Qt.Unchecked)
            self.assertEqual(panel.route_list.currentRow(), 0)
            _, delete_message = routes_sub.wait_for(
                lambda message: overlay_delete_keys(message) == {
                    (cart_ns, 0), (cart_ns, 1)},
                delete_start, 5.0, "unchecked cartesian marker delete")
            self.assertEqual(overlay_add_keys(delete_message), set())
            self.assertNotIn('*', panel.lab_file_name.text())

            # Tab switch and Frames search do not affect checked paths.
            tab_start = routes_sub.start()
            gui.widget.editor_tabs.setCurrentWidget(
                gui.widget.frames_page)
            process_events()
            gui.widget.searchLine.setText('paths')
            pump(0.4)
            self.assertEqual(
                panel.route_list.item(0, 0).checkState(),
                QtCore.Qt.Checked)
            self.assertEqual(
                panel.route_list.item(1, 0).checkState(),
                QtCore.Qt.Unchecked)
            self.assertFalse(any(
                overlay_delete_keys(message) & {(frames_ns, 0)}
                for message in routes_sub.snapshot()[tab_start:]))
            gui.widget.searchLine.setText('')
            gui.widget.editor_tabs.setCurrentWidget(gui.widget.paths_page)
            process_events()

            # Rename via service, Undo/Redo from Frames, Save YAML.
            call_gui(
                'rename_frame', RenameFrame,
                RenameFrameRequest(
                    source_name='paths_middle',
                    new_name='paths_middle_renamed'))
            wait_until(
                lambda: panel._routes[0].path.waypoints == (
                    'paths_start', 'paths_middle_renamed',
                    'paths_external', 'paths_start'),
                5.0, message="renamed waypoint followed")
            wait_until(
                lambda: panel.waypoint_table.item(1, 1).text() ==
                'paths_middle_renamed',
                5.0, message="renamed waypoint row")
            self.assertIn('*', panel.lab_file_name.text())

            find_action(gui, 'Undo').trigger()
            process_events()
            wait_until(
                lambda: panel._routes[0].path.waypoints == (
                    'paths_start', 'paths_middle',
                    'paths_external', 'paths_start'),
                5.0, message="undo restored waypoint name")
            self.assertNotIn('*', panel.lab_file_name.text())
            find_action(gui, 'Redo').trigger()
            process_events()
            wait_until(
                lambda: panel._routes[0].path.waypoints == (
                    'paths_start', 'paths_middle_renamed',
                    'paths_external', 'paths_start'),
                5.0, message="redo applied waypoint rename")
            self.assertIn('*', panel.lab_file_name.text())
            click_button(panel.btn_save)
            self.assertNotIn('*', panel.lab_file_name.text())
            with open(saved_file, 'r') as stream:
                saved_data = yaml.safe_load(stream)
            self.assertEqual(
                saved_data['paths'][0]['waypoints'][1],
                'paths_middle_renamed')

            # Remove managed middle frame: stale transform stays cached,
            # row remains, Missing, no cross-gap edge.
            line_start = routes_sub.start()
            call_gui(
                'remove_frame', RemoveFrame,
                RemoveFrameRequest(name='paths_middle_renamed'))
            wait_until(
                lambda: 'paths_middle_renamed' not in gui.editor.frames,
                5.0, message="middle frame removed")
            wait_until(
                lambda: panel.waypoint_table.rowCount() == 4 and
                panel.waypoint_table.item(1, 2).text() == 'Missing',
                5.0, message="missing waypoint status")
            self.assertEqual(
                panel._routes[0].path.waypoints[1],
                'paths_middle_renamed')
            _, line_message = routes_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == frames_ns and marker.id == 0 and
                    len(marker.points) == 2
                    for marker in message.markers),
                line_start, 5.0, "route without cross-gap edge")
            add_markers = message_add_markers(line_message)
            line_marker = [
                marker for marker in add_markers
                if marker.ns == frames_ns and marker.id == 0][0]
            self.assertAlmostEqual(line_marker.points[0].x, 2.0, places=4)
            self.assertAlmostEqual(line_marker.points[0].y, 1.0, places=4)
            self.assertAlmostEqual(line_marker.points[1].x, 0.0, places=4)
            self.assertAlmostEqual(line_marker.points[1].y, 0.0, places=4)
            label_markers = {
                marker.id: marker.text
                for marker in add_markers
                if marker.ns == frames_ns and marker.type ==
                Marker.TEXT_VIEW_FACING}
            self.assertEqual(
                label_markers, {2: '1', 4: '3', 5: '4'})
            points_marker = [
                marker for marker in add_markers
                if marker.ns == frames_ns and marker.id == 1][0]
            self.assertEqual(len(points_marker.points), 3)

            select_route_row(panel, 0)
            preview_start = preview_sub.start()
            click_button(panel.btn_play)
            process_events()
            self.assertFalse(panel._preview_active)
            self.assertEqual(
                panel.lab_preview_message.text(),
                "Waypoint 2 'paths_middle_renamed' is unresolved "
                "(missing TF)")
            pump(0.3)
            self.assertFalse(any(
                marker.action == Marker.ADD
                for message in preview_sub.snapshot()[preview_start:]
                for marker in message.markers))

            # Re-add the frame: status and markers recover.
            recover_start = routes_sub.start()
            add_frame_gui(gui, 'paths_middle_renamed', 'world')
            call_gui(
                'set_frame', SetFrame,
                SetFrameRequest(
                    name='paths_middle_renamed', parent='world',
                    pose=make_pose((1.0, 0.0, 0.0))))
            wait_transform(
                Frame.tf_buffer, 'world', 'paths_middle_renamed')
            wait_until(
                lambda: panel.waypoint_table.rowCount() == 4 and
                panel.waypoint_table.item(1, 2).text() == 'OK',
                5.0, message="waypoint recovered")
            routes_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == frames_ns and marker.id == 0 and
                    len(marker.points) == 6
                    for marker in message.markers),
                recover_start, 5.0, "recovered route geometry")
            click_button(panel.btn_play)
            wait_until(
                lambda: panel._preview_active, 2.0,
                message="preview starts after recovery")
            click_button(panel.btn_stop)
            process_events()
            self.assertFalse(panel._preview_active)

            # Reopen saved YAML: only first path checked and selected.
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(saved_file, '')):
                click_button(panel.btn_open)
            process_events()
            self.assertEqual(panel.route_list.rowCount(), 2)
            self.assertEqual(
                panel.route_list.item(0, 0).checkState(),
                QtCore.Qt.Checked)
            self.assertEqual(
                panel.route_list.item(1, 0).checkState(),
                QtCore.Qt.Unchecked)
            self.assertEqual(panel.route_list.currentRow(), 0)
            self.assertNotIn('*', panel.lab_file_name.text())
            self.assertEqual(
                os.path.basename(panel._full_file_path),
                os.path.basename(saved_file))
            self.assertEqual(
                panel._routes[0].path.waypoints,
                ('paths_start', 'paths_middle_renamed',
                 'paths_external', 'paths_start'))

            # Malformed files and cancelled Open leave state untouched.
            before_routes = [
                (route.path.name, route.checked)
                for route in panel._routes]
            before_selection = panel._selected_route_id
            before_label = panel.lab_file_name.text()
            before_full_path = panel._full_file_path
            duplicate_file = self.write_yaml_raw(
                'paths_duplicate_key.yaml',
                'version: 1\n'
                'paths:\n'
                '  - name: A\n'
                '    kind: frames\n'
                '    duration_s: 6.0\n'
                '    waypoints: []\n'
                '    duration_s: 7.0\n')
            radians_file = self.write_yaml_raw(
                'paths_radians.yaml',
                'version: 1\n'
                'paths:\n'
                '  - name: A\n'
                '    kind: frames\n'
                '    duration_s: !radians 6.0\n'
                '    waypoints: []\n')
            for bad_file in (duplicate_file, radians_file):
                warnings = []

                def warning_handler(parent, title, text, *args):
                    warnings.append((title, text))
                    return QtWidgets.QMessageBox.Ok

                with mock.patch.object(
                        QtWidgets.QFileDialog, 'getOpenFileName',
                        return_value=(bad_file, '')), \
                     mock.patch.object(
                        QtWidgets.QMessageBox, 'warning',
                        side_effect=warning_handler):
                    click_button(panel.btn_open)
                process_events()
                self.assertTrue(
                    any(title == 'Open failed' for title, _ in warnings))
                self.assertEqual(
                    [(route.path.name, route.checked)
                     for route in panel._routes], before_routes)
                self.assertEqual(
                    panel._selected_route_id, before_selection)
                self.assertEqual(panel.lab_file_name.text(), before_label)
                self.assertEqual(panel._full_file_path, before_full_path)
                self.assertEqual(
                    panel.route_list.item(0, 0).checkState(),
                    QtCore.Qt.Checked)
                self.assertEqual(
                    panel.route_list.item(1, 0).checkState(),
                    QtCore.Qt.Unchecked)

            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=('', '')):
                click_button(panel.btn_open)
            process_events()
            self.assertEqual(
                [(route.path.name, route.checked)
                 for route in panel._routes], before_routes)
            self.assertEqual(panel.lab_file_name.text(), before_label)

            # Failed Save keeps filename, dirty state and destination.
            select_route_row(panel, 0)
            panel.duration_edit.setText('7.5')
            panel.duration_edit.editingFinished.emit()
            process_events()
            self.assertIn('*', panel.lab_file_name.text())
            old_content = open(saved_file, 'r').read()
            old_label = panel.lab_file_name.text()
            old_path = panel._full_file_path
            warnings = []

            def save_warning(parent, title, text, *args):
                warnings.append((title, text))
                return QtWidgets.QMessageBox.Ok

            bad_target = os.path.join(
                self.tmpdir, 'paths_missing_dir', 'out.yaml')
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getSaveFileName',
                    return_value=(bad_target, '')), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    side_effect=save_warning):
                click_button(panel.btn_save_as)
            process_events()
            self.assertTrue(
                any(title == 'Save failed' for title, _ in warnings))
            self.assertEqual(panel._full_file_path, old_path)
            self.assertEqual(panel.lab_file_name.text(), old_label)
            self.assertEqual(open(saved_file, 'r').read(), old_content)
            self.assertFalse(os.path.exists(bad_target))
            panel.duration_edit.setText('6.0')
            panel.duration_edit.editingFinished.emit()
            process_events()
            self.assertNotIn('*', panel.lab_file_name.text())

            # Frames New/Open never replace the Paths document.
            paths_before = [
                (route.path.name, route.checked,
                 getattr(route.path, 'waypoints', None))
                for route in panel._routes]
            paths_label_before = panel.lab_file_name.text()
            frames_file = self.write_yaml(
                'paths_frames_other.yaml', {
                    'other_frame': make_plain_frame(
                        'other_frame', 'world', (1.0, 0.0, 0.0)),
                })
            with mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    return_value=QtWidgets.QMessageBox.No):
                find_action(gui, 'New').trigger()
            process_events()
            self.assertEqual(gui.editor.frames, {})
            self.assertEqual(
                [(route.path.name, route.checked,
                  getattr(route.path, 'waypoints', None))
                 for route in panel._routes], paths_before)
            self.assertEqual(panel.lab_file_name.text(), paths_label_before)
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(frames_file, '')), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'question',
                    return_value=QtWidgets.QMessageBox.No), \
                 mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    return_value=QtWidgets.QMessageBox.No):
                find_action(gui, 'Open').trigger()
            process_events()
            self.assertIn('other_frame', gui.editor.frames)
            self.assertEqual(
                [(route.path.name, route.checked,
                  getattr(route.path, 'waypoints', None))
                 for route in panel._routes], paths_before)
            self.assertEqual(panel.lab_file_name.text(), paths_label_before)

            # Shutdown deletes all remaining route keys.
            click_table_checkbox(panel.route_list, 1)
            wait_until(
                lambda: panel.route_list.item(1, 0).checkState() ==
                QtCore.Qt.Checked, 2.0, message="cartesian route checked")
            pump(0.4)
            expected_keys = set(panel._rviz._route_keys)
            self.assertIn(
                (panel._routes[1].namespace, 0), expected_keys)
            shutdown_start = routes_sub.start()
            close_gui(gui)
            gui = None
            routes_sub.wait_for(
                lambda message: overlay_delete_keys(message) >=
                expected_keys,
                shutdown_start, 5.0, "route keys deleted on shutdown")
        finally:
            if routes_sub is not None:
                routes_sub.close()
            if preview_sub is not None:
                preview_sub.close()
            if gui is not None:
                close_gui(gui)


    def test_19_path_preview_samples(self):
        def yaw_quat(degrees):
            return tuple(float(value) for value in
                         tf.transformations.quaternion_from_euler(
                             0.0, 0.0, math.radians(degrees)))

        identity = (0.0, 0.0, 0.0, 1.0)
        a = ((0.0, 0.0, 0.0), identity)
        b = ((1.0, 0.0, 0.0), identity)
        c = ((4.0, 0.0, 0.0), identity)
        keys = build_preview(
            FramePath('line', ('a', 'b', 'c'), 8.0),
            {'a': a, 'b': b, 'c': c})
        self.assertEqual([key[0] for key in keys], [0.0, 2.0, 8.0])
        self.assertEqual(
            sample_preview(keys, 2.0)[0], (1.0, 0.0, 0.0))
        self.assertIsNone(sample_preview(keys, 2.0)[2])
        self.assertEqual(
            sample_preview(keys, 8.5)[0], (4.0, 0.0, 0.0))
        self.assertEqual(
            sample_preview(keys, -1.0)[0], (0.0, 0.0, 0.0))

        turn_poses = {
            'a': ((0.0, 0.0, 0.0), yaw_quat(0)),
            'b': ((0.0, 0.0, 0.0), yaw_quat(90)),
            'c': ((2.0, 0.0, 0.0), yaw_quat(90)),
        }
        turn_keys = build_preview(
            FramePath('turn', ('a', 'b', 'c'), 10.0), turn_poses)
        self.assertEqual(
            [key[0] for key in turn_keys], [0.0, 1.0, 10.0])
        position, orientation, velocity = sample_preview(turn_keys, 1.0)
        self.assertTrue(close_enough(position, (0.0, 0.0, 0.0)))
        self.assertTrue(quaternion_close(
            orientation, yaw_quat(90)))
        self.assertIsNone(velocity)
        middle_position = sample_preview(turn_keys, 5.5)[0]
        self.assertTrue(close_enough(middle_position, (1.0, 0.0, 0.0)))

        with self.assertRaises(ValueError) as still:
            build_preview(
                FramePath('still', ('a', 'b'), 4.0),
                {'a': a, 'b': ((0.0, 0.0, 0.0),
                               (0.0, 0.0, 0.0, -1.0))})
        self.assertIn('No movement to preview', str(still.exception))
        with self.assertRaises(ValueError) as unresolved:
            build_preview(
                FramePath('unresolved', ('a', 'missing'), 4.0),
                {'a': a})
        self.assertIn("Waypoint 2 'missing'", str(unresolved.exception))

        samples = (
            CartesianSample(0.0, (0.0, 0.0, 0.0), identity, (2.0, 0.0, 0.0)),
            CartesianSample(
                1.0, (1.0, 0.0, 0.0), yaw_quat(90), (0.0, 2.0, 0.0)),
            CartesianSample(
                3.0, (1.0, 2.0, 0.0), yaw_quat(90), (0.0, 0.0, 0.0)),
        )
        curve = CartesianPath('curve', 'paths_cart_ref', samples)
        reference_pose = ((1.0, 2.0, 0.0), yaw_quat(90))
        curve_keys = build_preview(
            curve, {'paths_cart_ref': reference_pose})
        self.assertEqual(
            [key[0] for key in curve_keys], [0.0, 1.0, 3.0])
        position, orientation, velocity = sample_preview(
            curve_keys, 0.5)
        self.assertTrue(close_enough(position, (1.0, 2.5, 0.0)))
        self.assertTrue(quaternion_close(orientation, yaw_quat(135)))
        self.assertTrue(close_enough(velocity, (-1.0, 1.0, 0.0)))
        arrow_tip = tuple(
            position[index] + velocity[index] * 0.25
            for index in range(3))
        self.assertTrue(close_enough(arrow_tip, (0.75, 2.75, 0.0)))
        self.assertTrue(close_enough(
            sample_preview(curve_keys, 1.0)[0], (1.0, 3.0, 0.0)))
        self.assertTrue(quaternion_close(
            sample_preview(curve_keys, 1.0)[1], yaw_quat(180)))
        self.assertTrue(close_enough(
            sample_preview(curve_keys, 3.0)[0], (-1.0, 3.0, 0.0)))
        self.assertTrue(close_enough(
            sample_preview(curve_keys, 3.0)[2], (0.0, 0.0, 0.0)))

        late_path = CartesianPath(
            'late', 'world', (
                CartesianSample(
                    2.0, (0.0, 0.0, 0.0), identity, (1.0, 0.0, 0.0)),
                CartesianSample(
                    3.0, (1.0, 0.0, 0.0), identity, (0.0, 0.0, 0.0)),
            ))
        late_keys = build_preview(late_path, {})
        self.assertEqual(
            sample_preview(late_keys, 0.0)[0], (0.0, 0.0, 0.0))
        self.assertEqual(
            sample_preview(late_keys, 2.0)[0], (0.0, 0.0, 0.0))
        self.assertEqual(
            sample_preview(late_keys, 3.5)[0], (1.0, 0.0, 0.0))
        with self.assertRaises(ValueError):
            build_preview(
                CartesianPath('one', 'world', (samples[0],)), {})
        with self.assertRaises(ValueError) as missing_ref:
            build_preview(curve, {})
        self.assertIn('paths_cart_ref', str(missing_ref.exception))

        tf_pub = StaticTFPublisher()
        tf_pub.send(
            'world', 'paths_cart_ref', (1.0, 2.0, 0.0), yaw_deg=90.0)
        wait_transform(Frame.tf_buffer, 'world', 'paths_cart_ref')
        curve_data = {
            'version': 1,
            'paths': [{
                'name': 'curve',
                'kind': 'cartesian',
                'reference_frame': 'paths_cart_ref',
                'samples': [{
                    'time_s': float(sample.time_s),
                    'position': [float(v) for v in sample.position],
                    'orientation': [float(v) for v in sample.orientation],
                    'velocity': [float(v) for v in sample.velocity],
                } for sample in samples],
            }],
        }
        curve_file = self.yaml_path('paths_preview_curve.yaml')
        with open(curve_file, 'w') as stream:
            yaml.safe_dump(curve_data, stream)

        gui = None
        routes_sub = None
        preview_sub = None
        try:
            gui = make_gui()
            panel = gui.interface_paths
            routes_sub = MarkerPublisherCollector('/frame_editor_paths')
            preview_sub = MarkerPublisherCollector(
                '/frame_editor_path_preview')
            gui.widget.editor_tabs.setCurrentWidget(
                gui.widget.paths_page)
            process_events()
            routes_sub.wait_connected()
            preview_sub.wait_connected()
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(curve_file, '')):
                click_button(panel.btn_open)
            process_events()
            self.assertEqual(panel.route_list.rowCount(), 1)
            select_route_row(panel, 0)
            route_ns = panel._routes[0].namespace
            routes_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == route_ns and marker.id == 0 and
                    len(marker.points) == 3
                    for marker in message.markers),
                0, 5.0, "cartesian route line")

            # Exact 0.5 s preview marker and feed-forward arrow.
            position, orientation, velocity = sample_preview(
                curve_keys, 0.5)
            marker_start = preview_sub.start()
            panel._rviz.set_preview((position, orientation), velocity)
            _, marker_message = preview_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == 'Path preview' and marker.id == 1 and
                    close_enough(
                        (marker.points[1].x, marker.points[1].y,
                         marker.points[1].z),
                        (0.75, 2.75, 0.0), 4)
                    for marker in message.markers),
                marker_start, 3.0, "arrow tip marker")
            arrow = [
                marker for marker in marker_message.markers
                if marker.action == Marker.ADD and
                marker.ns == 'Path preview' and marker.id == 1][0]
            triad = [
                marker for marker in marker_message.markers
                if marker.action == Marker.ADD and
                marker.ns == 'Path preview' and marker.id == 0][0]
            self.assertTrue(close_enough(
                (triad.pose.position.x, triad.pose.position.y,
                 triad.pose.position.z),
                (1.0, 2.5, 0.0), 4))
            self.assertTrue(quaternion_close(
                (triad.pose.orientation.x, triad.pose.orientation.y,
                 triad.pose.orientation.z, triad.pose.orientation.w),
                yaw_quat(135)))
            self.assertAlmostEqual(arrow.scale.x, 0.02, places=6)
            self.assertAlmostEqual(arrow.scale.y, 0.04, places=6)
            self.assertAlmostEqual(arrow.scale.z, 0.06, places=6)
            self.assertAlmostEqual(arrow.color.r, 1.0, places=6)
            self.assertAlmostEqual(arrow.color.g, 1.0, places=6)

            # Path scale change republishes route and preview markers.
            scale_start = routes_sub.start()
            scale_preview_start = preview_sub.start()
            gui._path_scale_spin.setValue(0.5)
            process_events()
            routes_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == route_ns and marker.id == 0 and
                    abs(marker.scale.x - 0.006) < 1e-6
                    for marker in message.markers),
                scale_start, 3.0, "scaled route line")

            def is_scaled_preview(message):
                triad = arrow = None
                for marker in message.markers:
                    if (marker.action != Marker.ADD
                            or marker.ns != 'Path preview'):
                        continue
                    if marker.id == 0:
                        triad = marker
                    elif marker.id == 1:
                        arrow = marker
                return (
                    triad is not None and arrow is not None
                    and abs(triad.scale.x - 0.006) < 1e-6
                    and abs(arrow.scale.x - 0.01) < 1e-6)

            _, scaled_message = preview_sub.wait_for(
                is_scaled_preview, scale_preview_start, 3.0,
                "scaled preview markers")
            scaled_triad = [
                marker for marker in scaled_message.markers
                if marker.action == Marker.ADD and
                marker.ns == 'Path preview' and marker.id == 0][0]
            self.assertAlmostEqual(scaled_triad.scale.x, 0.006, places=6)
            scaled_arrow = [
                marker for marker in scaled_message.markers
                if marker.action == Marker.ADD and
                marker.ns == 'Path preview' and marker.id == 1][0]
            self.assertAlmostEqual(scaled_arrow.scale.x, 0.01, places=6)
            self.assertAlmostEqual(scaled_arrow.scale.y, 0.02, places=6)
            self.assertAlmostEqual(scaled_arrow.scale.z, 0.03, places=6)

            zero_start = preview_sub.start()
            panel._rviz.set_preview((position, orientation), (0.0, 0.0, 0.0))
            _, zero_message = preview_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.DELETE and
                    marker.ns == 'Path preview' and marker.id == 1
                    for marker in message.markers),
                zero_start, 3.0, "zero velocity arrow delete")
            self.assertTrue(message_has_add(
                zero_message, 'Path preview', 0))
            self.assertFalse(message_has_add(
                zero_message, 'Path preview', 1))
            clear_start = preview_sub.start()
            panel._rviz.set_preview(None)
            preview_sub.wait_for(
                lambda message: ('Path preview', 0) in
                overlay_delete_keys(message),
                clear_start, 3.0, "preview marker clear")

            frames_before = set(FrameEditor.tf_dict().keys())

            # Playback capture stays fixed when the reference frame moves.
            click_button(panel.btn_play)
            wait_until(
                lambda: panel._preview_active, 2.0,
                message="preview capture started")
            captured_keys = panel._preview_keys
            self.assertEqual(len(captured_keys), 3)
            move_start = preview_sub.start()
            tf_pub.send(
                'world', 'paths_cart_ref', (10.0, 0.0, 0.0), yaw_deg=0.0)
            wait_until(
                lambda: abs(
                    Frame.tf_buffer.lookup_transform(
                        'world', 'paths_cart_ref',
                        rospy.Time(0)).transform.translation.x - 10.0)
                < 1e-6,
                5.0, message="reference frame moved")
            pump(0.3)
            self.assertIs(panel._preview_keys, captured_keys)
            move_check_start = preview_sub.start()
            _, moved_message = preview_sub.wait_for(
                lambda message: preview_triad_position(message) is not None
                and preview_triad_position(message)[0] < 2.0,
                move_check_start, 2.0,
                "preview marker after source move")
            moved_position = preview_triad_position(moved_message)
            self.assertLess(moved_position[0], 2.0)
            click_button(panel.btn_stop)
            wait_until(
                lambda: not panel._preview_active, 2.0,
                message="preview stopped")

            # Restore the reference pose for the controls test.
            tf_pub.send(
                'world', 'paths_cart_ref', (1.0, 2.0, 0.0), yaw_deg=90.0)
            wait_until(
                lambda: abs(
                    Frame.tf_buffer.lookup_transform(
                        'world', 'paths_cart_ref',
                        rospy.Time(0)).transform.translation.x - 1.0)
                < 1e-6 and abs(
                    Frame.tf_buffer.lookup_transform(
                        'world', 'paths_cart_ref',
                        rospy.Time(0)).transform.translation.y - 2.0)
                < 1e-6,
                5.0, message="reference frame restored")

            self.assertFalse(panel.btn_loop.isChecked())
            play_start = preview_sub.start()
            click_button(panel.btn_play)
            wait_until(
                lambda: panel._preview_playing, 2.0,
                message="playing")
            preview_sub.wait_for(
                lambda message: preview_triad_position(message) is not None,
                play_start, 2.0, "playing preview triad")
            resume_keys = panel._preview_keys
            pause_start = preview_sub.start()
            click_button(panel.btn_pause)
            wait_until(
                lambda: not panel._preview_playing, 2.0,
                message="paused")
            paused_elapsed = panel._preview_elapsed
            preview_sub.wait_for(
                lambda message: preview_triad_position(message) is not None,
                pause_start, 2.0, "paused preview marker")
            paused_position = None
            for message in reversed(preview_sub.snapshot()):
                paused_position = preview_triad_position(message)
                if paused_position is not None:
                    break
            self.assertIsNotNone(paused_position)
            pump(0.4)
            self.assertEqual(panel._preview_elapsed, paused_elapsed)
            latest_position = None
            for message in reversed(preview_sub.snapshot()):
                latest_position = preview_triad_position(message)
                if latest_position is not None:
                    break
            self.assertEqual(latest_position, paused_position)

            resume_start = preview_sub.start()
            click_button(panel.btn_play)
            wait_until(
                lambda: panel._preview_playing, 2.0,
                message="resumed")
            self.assertIs(panel._preview_keys, resume_keys)
            wait_until(
                lambda: any(
                    preview_triad_position(message) is not None and
                    not close_enough(
                        preview_triad_position(message),
                        paused_position, 4)
                    for message in preview_sub.snapshot()[resume_start:]),
                3.0, message="resumed motion")

            click_button(panel.btn_loop)
            self.assertTrue(panel.btn_loop.isChecked())
            loop_start = preview_sub.start()
            loop_state = {'far': False}

            def wrapped():
                for message in preview_sub.snapshot()[loop_start:]:
                    position_now = preview_triad_position(message)
                    if position_now is None:
                        continue
                    if loop_state['far'] and position_now[0] > 0.9:
                        return True
                    if position_now[0] < -0.5:
                        loop_state['far'] = True
                return False

            wait_until(wrapped, 8.0, message="loop wrapped to start")

            stop_start = preview_sub.start()
            route_start = routes_sub.start()
            click_button(panel.btn_stop)
            wait_until(
                lambda: not panel._preview_active, 2.0,
                message="stopped")
            preview_sub.wait_for(
                lambda message: ('Path preview', 0) in
                overlay_delete_keys(message),
                stop_start, 3.0, "preview deleted on stop")
            self.assertEqual(
                panel.lab_preview_time.text(), "0.00 / 0.00 s")
            pump(0.3)
            self.assertFalse(any(
                overlay_delete_keys(message) & {
                    (route_ns, 0), (route_ns, 1)}
                for message in routes_sub.snapshot()[route_start:]))
            self.assertEqual(
                set(FrameEditor.tf_dict().keys()), frames_before)
        finally:
            if routes_sub is not None:
                routes_sub.close()
            if preview_sub is not None:
                preview_sub.close()
            if gui is not None:
                close_gui(gui)


    def test_20_ros_import_and_sample_editing(self):
        identity = (0.0, 0.0, 0.0, 1.0)
        yaw45 = tuple(float(value) for value in
                      tf.transformations.quaternion_from_euler(
                          0.0, 0.0, math.radians(45.0)))
        gui = None
        publisher = None
        other_publishers = []
        try:
            gui = make_gui()
            panel = gui.interface_paths
            gui.widget.editor_tabs.setCurrentWidget(
                gui.widget.paths_page)
            process_events()
            topic = '/frame_editor_paths_import_test'
            click_button_with_dialog(
                panel.btn_import, answer_input_dialog(topic))
            self.assertTrue(panel._import_pending)
            self.assertIn(
                rospy.resolve_name(topic), panel.lab_import_status.text())
            self.assertTrue(panel.btn_cancel_import.isEnabled())
            self.assertFalse(panel.btn_cancel_import.isHidden())
            self.assertFalse(panel.btn_import.isEnabled())

            publisher = rospy.Publisher(
                topic, MultiDOFJointTrajectory, queue_size=1, latch=False)
            wait_until(
                lambda: panel._import_subscriber is not None and
                panel._import_subscriber.get_num_connections() > 0,
                5.0, message="import subscriber connected")

            good_message = make_trajectory_message(
                ['import_joint'],
                [(0.0, (0.0, 0.0, 0.0), identity, (0.2, 0.0, 0.0)),
                 (1.5, (1.0, 2.0, 0.0), yaw45, (0.0, 0.5, 0.1))])
            self.assertTrue(publish_until(
                publisher, good_message,
                lambda: not panel._import_pending))
            wait_until(
                lambda: panel.route_list.rowCount() == 1, 2.0,
                message="imported route created")
            route = panel._routes[0]
            self.assertEqual(route.path.name, 'import_joint')
            self.assertTrue(route.checked)
            self.assertIsInstance(route.path, CartesianPath)
            self.assertEqual(route.path.reference_frame, 'world')
            imported = route.path.samples
            self.assertEqual([sample.time_s for sample in imported],
                             [0.0, 1.5])
            self.assertTrue(close_enough(
                imported[1].position, (1.0, 2.0, 0.0)))
            self.assertTrue(quaternion_close(
                imported[1].orientation, yaw45))
            self.assertTrue(close_enough(
                imported[0].velocity, (0.2, 0.0, 0.0)))
            self.assertTrue(close_enough(
                imported[1].velocity, (0.0, 0.5, 0.1)))
            self.assertFalse(publish_until(
                publisher, good_message,
                lambda: panel._import_pending, timeout=0.15))
            self.assertNotIn(
                'Import failed', panel.lab_import_status.text())
            self.assertIn(
                "Imported 'import_joint'", panel.lab_import_status.text())

            saved_file = self.yaml_path('paths_import_edit.yaml')
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getSaveFileName',
                    return_value=(saved_file, '')):
                click_button(panel.btn_save_as)
            data = yaml.safe_load(open(saved_file))
            saved_path = data['paths'][0]
            self.assertEqual(saved_path['reference_frame'], 'world')
            self.assertEqual(
                [sample['time_s'] for sample in saved_path['samples']],
                [0.0, 1.5])
            self.assertEqual(
                [sample['velocity'] for sample in saved_path['samples']],
                [[0.2, 0.0, 0.0], [0.0, 0.5, 0.1]])

            click_button(panel.btn_new)
            process_events()
            self.assertEqual(panel.route_list.rowCount(), 0)
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(saved_file, '')):
                click_button(panel.btn_open)
            process_events()
            self.assertEqual(panel.route_list.rowCount(), 1)
            select_route_row(panel, 0)
            reopened = panel._routes[0].path
            self.assertEqual(reopened.name, 'import_joint')
            self.assertEqual(
                [sample.time_s for sample in reopened.samples], [0.0, 1.5])
            self.assertTrue(close_enough(
                reopened.samples[1].velocity, (0.0, 0.5, 0.1)))

            # Add sample via dialog.
            add_sample_via_ui(
                panel, time_s='2.0', position=(2.0, 0.0, 0.0),
                orientation=identity, velocity=(0.1, 0.2, 0.3))
            samples = panel._routes[0].path.samples
            self.assertEqual(len(samples), 3)
            self.assertEqual([sample.time_s for sample in samples],
                             [0.0, 1.5, 2.0])
            self.assertTrue(close_enough(
                samples[2].position, (2.0, 0.0, 0.0)))
            self.assertTrue(close_enough(
                samples[2].velocity, (0.1, 0.2, 0.3)))
            self.assertTrue(close_enough(
                samples[0].velocity, (0.2, 0.0, 0.0)))
            self.assertTrue(close_enough(
                samples[1].velocity, (0.0, 0.5, 0.1)))

            # Edit sample: rejected duplicate time keeps dialog open, then
            # valid correction updates only the selected row.
            click_table_cell(panel.sample_table, 1, 0)
            state = {}

            def edit_handler(dialog):
                fill_sample_dialog(dialog, time_s='0.0')
                click_dialog_ok(dialog)
                state['visible_after_error'] = dialog.isVisible()
                state['error_text'] = dialog.error_label.text()
                state['retained_time'] = dialog.edit_time.text()
                fill_sample_dialog(
                    dialog, time_s='1.5', velocity=(0.9, 0.5, 0.1))
                click_dialog_ok(dialog)

            click_button_with_dialog(panel.btn_edit_sample, edit_handler)
            self.assertTrue(state.get('visible_after_error'))
            self.assertIn('previous', state.get('error_text', ''))
            self.assertEqual(state.get('retained_time'), '0.0')
            samples = panel._routes[0].path.samples
            self.assertEqual(len(samples), 3)
            self.assertEqual([sample.time_s for sample in samples],
                             [0.0, 1.5, 2.0])
            self.assertTrue(close_enough(
                samples[1].velocity, (0.9, 0.5, 0.1)))
            self.assertTrue(close_enough(
                samples[0].velocity, (0.2, 0.0, 0.0)))
            self.assertTrue(close_enough(
                samples[2].velocity, (0.1, 0.2, 0.3)))
            self.assertTrue(close_enough(
                samples[2].position, (2.0, 0.0, 0.0)))

            # Remove sample keeps both neighbors.
            click_table_cell(panel.sample_table, 2, 0)
            click_button(panel.btn_remove_sample)
            process_events()
            samples = panel._routes[0].path.samples
            self.assertEqual(len(samples), 2)
            self.assertEqual([sample.time_s for sample in samples],
                             [0.0, 1.5])
            self.assertTrue(close_enough(
                samples[0].velocity, (0.2, 0.0, 0.0)))
            self.assertTrue(close_enough(
                samples[1].velocity, (0.9, 0.5, 0.1)))

            def import_snapshot():
                return [(
                    route.path.name, route.checked,
                    route.path.reference_frame,
                    [(sample.time_s, tuple(sample.position),
                      tuple(sample.orientation), tuple(sample.velocity))
                     for sample in route.path.samples])
                    for route in panel._routes]

            before = import_snapshot()
            bad_duplicate = make_trajectory_message(
                ['baddup'],
                [(0.0, (0.0, 0.0, 0.0), identity, (0.0, 0.0, 0.0)),
                 (0.0, (1.0, 0.0, 0.0), identity, (0.0, 0.0, 0.0))])
            bad_missing_velocity = make_trajectory_message(
                ['badvel'],
                [(0.0, (0.0, 0.0, 0.0), identity, (0.0, 0.0, 0.0)),
                 (1.0, (1.0, 0.0, 0.0), identity, (0.0, 0.0, 0.0))])
            bad_missing_velocity.points[1].velocities = []
            bad_multiple_joints = make_trajectory_message(
                ['j1', 'j2'],
                [(0.0, (0.0, 0.0, 0.0), identity, (0.0, 0.0, 0.0)),
                 (1.0, (1.0, 0.0, 0.0), identity, (0.0, 0.0, 0.0))])
            cases = (
                (bad_duplicate, 'strictly increasing', 'sample 2'),
                (bad_missing_velocity, 'velocity', 'point 2'),
                (bad_multiple_joints, 'joint', ''),
            )
            for bad_message, expected_error, expected_field in cases:
                click_button_with_dialog(
                    panel.btn_import, answer_input_dialog(topic))
                self.assertTrue(panel._import_pending)
                wait_until(
                    lambda: panel._import_subscriber is not None and
                    panel._import_subscriber.get_num_connections() > 0,
                    5.0, message="reimport subscriber connected")
                self.assertTrue(publish_until(
                    publisher, bad_message,
                    lambda: not panel._import_pending))
                wait_until(
                    lambda: panel.lab_import_status.text().startswith(
                        'Import failed:'), 2.0,
                    message="import failure status")
                status = panel.lab_import_status.text()
                self.assertIn(expected_error, status)
                if expected_field:
                    self.assertIn(expected_field, status)
                self.assertFalse(panel._import_pending)
                self.assertIsNone(panel._import_subscriber)
                self.assertFalse(panel.btn_cancel_import.isEnabled())
                self.assertEqual(import_snapshot(), before)

            # Timeout without any message.
            quiet_topic = '/frame_editor_paths_import_quiet_test'
            click_button_with_dialog(
                panel.btn_import, answer_input_dialog(quiet_topic))
            self.assertTrue(panel._import_pending)
            self.assertEqual(
                panel.lab_import_status.text(),
                "Waiting for MultiDOFJointTrajectory on {}...".format(
                    rospy.resolve_name(quiet_topic)))
            wait_until(
                lambda: not panel._import_pending and
                panel.lab_import_status.text() ==
                "No MultiDOFJointTrajectory received on {}".format(
                    rospy.resolve_name(quiet_topic)),
                7.0, message="import timeout status")
            self.assertIsNone(panel._import_subscriber)
            self.assertFalse(panel.btn_cancel_import.isEnabled())
            self.assertEqual(import_snapshot(), before)

            # Cancel ignores a late valid message and removes subscriber.
            cancel_topic = '/frame_editor_paths_import_cancel_test'
            click_button_with_dialog(
                panel.btn_import, answer_input_dialog(cancel_topic))
            self.assertTrue(panel._import_pending)
            click_button(panel.btn_cancel_import)
            process_events()
            self.assertFalse(panel._import_pending)
            self.assertIsNone(panel._import_subscriber)
            self.assertEqual(
                panel.lab_import_status.text(), "Import canceled.")
            late_publisher = rospy.Publisher(
                cancel_topic, MultiDOFJointTrajectory,
                queue_size=1, latch=False)
            other_publishers.append(late_publisher)
            pump(0.3)
            late_publisher.publish(good_message)
            pump(0.4)
            self.assertEqual(import_snapshot(), before)
            self.assertFalse(panel._import_pending)
            self.assertEqual(
                panel.lab_import_status.text(), "Import canceled.")

            # Pose-only Path message on the same topic is ignored.
            pose_topic = '/frame_editor_paths_import_pose_test'
            click_button_with_dialog(
                panel.btn_import, answer_input_dialog(pose_topic))
            self.assertTrue(panel._import_pending)
            waiting_text = panel.lab_import_status.text()
            pose_publisher = rospy.Publisher(
                pose_topic, NavPath, queue_size=1, latch=False)
            other_publishers.append(pose_publisher)
            nav_path = NavPath()
            nav_path.header.frame_id = 'world'
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = 'world'
            pose_stamped.pose = make_pose((0.0, 0.0, 0.0))
            second_pose = PoseStamped()
            second_pose.header.frame_id = 'world'
            second_pose.pose = make_pose((1.0, 0.0, 0.0))
            nav_path.poses = [pose_stamped, second_pose]
            deadline = time.monotonic() + 0.4
            while time.monotonic() < deadline:
                pose_publisher.publish(nav_path)
                process_events()
                time.sleep(0.03)
            process_events()
            self.assertTrue(panel._import_pending)
            self.assertEqual(panel.lab_import_status.text(), waiting_text)
            self.assertEqual(import_snapshot(), before)
            click_button(panel.btn_cancel_import)
            process_events()
            self.assertFalse(panel._import_pending)

            # Closing during a pending import removes the subscriber/timer.
            close_topic = '/frame_editor_paths_import_close_test'
            click_button_with_dialog(
                panel.btn_import, answer_input_dialog(close_topic))
            self.assertTrue(panel._import_pending)
            close_gui(gui)
            self.assertFalse(panel._import_pending)
            self.assertIsNone(panel._import_subscriber)
            self.assertIsNone(panel._import_token)
            self.assertFalse(panel._import_timeout_timer.isActive())
            gui = None

            gui = make_gui()
            panel = gui.interface_paths
            self.assertIsNone(panel._import_subscriber)
            self.assertFalse(panel._import_pending)
            self.assertFalse(panel.btn_cancel_import.isEnabled())
            gui.widget.editor_tabs.setCurrentWidget(
                gui.widget.paths_page)
            process_events()
        finally:
            if publisher is not None:
                try:
                    publisher.unregister()
                except Exception:
                    pass
            for other in other_publishers:
                try:
                    other.unregister()
                except Exception:
                    pass
            if gui is not None:
                close_gui(gui)


    def test_21_paths_dense_playback_and_performance(self):
        identity = (0.0, 0.0, 0.0, 1.0)

        def dense_samples(count):
            step = 0.01 if count <= 100 else 0.001
            return tuple(
                CartesianSample(
                    index * step,
                    (0.01 * index, 0.0, 0.0),
                    identity,
                    (1.0, 0.0, 0.0))
                for index in range(count))

        perf_results = {}
        for count in (100, 1000):
            cartesian = CartesianPath(
                'dense{}'.format(count), 'world', dense_samples(count))
            perf_file = self.yaml_path(
                'paths_perf_{}.yaml'.format(count))
            started = time.perf_counter()
            write_paths(perf_file, (cartesian,))
            save_time = time.perf_counter() - started
            started = time.perf_counter()
            loaded = read_paths(perf_file)
            load_time = time.perf_counter() - started
            self.assertEqual(len(loaded), 1)
            loaded_path = loaded[0]
            self.assertEqual(loaded_path.name, cartesian.name)
            self.assertEqual(len(loaded_path.samples), count)
            self.assertEqual(loaded_path.samples[0].time_s, 0.0)
            self.assertAlmostEqual(
                loaded_path.samples[-1].time_s,
                cartesian.samples[-1].time_s, places=9)
            self.assertTrue(close_enough(
                loaded_path.samples[-1].position,
                cartesian.samples[-1].position))
            self.assertTrue(close_enough(
                loaded_path.samples[-1].velocity,
                cartesian.samples[-1].velocity))
            started = time.perf_counter()
            keys = build_preview(loaded_path, {})
            capture_time = time.perf_counter() - started
            self.assertEqual(len(keys), count)
            self.assertEqual(
                [key[0] for key in keys],
                [sample.time_s for sample in loaded_path.samples])
            self.assertEqual(
                sample_preview(keys, 0.0)[0],
                loaded_path.samples[0].position)
            self.assertTrue(close_enough(
                sample_preview(keys, keys[-1][0])[0],
                loaded_path.samples[-1].position))
            sample_calls = 500
            interval = loaded_path.samples[-1].time_s / sample_calls
            started = time.perf_counter()
            for index in range(sample_calls):
                sample_preview(keys, index * interval)
            per_sample_time = (
                time.perf_counter() - started) / sample_calls
            perf_results[count] = (
                load_time, save_time, capture_time, per_sample_time)
            message = (
                "paths perf n={} load={:.6f}s save={:.6f}s "
                "capture={:.6f}s sample_avg={:.9f}s").format(
                    count, load_time, save_time, capture_time,
                    per_sample_time)
            rospy.loginfo(message)
            print(message)

        dense100 = CartesianPath(
            'dense100', 'world', dense_samples(100))
        dense1000 = CartesianPath(
            'dense1000', 'world', dense_samples(1000))
        dense_file = self.yaml_path('paths_dense_routes.yaml')
        write_paths(dense_file, (dense100, dense1000))

        gui = None
        routes_sub = None
        preview_sub = None
        try:
            gui = make_gui()
            panel = gui.interface_paths
            routes_sub = MarkerPublisherCollector('/frame_editor_paths')
            preview_sub = MarkerPublisherCollector(
                '/frame_editor_path_preview')
            gui.widget.editor_tabs.setCurrentWidget(
                gui.widget.paths_page)
            process_events()
            routes_sub.wait_connected()
            preview_sub.wait_connected()
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(dense_file, '')):
                click_button(panel.btn_open)
            process_events()
            self.assertEqual(panel.route_list.rowCount(), 2)
            self.assertEqual(
                [route.path.name for route in panel._routes],
                ['dense100', 'dense1000'])
            self.assertTrue(
                panel.route_list.item(0, 0).checkState() ==
                QtCore.Qt.Checked)
            self.assertFalse(
                panel.route_list.item(1, 0).checkState() ==
                QtCore.Qt.Checked)
            click_table_checkbox(panel.route_list, 1)
            self.assertTrue(
                panel.route_list.item(1, 0).checkState() ==
                QtCore.Qt.Checked)
            self.assertEqual(panel.route_list.currentRow(), 0)
            select_route_row(panel, 1)
            self.assertEqual(panel.route_list.currentRow(), 1)
            route0_ns = panel._routes[0].namespace
            route1_ns = panel._routes[1].namespace
            routes_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == route1_ns and marker.id == 0 and
                    len(marker.points) == 1000
                    for marker in message.markers),
                0, 5.0, "dense route line markers")

            # Scroll to sample 950, then edit one dense sample.
            self.assertEqual(panel.sample_model.rowCount(), 1000)
            panel.sample_table.scrollTo(
                panel.sample_model.index(950, 0))
            process_events()
            self.assertGreater(
                panel.sample_table.verticalScrollBar().value(), 0)
            click_table_cell(panel.sample_table, 950, 0)
            original_samples = panel._routes[1].path.samples
            original_950 = original_samples[950]
            neighbors = (
                original_samples[949], original_samples[951],
                original_samples[0], original_samples[-1])
            changed_rows = []

            def on_data_changed(first, last):
                changed_rows.append((first.row(), last.row()))

            panel.sample_model.dataChanged.connect(on_data_changed)
            edit_marker_start = routes_sub.start()
            try:
                edit_sample_via_ui(
                    panel, position=(1.234, 0.0, 0.0),
                    velocity=(9.5, 0.0, 0.0))
            finally:
                panel.sample_model.dataChanged.disconnect(
                    on_data_changed)
            self.assertEqual(changed_rows, [(950, 950)])
            samples = panel._routes[1].path.samples
            self.assertEqual(len(samples), 1000)
            self.assertEqual(panel.sample_model.rowCount(), 1000)
            self.assertEqual(
                panel.sample_model.samples[950].velocity[0], 9.5)
            self.assertAlmostEqual(
                samples[950].time_s, original_950.time_s, places=9)
            self.assertTrue(close_enough(
                samples[950].position, (1.234, 0.0, 0.0)))
            self.assertTrue(close_enough(
                samples[950].velocity, (9.5, 0.0, 0.0)))
            self.assertEqual(samples[949], neighbors[0])
            self.assertEqual(samples[951], neighbors[1])
            self.assertEqual(samples[0], neighbors[2])
            self.assertEqual(samples[-1], neighbors[3])
            self.assertIn('*', panel.lab_file_name.text())

            _, edited_marker_message = routes_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == route1_ns and marker.id == 0 and
                    len(marker.points) == 1000 and
                    abs(marker.points[950].x - 1.234) < 1e-4
                    for marker in message.markers),
                edit_marker_start, 3.0,
                "edited dense route markers")
            self.assertFalse(any(
                marker.action == Marker.ADD and
                marker.ns == route0_ns
                for marker in edited_marker_message.markers))
            self.assertEqual(
                overlay_delete_keys(edited_marker_message), set())

            edited_keys = build_preview(panel._routes[1].path, {})
            self.assertEqual(len(edited_keys), 1000)
            self.assertTrue(close_enough(
                sample_preview(
                    edited_keys, samples[950].time_s)[0],
                (1.234, 0.0, 0.0)))

            # Playback reaches the last dense sample in order.
            tree_before = frame_row_names(gui.widget.list_frames)
            click_button(panel.btn_play)
            wait_until(
                lambda: panel._preview_active and
                panel._preview_playing, 2.0,
                message="dense playback started")
            keys = panel._preview_keys
            self.assertEqual(len(keys), 1000)
            self.assertEqual(
                [key[0] for key in keys],
                [sample.time_s for sample in samples])
            self.assertTrue(close_enough(
                keys[-1][1], samples[-1].position))
            play_start = preview_sub.start()
            wait_until(
                lambda: panel._preview_active and
                not panel._preview_playing, 4.0,
                message="dense playback completed")
            preview_sub.wait_for(
                lambda message: preview_triad_position(message) is not None
                and close_enough(
                    preview_triad_position(message),
                    samples[-1].position, 4),
                play_start, 2.0, "final dense preview pose")
            self.assertEqual(len(panel._routes[1].path.samples), 1000)
            self.assertEqual(
                frame_row_names(gui.widget.list_frames), tree_before)
            click_button(panel.btn_stop)
            wait_until(
                lambda: not panel._preview_active, 2.0,
                message="dense preview stopped")

            # Add a frame route, then move a waypoint during playback.
            add_frame_gui(gui, 'dense_a', 'world')
            add_frame_gui(gui, 'dense_b', 'world')
            call_gui('set_frame', SetFrame, SetFrameRequest(
                name='dense_a', parent='world',
                pose=make_pose((1.0, 0.0, 0.0))))
            call_gui('set_frame', SetFrame, SetFrameRequest(
                name='dense_b', parent='world',
                pose=make_pose((2.0, 0.0, 0.0))))
            wait_transform(Frame.tf_buffer, 'world', 'dense_a')
            wait_transform(Frame.tf_buffer, 'world', 'dense_b')
            click_button(panel.btn_new_frame_path)
            self.assertEqual(panel.route_list.rowCount(), 3)
            add_frame_waypoint_via_ui(panel, 'dense_a')
            add_frame_waypoint_via_ui(panel, 'dense_b')
            frame_ns = panel._routes[2].namespace
            routes_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == frame_ns and marker.id == 0 and
                    len(marker.points) == 2
                    for marker in message.markers),
                0, 5.0, "frame route line markers")

            def all_routes_snapshot(message):
                names = set()
                for marker in message.markers:
                    if marker.action == Marker.ADD and \
                            marker.id == 0 and \
                            marker.ns in (route1_ns, frame_ns):
                        names.add(marker.ns)
                return names == {route1_ns, frame_ns}

            routes_sub.wait_for(
                all_routes_snapshot, routes_sub.start(), 2.5,
                "full route snapshot")
            select_route_row(panel, 1)
            tree_before = frame_row_names(gui.widget.list_frames)
            click_button(panel.btn_play)
            wait_until(
                lambda: panel._preview_active and
                panel._preview_playing, 2.0,
                message="playback before frame move")
            moving_keys = panel._preview_keys
            delta_start = routes_sub.start()
            call_gui('set_frame', SetFrame, SetFrameRequest(
                name='dense_a', parent='world',
                pose=make_pose((4.0, 2.0, 0.0))))
            wait_until(
                lambda: abs(
                    Frame.tf_buffer.lookup_transform(
                        'world', 'dense_a',
                        rospy.Time(0)).transform.translation.x - 4.0)
                < 1e-6,
                3.0, message="dense_a moved")
            _, delta_message = routes_sub.wait_for(
                lambda message: any(
                    marker.action == Marker.ADD and
                    marker.ns == frame_ns and marker.id == 0 and
                    len(marker.points) == 2 and
                    close_enough(
                        (marker.points[0].x, marker.points[0].y,
                         marker.points[0].z),
                        (4.0, 2.0, 0.0), 4)
                    for marker in message.markers),
                delta_start, 1.2, "frame route delta")
            self.assertFalse(any(
                marker.action == Marker.ADD and
                marker.ns in (route0_ns, route1_ns)
                for marker in delta_message.markers))
            self.assertFalse(any(
                marker.action == Marker.DELETE and
                marker.ns in (route0_ns, route1_ns)
                for marker in delta_message.markers))
            self.assertIs(panel._preview_keys, moving_keys)
            self.assertEqual(len(panel._preview_keys), 1000)
            move_play_start = preview_sub.start()
            wait_until(
                lambda: panel._preview_active and
                not panel._preview_playing, 4.0,
                message="playback after frame move")
            preview_sub.wait_for(
                lambda message: preview_triad_position(message) is not None
                and close_enough(
                    preview_triad_position(message),
                    samples[-1].position, 4),
                move_play_start, 2.0, "final preview pose after frame move")
            self.assertEqual(
                frame_row_names(gui.widget.list_frames), tree_before)

            # Loop on the dense route wraps and never loses samples.
            click_button(panel.btn_stop)
            wait_until(
                lambda: not panel._preview_active, 2.0,
                message="stopped before loop")
            click_button(panel.btn_loop)
            self.assertTrue(panel.btn_loop.isChecked())
            loop_start = preview_sub.start()
            click_button(panel.btn_play)
            wait_until(
                lambda: panel._preview_playing, 2.0,
                message="loop playback started")
            loop_samples_before = len(panel._routes[1].path.samples)
            loop_state = {'far': False}

            def looped():
                for message in preview_sub.snapshot()[loop_start:]:
                    position_now = preview_triad_position(message)
                    if position_now is None:
                        continue
                    if loop_state['far'] and position_now[0] < 1.0:
                        return True
                    if position_now[0] > 7.0:
                        loop_state['far'] = True
                return False

            wait_until(looped, 4.0, message="dense loop wrapped")
            self.assertEqual(len(panel._preview_keys), 1000)
            self.assertEqual(
                len(panel._routes[1].path.samples), loop_samples_before)
            click_button(panel.btn_stop)
            wait_until(
                lambda: not panel._preview_active, 2.0,
                message="loop stopped")
            self.assertEqual(
                panel.lab_preview_time.text(), "0.00 / 0.00 s")
            for count in (100, 1000):
                self.assertEqual(len(perf_results[count]), 4)
        finally:
            if routes_sub is not None:
                routes_sub.close()
            if preview_sub is not None:
                preview_sub.close()
            if gui is not None:
                close_gui(gui)


    def test_22_send_path_service_and_publish_button(self):
        demo_file = os.path.join(
            os.path.dirname(os.path.dirname(
                os.path.abspath(__file__))),
            'etc', 'paths_demo.yaml')
        demo_paths = read_paths(demo_file)
        self.assertEqual(
            [path.name for path in demo_paths],
            ['demo_loop', 'demo_figure_eight', 'demo_spiral',
             'demo_serpentine', 'demo_frame_triangle',
             'demo_frame_circuit'])
        for path in demo_paths:
            if isinstance(path, FramePath):
                self.assertGreaterEqual(len(path.waypoints), 2)
                continue
            self.assertGreater(len(path.samples), 50)
            for sample in path.samples:
                self.assertLessEqual(
                    math.sqrt(sum(value * value
                                  for value in sample.position)),
                    0.85, 'demo path sample outside UR5 reach')

        gui = None
        subscriber = None
        published = []
        lock = threading.Lock()

        def callback(message):
            with lock:
                published.append(message)

        try:
            rospy.set_param('~paths_file', demo_file)
            gui = make_gui()
            panel = gui.interface_paths
            gui.widget.editor_tabs.setCurrentWidget(
                gui.widget.paths_page)
            process_events()
            self.assertEqual(panel.route_list.rowCount(), 6)
            self.assertEqual(
                [route.path.name for route in panel._routes],
                ['demo_loop', 'demo_figure_eight', 'demo_spiral',
                 'demo_serpentine', 'demo_frame_triangle',
                 'demo_frame_circuit'])
            self.assertTrue(
                panel.route_list.item(0, 0).checkState() ==
                QtCore.Qt.Checked)
            self.assertFalse(
                panel.route_list.item(1, 0).checkState() ==
                QtCore.Qt.Checked)
            self.assertIn('paths_demo.yaml', panel.lab_file_name.text())
            self.assertFalse(panel.is_dirty())
            self.assertTrue(panel.btn_publish.isEnabled())

            subscriber = rospy.Subscriber(
                '/frame_editor/send_path',
                MultiDOFJointTrajectory, callback, queue_size=10)
            wait_until(
                lambda: subscriber.get_num_connections() > 0, 5.0,
                message="send path topic subscriber")

            response = call_gui(
                'send_path', SendPath,
                SendPathRequest(name='missing path'))
            self.assertFalse(response.success)
            self.assertIn('Path not found', response.message)
            response = call_gui(
                'send_path', SendPath, SendPathRequest(name='  '))
            self.assertFalse(response.success)
            self.assertIn('must not be empty', response.message)
            pump(0.2)
            self.assertEqual(published, [])

            response = call_gui(
                'send_path', SendPath,
                SendPathRequest(name='demo_spiral'))
            self.assertTrue(response.success, response.message)
            self.assertEqual(response.name, 'demo_spiral')
            self.assertEqual(response.kind, 'cartesian')
            self.assertEqual(response.topic, '/frame_editor/send_path')
            wait_until(
                lambda: len(published) == 1, 3.0,
                message="spiral path published")
            message = published[-1]
            self.assertEqual(message.header.frame_id, 'world')
            self.assertEqual(message.joint_names, ['demo_spiral'])

            late_published = []
            late_lock = threading.Lock()

            def late_callback(late_message):
                with late_lock:
                    late_published.append(late_message)

            late_subscriber = rospy.Subscriber(
                '/frame_editor/send_path', MultiDOFJointTrajectory,
                late_callback, queue_size=1)
            try:
                wait_until(
                    lambda: len(late_published) >= 1, 3.0,
                    message="latched send path message")
                with late_lock:
                    late_message = late_published[-1]
                self.assertEqual(
                    late_message.joint_names, ['demo_spiral'])
            finally:
                try:
                    late_subscriber.unregister()
                except Exception:
                    pass

            spiral = demo_paths[2]
            self.assertEqual(len(message.points), len(spiral.samples))
            for index in (0, 36, 72):
                point = message.points[index]
                sample = spiral.samples[index]
                self.assertAlmostEqual(
                    point.time_from_start.to_sec(), sample.time_s,
                    places=5)
                transform = point.transforms[0]
                self.assertTrue(close_enough(
                    (transform.translation.x,
                     transform.translation.y,
                     transform.translation.z),
                    sample.position, 4))
                self.assertTrue(quaternion_close(
                    (transform.rotation.x, transform.rotation.y,
                     transform.rotation.z, transform.rotation.w),
                    sample.orientation))
                twist = point.velocities[0]
                self.assertTrue(close_enough(
                    (twist.linear.x, twist.linear.y, twist.linear.z),
                    sample.velocity, 4))
            self.assertEqual(len(message.points[0].accelerations), 0)

            select_route_row(panel, 2)
            self.assertEqual(panel.route_list.currentRow(), 2)
            self.assertTrue(panel.btn_publish.isEnabled())
            count_before = len(published)
            click_button(panel.btn_publish)
            wait_until(
                lambda: len(published) == count_before + 1, 3.0,
                message="publish button message")
            self.assertEqual(
                published[-1].joint_names, ['demo_spiral'])
            self.assertIn(
                "Sent 'demo_spiral'",
                panel.lab_preview_message.text())

            add_frame_gui(gui, 'send_origin', 'world')
            add_frame_gui(gui, 'send_target', 'world')
            call_gui('set_frame', SetFrame, SetFrameRequest(
                name='send_origin', parent='world',
                pose=make_pose((0.0, 0.0, 0.0))))
            call_gui('set_frame', SetFrame, SetFrameRequest(
                name='send_target', parent='world',
                pose=make_pose((1.0, 2.0, 0.0))))
            wait_transform(Frame.tf_buffer, 'world', 'send_origin')
            wait_transform(Frame.tf_buffer, 'world', 'send_target')
            frame_path = FramePath(
                'Simple frame path', ('send_origin', 'send_target'), 4.0)
            missing_path = CartesianPath(
                'Missing ref curve', 'missing_ref', (
                    CartesianSample(
                        0.0, (0.0, 0.0, 0.0),
                        (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),
                    CartesianSample(
                        1.0, (1.0, 0.0, 0.0),
                        (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),
                ))
            send_file = self.yaml_path('send_paths.yaml')
            write_paths(send_file, (frame_path, missing_path))
            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(send_file, '')):
                click_button(panel.btn_open)
            process_events()
            self.assertEqual(panel.route_list.rowCount(), 2)
            select_route_row(panel, 0)
            self.assertFalse(panel.is_dirty())
            count_before = len(published)
            click_button(panel.btn_publish)
            wait_until(
                lambda: len(published) == count_before + 1, 3.0,
                message="frame path published")
            message = published[-1]
            self.assertEqual(
                message.joint_names, ['Simple frame path'])
            self.assertEqual(len(message.points), 2)
            self.assertAlmostEqual(
                message.points[0].time_from_start.to_sec(), 0.0,
                places=6)
            self.assertAlmostEqual(
                message.points[1].time_from_start.to_sec(), 4.0,
                places=6)
            first = message.points[0].transforms[0].translation
            last = message.points[1].transforms[0].translation
            self.assertTrue(close_enough(
                (first.x, first.y, first.z), (0.0, 0.0, 0.0), 4))
            self.assertTrue(close_enough(
                (last.x, last.y, last.z), (1.0, 2.0, 0.0), 4))
            for point in message.points:
                twist = point.velocities[0]
                self.assertTrue(close_enough(
                    (twist.linear.x, twist.linear.y, twist.linear.z),
                    (0.0, 0.0, 0.0), 6))

            count_before = len(published)
            response = call_gui(
                'send_path', SendPath,
                SendPathRequest(name='Missing ref curve'))
            self.assertFalse(response.success)
            self.assertIn('missing_ref', response.message)
            pump(0.2)
            self.assertEqual(len(published), count_before)
            self.assertFalse(panel.is_dirty())
        finally:
            rospy.delete_param('~paths_file')
            if subscriber is not None:
                try:
                    subscriber.unregister()
                except Exception:
                    pass
            if gui is not None:
                close_gui(gui)


    def test_23_change_reference_relative_and_absolute(self):
        tf_pub = StaticTFPublisher()
        tf_pub.send('world', 'old_ref', (1.0, 0.0, 0.0), yaw_deg=0.0)
        tf_pub.send('world', 'new_ref', (0.5, 0.0, 0.0), yaw_deg=90.0)
        wait_transform(Frame.tf_buffer, 'world', 'old_ref')
        wait_transform(Frame.tf_buffer, 'world', 'new_ref')

        gui = None
        rebase_file = self.yaml_path('rebase_paths.yaml')

        def yaw_quaternion(deg):
            return tf.transformations.quaternion_from_euler(
                0.0, 0.0, math.radians(deg))

        def button_texts(dialog):
            return [
                button.text().replace('&', '')
                for button in dialog.findChildren(QtWidgets.QPushButton)]

        def make_click_handler(text, state):
            def handler(dialog):
                state['texts'] = button_texts(dialog)
                target = text.replace('&', '')
                button = None
                for candidate in dialog.findChildren(
                        QtWidgets.QPushButton):
                    if candidate.text().replace('&', '') == target:
                        button = candidate
                        break
                state['found'] = button is not None
                if button is not None:
                    click_button(button)
                else:
                    dialog.reject()
            return handler

        def assert_answered(state, expected_buttons):
            self.assertTrue(
                state.get('found'),
                "Expected dialog button not shown; saw {}".format(
                    state.get('texts')))
            for expected in expected_buttons:
                self.assertIn(expected, state.get('texts', []))

        def snapshot(samples):
            return [
                (sample.time_s, sample.position, sample.orientation,
                 sample.velocity)
                for sample in samples]

        try:
            samples = (
                CartesianSample(
                    0.0, (0.5, 0.25, 0.1), yaw_quaternion(30.0),
                    (0.1, 0.2, 0.3)),
                CartesianSample(
                    1.0, (1.0, 0.5, 0.2), yaw_quaternion(60.0),
                    (0.3, 0.4, 0.5)),
            )
            write_paths(
                rebase_file,
                (CartesianPath('rebase_path', 'old_ref', samples),))

            gui = make_gui()
            panel = gui.interface_paths
            gui.widget.editor_tabs.setCurrentWidget(gui.widget.paths_page)
            process_events()

            with mock.patch.object(
                    QtWidgets.QFileDialog, 'getOpenFileName',
                    return_value=(rebase_file, '')):
                click_button(panel.btn_open)
            process_events()
            self.assertEqual(panel.route_list.rowCount(), 1)
            select_route_row(panel, 0)
            route = panel._routes[0]
            self.assertEqual(route.path.name, 'rebase_path')
            self.assertEqual(route.path.reference_frame, 'old_ref')
            self.assertEqual(len(route.path.samples), 2)
            self.assertFalse(panel.is_dirty())

            # Keep absolute: old_ref -> new_ref re-expresses every sample.
            state = {}
            with mock.patch.object(
                    panel, '_pick_frame_name', return_value='new_ref'):
                schedule_modal(make_click_handler('Keep absolute', state))
                panel.choose_reference()
            process_events()
            assert_answered(state, ['Keep relative', 'Keep absolute'])
            self.assertEqual(route.path.reference_frame, 'new_ref')
            s0, s1 = route.path.samples
            self.assertTrue(close_enough(s0.position, (0.25, -1.0, 0.1), 6))
            self.assertTrue(
                quaternion_close(s0.orientation, yaw_quaternion(-60.0)))
            self.assertTrue(close_enough(s0.velocity, (0.2, -0.1, 0.3), 6))
            self.assertTrue(close_enough(s1.position, (0.5, -1.5, 0.2), 6))
            self.assertTrue(
                quaternion_close(s1.orientation, yaw_quaternion(-30.0)))
            self.assertTrue(close_enough(s1.velocity, (0.4, -0.3, 0.5), 6))
            self.assertEqual(
                panel.sample_model.data(
                    panel.sample_model.index(0, 1),
                    QtCore.Qt.DisplayRole),
                "(0.250, -1.000, 0.100)")
            rebased = snapshot(route.path.samples)

            # Keep relative: new_ref -> old_ref keeps the numbers as-is.
            state = {}
            with mock.patch.object(
                    panel, '_pick_frame_name', return_value='old_ref'):
                schedule_modal(make_click_handler('Keep relative', state))
                panel.choose_reference()
            process_events()
            assert_answered(state, ['Keep relative', 'Keep absolute'])
            self.assertEqual(route.path.reference_frame, 'old_ref')
            self.assertEqual(snapshot(route.path.samples), rebased)

            # Cancel: the reference and samples stay untouched.
            state = {}
            with mock.patch.object(
                    panel, '_pick_frame_name', return_value='new_ref'):
                schedule_modal(make_click_handler('Cancel', state))
                panel.choose_reference()
            process_events()
            assert_answered(
                state, ['Keep relative', 'Keep absolute', 'Cancel'])
            self.assertEqual(route.path.reference_frame, 'old_ref')
            self.assertEqual(snapshot(route.path.samples), rebased)

            # Missing TF for absolute rebasing warns and leaves the path.
            state = {}
            warnings = []

            def capture_warning(*args, **kwargs):
                warnings.append((args, kwargs))
                return QtWidgets.QMessageBox.Ok

            with mock.patch.object(
                    QtWidgets.QMessageBox, 'warning',
                    side_effect=capture_warning):
                with mock.patch.object(
                        panel, '_pick_frame_name',
                        return_value='missing_ref'):
                    schedule_modal(
                        make_click_handler('Keep absolute', state))
                    panel.choose_reference()
            process_events()
            assert_answered(state, ['Keep relative', 'Keep absolute'])
            self.assertTrue(warnings, "Expected a missing-TF warning")
            self.assertEqual(route.path.reference_frame, 'old_ref')
            self.assertEqual(snapshot(route.path.samples), rebased)
        finally:
            if gui is not None:
                close_gui(gui)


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
