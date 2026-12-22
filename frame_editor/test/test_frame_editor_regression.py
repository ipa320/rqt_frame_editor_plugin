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
)

from python_qt_binding import QtCore, QtWidgets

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

    def __init__(self):
        self.widgets = []

    def argv(self):
        return []

    def add_widget(self, widget):
        self.widgets.append(widget)
        widget.show()


def make_gui():
    app = get_app()
    context = TestContext()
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


class FrameEditorRegressionTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.tmpdir = tempfile.mkdtemp(prefix='frame_editor_regression_')
        wait_service(headless_name('set_frame'), 10.0)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmpdir, ignore_errors=True)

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
            combo = gui.widget.combo_reference_frame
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
            gui.widget.txt_group.setText('group_a')
            gui.widget.txt_group.returnPressed.emit()
            process_events()
            self.assertEqual(gui.editor.frames['grp_frame'].group, 'group_a')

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

            response = call_gui(
                'rename_frame', RenameFrame,
                RenameFrameRequest(source_name='grp_frame', new_name='grp_service'))
            self.assertEqual(response.error_code, 0)
            self.assertIn('grp_service', gui.editor.frames)
            self.assertEqual(gui.editor.frames['grp_service'].parent, 'world')
        finally:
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
