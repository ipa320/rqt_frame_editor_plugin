#!/usr/bin/env python

import threading

import rospy

from frame_editor.objects import *
from frame_editor.commands import *
from frame_editor.interface import Interface

from frame_editor.constructors_geometry import *
from frame_editor.constructors_std import *

from geometry_msgs.msg import Pose

from interactive_markers.interactive_marker_server import *
from visualization_msgs.msg import InteractiveMarkerControl
from visualization_msgs.msg import InteractiveMarkerFeedback


class FrameEditor_InteractiveMarker(Interface):

    _server = None
    _server_lock = threading.Lock()
    _wire_serial = 0
    _wire_serial_lock = threading.Lock()

    @classmethod
    def get_server(cls):
        with cls._server_lock:
            if cls._server is None:
                cls._server = InteractiveMarkerServer("frame_editor_interactive")
            return cls._server

    @classmethod
    def next_wire_serial(cls):
        with cls._wire_serial_lock:
            cls._wire_serial += 1
            return cls._wire_serial

    def __init__(self, frame_editor):
        self.editor = frame_editor
        self.editor.observers.append(self)

        self.server = self.get_server()
        self.set_marker_settings(["x", "y", "z", "a", "b", "c"])

        self.bound_frame = None
        self.bound_parent = None
        self.bound_name = None
        self.wire_name = None
        self.int_marker = None
        self.callback = None

    def update(self, editor, level, elements):
        active = self.editor.active_frame

        if level & 2 and active is not self.bound_frame:
            self.make_interactive(active)
            return

        if level & 4:
            if active is None:
                if self.bound_frame is not None:
                    self.make_interactive(None)
            elif (self.bound_frame is not active
                  or self.bound_parent != active.parent
                  or self.bound_name != active.name):
                self.make_interactive(active)
            else:
                self.refresh_marker(active)

    def _ignore_feedback(self, feedback):
        pass

    def _make_feedback_callback(self, bound_frame, bound_parent, bound_name, wire_name):
        def callback(feedback):
            if feedback.event_type != InteractiveMarkerFeedback.POSE_UPDATE:
                return
            if feedback.header.frame_id != bound_parent:
                return
            position = FromPoint(feedback.pose.position)
            orientation = FromQuaternion(feedback.pose.orientation)

            def operation():
                if self.bound_frame is not bound_frame:
                    return
                if self.bound_parent != bound_parent:
                    return
                if self.bound_name != bound_name:
                    return
                if self.wire_name != wire_name:
                    return
                if self.editor.active_frame is not bound_frame:
                    return
                if self.editor.frames.get(bound_frame.name) is not bound_frame:
                    return
                if bound_frame.name != bound_name:
                    return
                if bound_frame.parent != bound_parent:
                    return
                self.editor.command(
                    Command_SetPose(self.editor, bound_frame, position, orientation))

            self.editor.post_to_owner(operation)
        return callback

    def make_interactive(self, frame):
        ## Stop currently active wire marker
        if self.wire_name is not None:
            self.server.erase(self.wire_name)
            self.server.applyChanges()

        self.bound_frame = frame
        self.bound_parent = frame.parent if frame is not None else None
        self.bound_name = frame.name if frame is not None else None
        self.wire_name = None
        self.int_marker = None
        self.callback = None

        if frame is None:
            return

        self.set_marker_settings(["x", "y", "z", "a", "b", "c"], frame)

        wire_name = "{}__frame_editor_{}".format(frame.name, self.next_wire_serial())
        self.wire_name = wire_name

        self.int_marker.name = wire_name
        self.int_marker.header.frame_id = frame.parent
        self.int_marker.header.stamp = rospy.Time(0)
        self.int_marker.pose = frame.pose

        callback = self._make_feedback_callback(frame, frame.parent, frame.name, wire_name)
        self.callback = callback
        self.server.insert(self.int_marker, callback, InteractiveMarkerFeedback.POSE_UPDATE)
        self.server.setCallback(wire_name, self._ignore_feedback)
        self.server.applyChanges()

    def refresh_marker(self, frame):
        if self.int_marker is None or self.wire_name is None:
            return
        self.int_marker.header.frame_id = frame.parent
        self.int_marker.header.stamp = rospy.Time(0)
        self.int_marker.pose = frame.pose
        if self.callback is not None:
            self.server.insert(self.int_marker, self.callback, InteractiveMarkerFeedback.POSE_UPDATE)
            self.server.setCallback(self.wire_name, self._ignore_feedback)
        else:
            self.server.insert(self.int_marker)
        self.server.applyChanges()

    def close(self):
        if self.wire_name is not None:
            self.server.erase(self.wire_name)
            self.server.applyChanges()
        self.wire_name = None
        self.bound_frame = None
        self.bound_parent = None
        self.bound_name = None
        self.int_marker = None
        self.callback = None

    def set_marker_settings(self, arrows, frame=None, scale=0.25):
        '''arrows is a list with any number of the following strings: ["x", "y", "z", "a", "b", "c"].'''

        if frame:
            style = frame.style
        else:
            style = "none"

        ## Marker
        int_marker = InteractiveMarker()
        int_marker.header.frame_id = ""
        int_marker.name = ""
        int_marker.description = "Frame Editor"
        int_marker.pose = Pose()
        int_marker.scale = scale

        if "x" in arrows:
            control = InteractiveMarkerControl()
            control.name = "move_x"
            control.orientation = NewQuaternion(1, 0, 0, 1)
            control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            int_marker.controls.append(control)

        if "y" in arrows:
            control = InteractiveMarkerControl()
            control.name = "move_y"
            control.orientation = NewQuaternion(0, 1, 0, 1)
            control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            int_marker.controls.append(control)

        if "z" in arrows:
            control = InteractiveMarkerControl()
            control.name = "move_z"
            control.orientation = NewQuaternion(0, 0, 1, 1)
            control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            int_marker.controls.append(control)

        if "a" in arrows:
            control = InteractiveMarkerControl()
            control.name = "rotate_x"
            control.orientation = NewQuaternion(1, 0, 0, 1)
            control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
            int_marker.controls.append(control)

        if "b" in arrows:
            control = InteractiveMarkerControl()
            control.name = "rotate_y"
            control.orientation = NewQuaternion(0, 1, 0, 1)
            control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
            int_marker.controls.append(control)

        if "c" in arrows:
            control = InteractiveMarkerControl()
            control.name = "rotate_z"
            control.orientation = NewQuaternion(0, 0, 1, 1)
            control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
            int_marker.controls.append(control)

        self.int_marker = int_marker

# eof
