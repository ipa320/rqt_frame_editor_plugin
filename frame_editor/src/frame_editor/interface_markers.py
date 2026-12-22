#!/usr/bin/env python

import copy
import rospy

from frame_editor.interface import Interface

from visualization_msgs.msg import Marker


class FrameEditor_Markers(Interface):

    def __init__(self, frame_editor):
        self.editor = frame_editor
        self.editor.observers.append(self)

        self.publisher = rospy.Publisher("frame_editor_marker", Marker, queue_size=10, latch=False)

    def update(self, editor, level, elements):
        for element in elements:
            if not element:
                continue
            if element.marker is not None:
                self.publish_marker(element)

    def _make_marker(self, element, action):
        marker = copy.deepcopy(element.marker)
        marker.header.frame_id = element.name
        marker.header.stamp = rospy.Time() # zero time
        marker.ns = "frame_editor_markers"
        marker.frame_locked = True # Tells rviz to retransform the marker into the current location of the specified frame every update cycle.
        marker.action = action
        return marker

    def publish_marker(self, element):
        if element.hidden or (element.style == "mesh" and not getattr(element, "path", "")):
            marker = self._make_marker(element, Marker.DELETE)
        else:
            element.update_marker()
            marker = self._make_marker(element, Marker.ADD)
        self.publisher.publish(marker)

    def publish_current(self):
        for element in list(self.editor.frames.values()):
            if element.marker is not None:
                self.publish_marker(element)

    def close(self):
        for element in list(self.editor.frames.values()):
            if element.marker is None or element.hidden:
                continue
            if element.style == "mesh" and not getattr(element, "path", ""):
                continue
            try:
                self.publisher.publish(self._make_marker(element, Marker.DELETE))
            except Exception:
                pass
        try:
            self.publisher.unregister()
        except Exception:
            pass

# eof
