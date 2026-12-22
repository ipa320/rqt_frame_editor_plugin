#!/usr/bin/env python

import copy
import rospy

from frame_editor.interface import Interface
from frame_editor.objects import Frame
from frame_editor.constructors_geometry import NewPoint, NewVector3, ToPose
from frame_editor.constructors_std import NewColor

from visualization_msgs.msg import Marker, MarkerArray


class FrameEditor_Markers(Interface):

    AXES_NAMESPACE = "Frame axes"
    SHAPES_NAMESPACE = "Frame shapes"
    NAMES_NAMESPACE = "Frame names"

    def __init__(self, frame_editor):
        self.editor = frame_editor
        self.editor.observers.append(self)

        self.publisher = rospy.Publisher("frame_editor_marker", Marker, queue_size=10, latch=False)

        self._follow_publisher = None
        self._follow_names = None
        self._follow_tf_names = ()
        self._published_follow_keys = set()
        self._axis_ids = {}
        self._name_ids = {}
        self._editable_color = (0.0, 0.20, 0.80)
        self._external_color = (0.85, 0.35, 0.0)
        self._show_axes = True
        self._show_shapes = True
        self._show_names = True
        self._axis_scale = 1.0
        self._overlay_alpha = 1.0

    @property
    def follow_rows_enabled(self):
        return self._follow_publisher is not None

    def set_category_colors(self, editable_color, external_color):
        self._editable_color = tuple(editable_color[:3])
        self._external_color = tuple(external_color[:3])
        if (self._follow_publisher is not None
                and self._follow_names is not None):
            self._publish_follow_snapshot()

    def configure_overlay(self, show_axes=None, show_shapes=None,
                          show_names=None, axis_scale=None, alpha=None):
        if show_axes is not None:
            self._show_axes = bool(show_axes)
        if show_shapes is not None:
            self._show_shapes = bool(show_shapes)
        if show_names is not None:
            self._show_names = bool(show_names)
        if axis_scale is not None:
            try:
                scale = float(axis_scale)
            except (TypeError, ValueError):
                scale = 1.0
            self._axis_scale = max(0.01, min(10.0, scale))
        if alpha is not None:
            try:
                alpha = float(alpha)
            except (TypeError, ValueError):
                alpha = 1.0
            self._overlay_alpha = max(0.0, min(1.0, alpha))
        if (self._follow_publisher is not None
                and self._follow_names is not None):
            self._publish_follow_snapshot()

    def enable_follow_rows(self):
        if self._follow_publisher is None:
            self._follow_publisher = rospy.Publisher(
                "frame_editor_visible_markers", MarkerArray,
                queue_size=1, latch=True)

    def set_follow_rows(self, names):
        if self._follow_publisher is None:
            return
        normalized = tuple(sorted(set(str(name) for name in names)))
        if normalized == self._follow_names:
            return
        self._follow_names = normalized
        self._publish_follow_snapshot()

    def set_follow_tf_rows(self, names):
        if self._follow_publisher is None:
            return
        normalized = tuple(sorted(set(str(name) for name in names)))
        if normalized == self._follow_tf_names:
            return
        self._follow_tf_names = normalized
        self._publish_follow_snapshot()

    def _make_follow_axes_marker(self, name):
        axis_id = self._axis_ids.get(name)
        if axis_id is None:
            axis_id = Frame.create_new_id()
            self._axis_ids[name] = axis_id
        scale = self._axis_scale
        alpha = self._overlay_alpha
        length = 0.25 * scale
        marker = Marker()
        marker.header.frame_id = name
        marker.header.stamp = rospy.Time() # zero time
        marker.ns = self.AXES_NAMESPACE
        marker.id = axis_id
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose = ToPose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        marker.frame_locked = True
        marker.scale = NewVector3(0.012 * scale, 0.0, 0.0)
        marker.lifetime = rospy.Duration(5.0)
        marker.color = NewColor(1, 1, 1, alpha)
        origin = NewPoint(0.0, 0.0, 0.0)
        marker.points = [
            origin, NewPoint(length, 0.0, 0.0),
            origin, NewPoint(0.0, length, 0.0),
            origin, NewPoint(0.0, 0.0, length),
        ]
        red = NewColor(1, 0, 0, alpha)
        green = NewColor(0, 1, 0, alpha)
        blue = NewColor(0, 0, 1, alpha)
        marker.colors = [red, red, green, green, blue, blue]
        return marker

    def _effective_follow_names(self):
        left_names = self._follow_names if self._follow_names is not None else ()
        return tuple(sorted(set(left_names) | set(self._follow_tf_names)))

    def _make_follow_name_marker(self, name, shape_frame, editable):
        name_id = self._name_ids.get(name)
        if name_id is None:
            name_id = Frame.create_new_id()
            self._name_ids[name] = name_id
        scale = self._axis_scale
        alpha = self._overlay_alpha
        z = 0.32 * scale
        if shape_frame is not None:
            scale_z = getattr(shape_frame.marker, "scale", None)
            if scale_z is not None:
                scale_z = getattr(scale_z, "z", None)
                if isinstance(scale_z, (int, float)):
                    z = max(z, abs(scale_z) / 2.0 + 0.15 * scale)
        marker = Marker()
        marker.header.frame_id = name
        marker.header.stamp = rospy.Time() # zero time
        marker.ns = self.NAMES_NAMESPACE
        marker.id = name_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose = ToPose((0.0, 0.0, z), (0.0, 0.0, 0.0, 1.0))
        marker.frame_locked = True
        marker.lifetime = rospy.Duration(5.0)
        if editable:
            marker.color = NewColor(
                self._editable_color[0],
                self._editable_color[1],
                self._editable_color[2], alpha)
        else:
            marker.color = NewColor(
                self._external_color[0],
                self._external_color[1],
                self._external_color[2], alpha)
        marker.text = name
        marker.scale = NewVector3(0.0, 0.0, 0.15 * scale)
        return marker

    def _publish_follow_snapshot(self):
        effective_names = self._effective_follow_names()
        for name in list(self._axis_ids):
            if name not in self.editor.frames and name not in effective_names:
                del self._axis_ids[name]
        for name in list(self._name_ids):
            if name not in self.editor.frames and name not in effective_names:
                del self._name_ids[name]

        left_names = set(self._follow_names or ())
        add_markers = []
        for name in effective_names:
            frame = self.editor.frames.get(name)
            if frame is not None and frame.hidden:
                continue
            shape_frame = None
            if name in left_names and frame is not None and frame.marker is not None:
                if frame.style == "mesh" and not getattr(frame, "path", ""):
                    shape_frame = None
                else:
                    shape_frame = frame
                    if self._show_shapes:
                        shape = self._make_marker(frame, Marker.ADD)
                        shape.ns = self.SHAPES_NAMESPACE
                        shape.lifetime = rospy.Duration(5.0)
                        shape.color.a = max(
                            0.0,
                            min(1.0,
                                shape.color.a * self._overlay_alpha))
                        add_markers.append(shape)
            if self._show_axes:
                add_markers.append(self._make_follow_axes_marker(name))
            if self._show_names:
                add_markers.append(
                    self._make_follow_name_marker(
                        name, shape_frame, frame is not None))

        add_markers.sort(key=lambda marker: (marker.ns, marker.id))
        new_keys = set((marker.ns, marker.id) for marker in add_markers)

        array = MarkerArray()
        for ns, marker_id in sorted(self._published_follow_keys - new_keys):
            delete = Marker()
            delete.header.frame_id = "world"
            delete.header.stamp = rospy.Time() # zero time
            delete.pose = ToPose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
            delete.ns = ns
            delete.id = marker_id
            delete.action = Marker.DELETE
            array.markers.append(delete)
        array.markers.extend(add_markers)

        self._follow_publisher.publish(array)
        self._published_follow_keys = new_keys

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
        if self._follow_publisher is not None and self._follow_names is not None:
            self._publish_follow_snapshot()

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
        if self._follow_publisher is not None:
            try:
                array = MarkerArray()
                for ns, marker_id in sorted(self._published_follow_keys):
                    delete = Marker()
                    delete.header.frame_id = "world"
                    delete.header.stamp = rospy.Time() # zero time
                    delete.pose = ToPose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
                    delete.ns = ns
                    delete.id = marker_id
                    delete.action = Marker.DELETE
                    array.markers.append(delete)
                self._follow_publisher.publish(array)
            except Exception:
                pass
            finally:
                try:
                    self._follow_publisher.unregister()
                except Exception:
                    pass
        self._follow_publisher = None
        self._follow_names = None
        self._follow_tf_names = ()
        self._published_follow_keys = set()
        self._axis_ids = {}
        self._name_ids = {}

# eof
