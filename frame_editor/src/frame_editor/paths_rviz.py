#!/usr/bin/env python

import math
import time

import rospy
import tf2_ros

from frame_editor.constructors_geometry import (
    FromTransformStamped, NewPoint, NewVector3, ToPose)
from frame_editor.constructors_std import NewColor
from frame_editor.objects import Frame
from frame_editor.paths import CartesianPath, FramePath

from visualization_msgs.msg import Marker, MarkerArray


PATH_PALETTE = (
    (0.0 / 255.0, 103.0 / 255.0, 197.0 / 255.0),
    (180.0 / 255.0, 73.0 / 255.0, 0.0 / 255.0),
    (25.0 / 255.0, 117.0 / 255.0, 75.0 / 255.0),
    (139.0 / 255.0, 65.0 / 255.0, 165.0 / 255.0),
    (166.0 / 255.0, 12.0 / 255.0, 82.0 / 255.0),
    (20.0 / 255.0, 121.0 / 255.0, 133.0 / 255.0),
)

LINE_WIDTH = 0.012
DOT_SIZE = 0.035
TEXT_SIZE = 0.10
TEXT_Z_OFFSET = 0.12
MARKER_LIFETIME = 5.0
REPUBLISH_INTERVAL = 2.0
TRIAD_LINE_WIDTH = 0.012
TRIAD_AXIS_LENGTH = 0.18
ARROW_TIME_SCALE = 0.25
ARROW_SCALE = (0.02, 0.04, 0.06)
PREVIEW_NAMESPACE = "Path preview"
MIN_PATH_SCALE = 0.05
MAX_PATH_SCALE = 10.0
DEFAULT_PATH_SCALE = 1.0
CLOSE_FLUSH_DELAY = 0.05


def clamp_path_scale(value, default=DEFAULT_PATH_SCALE):
    """Parse *value* as a path scale and clamp it to the supported range."""
    try:
        scale = float(value)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(scale):
        return default
    return min(MAX_PATH_SCALE, max(MIN_PATH_SCALE, scale))


def resolve_path_frames(editor, frame_ids):
    """Resolve TF frame names to world poses without waiting.

    Returns ``{name: (position, orientation) | None}`` for distinct names.
    Retired editor-owned frame IDs are rejected unless they are managed again
    or a fresh TF row identifies an external broadcaster.
    """
    result = {}
    manager = getattr(editor, "retired_frame_ids", None)
    retired = set(manager()) if callable(manager) else set()
    managed = set(getattr(editor, "frames", {}).keys())
    tf_snapshot = None
    for name in frame_ids:
        if name in result:
            continue
        if not isinstance(name, str) or name == "":
            result[name] = None
            continue
        if name == "world":
            result[name] = (
                (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
            continue
        if name in retired and name not in managed:
            if tf_snapshot is None:
                tf_dict = getattr(editor, "tf_dict", None)
                tf_snapshot = tf_dict() if callable(tf_dict) else {}
            checker = getattr(editor, "is_external_tf_entry", None)
            if not callable(checker) or not checker(tf_snapshot.get(name)):
                result[name] = None
                continue
        try:
            transform = Frame.tf_buffer.lookup_transform(
                "world", name, rospy.Time(0))
        except tf2_ros.TransformException:
            result[name] = None
        except Exception:
            result[name] = None
        else:
            position, orientation = FromTransformStamped(transform)
            result[name] = (
                tuple(float(value) for value in position),
                tuple(float(value) for value in orientation))
    return result


def _identity_pose():
    return ToPose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def _delete_marker(namespace, marker_id):
    marker = Marker()
    marker.header.frame_id = "world"
    marker.header.stamp = rospy.Time()  # zero time
    marker.pose = _identity_pose()
    marker.ns = namespace
    marker.id = marker_id
    marker.action = Marker.DELETE
    return marker


def _add_marker(namespace, marker_id, marker_type, frame_id, color,
                frame_locked, scale):
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = rospy.Time()  # zero time
    marker.ns = namespace
    marker.id = marker_id
    marker.type = marker_type
    marker.action = Marker.ADD
    marker.pose = _identity_pose()
    marker.frame_locked = bool(frame_locked)
    marker.lifetime = rospy.Duration(MARKER_LIFETIME)
    marker.color = NewColor(color[0], color[1], color[2], 1.0)
    marker.scale = NewVector3(*scale)
    return marker


def _frame_route_markers(namespace, color, path, poses, scale=1.0):
    markers = []
    waypoints = path.waypoints
    resolved = []
    for waypoint in waypoints:
        pose = poses.get(waypoint) if hasattr(poses, "get") else None
        if pose is None and waypoint == "world":
            pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        resolved.append(pose)

    edge_points = []
    for index in range(len(resolved) - 1):
        start = resolved[index]
        end = resolved[index + 1]
        if start is None or end is None:
            continue
        edge_points.append(NewPoint(*start[0]))
        edge_points.append(NewPoint(*end[0]))
    if edge_points:
        line = _add_marker(
            namespace, 0, Marker.LINE_LIST, "world", color, False,
            (LINE_WIDTH * scale, 0.0, 0.0))
        line.points = edge_points
        markers.append(line)

    point_positions = [pose[0] for pose in resolved if pose is not None]
    if point_positions:
        points = _add_marker(
            namespace, 1, Marker.SPHERE_LIST, "world", color, False,
            (DOT_SIZE * scale, DOT_SIZE * scale, DOT_SIZE * scale))
        points.points = [NewPoint(*position)
                         for position in point_positions]
        markers.append(points)

    for index, pose in enumerate(resolved):
        if pose is None:
            continue
        label = _add_marker(
            namespace, 2 + index, Marker.TEXT_VIEW_FACING, "world", color,
            False, (0.0, 0.0, TEXT_SIZE * scale))
        position = pose[0]
        label.pose = ToPose((
            position[0], position[1],
            position[2] + TEXT_Z_OFFSET * scale),
            (0.0, 0.0, 0.0, 1.0))
        label.text = str(index + 1)
        markers.append(label)
    return tuple(markers)


def _cartesian_route_markers(namespace, color, path, available, scale=1.0):
    if not available or not path.samples:
        return ()
    markers = []
    frame_id = path.reference_frame
    if len(path.samples) >= 2:
        line = _add_marker(
            namespace, 0, Marker.LINE_STRIP, frame_id, color, True,
            (LINE_WIDTH * scale, 0.0, 0.0))
        line.points = [NewPoint(*sample.position)
                       for sample in path.samples]
        markers.append(line)
    endpoints = [path.samples[0]]
    if len(path.samples) > 1:
        endpoints.append(path.samples[-1])
    points = _add_marker(
        namespace, 1, Marker.SPHERE_LIST, frame_id, color, True,
        (DOT_SIZE * scale, DOT_SIZE * scale, DOT_SIZE * scale))
    points.points = [NewPoint(*sample.position) for sample in endpoints]
    markers.append(points)
    return tuple(markers)


class PathsRviz(object):
    """Owns the two path MarkerArray publishers and their snapshot caches."""

    def __init__(self):
        self.route_publisher = None
        self.preview_publisher = None
        self._closed = False
        self._route_cache = {}
        self._route_keys = set()
        self._route_snapshot = []
        self._scale = 1.0
        self._preview_pose = None
        self._preview_velocity = None
        self._preview_keys = set()
        self._preview_snapshot = []
        self._next_republish = None
        try:
            self.route_publisher = rospy.Publisher(
                "frame_editor_paths", MarkerArray,
                queue_size=1, latch=True)
            self.preview_publisher = rospy.Publisher(
                "frame_editor_path_preview", MarkerArray,
                queue_size=1, latch=True)
        except Exception:
            for publisher in (self.route_publisher, self.preview_publisher):
                if publisher is not None:
                    try:
                        publisher.unregister()
                    except Exception:
                        pass
            self.route_publisher = None
            self.preview_publisher = None
            raise

    def set_routes(self, routes, poses):
        """Update shown routes; publishes only deltas or changed routes."""
        if self._closed or self.route_publisher is None:
            return
        desired_namespaces = set()
        desired_keys = set()
        changed_namespaces = set()
        new_cache = {}
        for namespace, color, path in routes:
            desired_namespaces.add(namespace)
            color = tuple(float(component) for component in color[:3])
            available = True
            pose_signature = None
            if isinstance(path, CartesianPath):
                pose = poses.get(path.reference_frame) if hasattr(
                    poses, "get") else None
                if pose is None and path.reference_frame == "world":
                    pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
                available = pose is not None
            elif isinstance(path, FramePath):
                pose_signature = tuple(
                    poses.get(waypoint) if hasattr(poses, "get") else None
                    for waypoint in path.waypoints)
            else:
                continue
            cached = self._route_cache.get(namespace)
            reusable = False
            if cached is not None:
                if isinstance(path, CartesianPath):
                    reusable = (
                        cached["path"] is path
                        and cached["color"] == color
                        and cached["available"] == available)
                else:
                    reusable = (
                        cached["path"] is path
                        and cached["color"] == color
                        and cached["pose_signature"] == pose_signature)
            if reusable:
                markers = cached["markers"]
            else:
                if isinstance(path, CartesianPath):
                    markers = _cartesian_route_markers(
                        namespace, color, path, available, self._scale)
                else:
                    markers = _frame_route_markers(
                        namespace, color, path, poses, self._scale)
                changed_namespaces.add(namespace)
            new_cache[namespace] = {
                "path": path,
                "color": color,
                "available": available,
                "pose_signature": pose_signature,
                "poses": poses if isinstance(path, FramePath) else None,
                "markers": markers,
            }
            for marker in markers:
                desired_keys.add((marker.ns, marker.id))
        self._route_cache = new_cache
        removed_keys = self._route_keys - desired_keys
        delta = MarkerArray()
        for namespace, marker_id in sorted(removed_keys):
            delta.markers.append(_delete_marker(namespace, marker_id))
        for namespace in sorted(changed_namespaces):
            delta.markers.extend(self._route_cache[namespace]["markers"])
        if delta.markers:
            self.route_publisher.publish(delta)
        self._route_keys = desired_keys
        self._rebuild_route_snapshot()

    def _rebuild_route_snapshot(self):
        snapshot = []
        for namespace in sorted(self._route_cache):
            snapshot.extend(self._route_cache[namespace]["markers"])
        self._route_snapshot = snapshot

    def set_scale(self, scale):
        """Scale route and preview marker sizes, republishing live state."""
        scale = clamp_path_scale(scale)
        if scale == self._scale:
            return
        self._scale = scale
        if self._closed:
            return
        for namespace, entry in self._route_cache.items():
            path = entry["path"]
            if isinstance(path, CartesianPath):
                entry["markers"] = _cartesian_route_markers(
                    namespace, entry["color"], path, entry["available"],
                    scale)
            else:
                entry["markers"] = _frame_route_markers(
                    namespace, entry["color"], path, entry["poses"], scale)
        if self.route_publisher is not None and self._route_cache:
            array = MarkerArray()
            for namespace in sorted(self._route_cache):
                array.markers.extend(self._route_cache[namespace]["markers"])
            self.route_publisher.publish(array)
            self._route_keys = set(
                (marker.ns, marker.id)
                for entry in self._route_cache.values()
                for marker in entry["markers"])
            self._rebuild_route_snapshot()
        if self.preview_publisher is not None:
            self._publish_preview()

    def set_preview(self, pose, velocity=None):
        """Store the preview pose/velocity and publish or clear markers."""
        if pose is None:
            self._preview_pose = None
            self._preview_velocity = None
        else:
            position, orientation = pose
            self._preview_pose = (
                tuple(float(value) for value in position),
                tuple(float(value) for value in orientation))
            self._preview_velocity = (
                None if velocity is None
                else tuple(float(component) for component in velocity))
        if self._closed or self.preview_publisher is None:
            return
        self._publish_preview()

    def _publish_preview(self):
        """Publish the stored preview triad and optional velocity arrow."""
        if self._preview_pose is None:
            if not self._preview_keys:
                return
            array = MarkerArray()
            for namespace, marker_id in sorted(self._preview_keys):
                array.markers.append(_delete_marker(namespace, marker_id))
            self.preview_publisher.publish(array)
            self._preview_keys = set()
            self._preview_snapshot = []
            return

        position, orientation = self._preview_pose
        scale = self._scale
        axis = TRIAD_AXIS_LENGTH * scale
        triad = _add_marker(
            PREVIEW_NAMESPACE, 0, Marker.LINE_LIST, "world",
            (1.0, 1.0, 1.0), False, (TRIAD_LINE_WIDTH * scale, 0.0, 0.0))
        triad.pose = ToPose(position, orientation)
        triad.points = [
            NewPoint(0.0, 0.0, 0.0), NewPoint(axis, 0.0, 0.0),
            NewPoint(0.0, 0.0, 0.0), NewPoint(0.0, axis, 0.0),
            NewPoint(0.0, 0.0, 0.0), NewPoint(0.0, 0.0, axis),
        ]
        red = NewColor(1.0, 0.0, 0.0, 1.0)
        green = NewColor(0.0, 1.0, 0.0, 1.0)
        blue = NewColor(0.0, 0.0, 1.0, 1.0)
        triad.colors = [red, red, green, green, blue, blue]

        add_markers = [triad]
        new_keys = {(PREVIEW_NAMESPACE, 0)}
        velocity = self._preview_velocity
        if velocity is not None:
            speed = math.sqrt(sum(
                component ** 2 for component in velocity))
            if speed > 0.0:
                arrow = _add_marker(
                    PREVIEW_NAMESPACE, 1, Marker.ARROW, "world",
                    (1.0, 1.0, 0.0), False,
                    tuple(component * scale for component in ARROW_SCALE))
                start = position
                end = tuple(
                    position[index] + velocity[index] * ARROW_TIME_SCALE
                    for index in range(3))
                arrow.points = [NewPoint(*start), NewPoint(*end)]
                add_markers.append(arrow)
                new_keys.add((PREVIEW_NAMESPACE, 1))

        array = MarkerArray()
        for namespace, marker_id in sorted(self._preview_keys - new_keys):
            array.markers.append(_delete_marker(namespace, marker_id))
        array.markers.extend(add_markers)
        self.preview_publisher.publish(array)
        self._preview_keys = new_keys
        self._preview_snapshot = add_markers

    def republish_if_due(self, now):
        """Republish cached ADD snapshots at the periodic interval."""
        if self._closed:
            return
        now = float(now)
        if self._next_republish is None:
            self._next_republish = now + REPUBLISH_INTERVAL
            return
        if now < self._next_republish:
            return
        self._next_republish = now + REPUBLISH_INTERVAL
        if self.route_publisher is not None and self._route_snapshot:
            array = MarkerArray()
            array.markers = list(self._route_snapshot)
            self.route_publisher.publish(array)
        if self.preview_publisher is not None and self._preview_snapshot:
            array = MarkerArray()
            array.markers = list(self._preview_snapshot)
            self.preview_publisher.publish(array)

    def close(self):
        if self._closed:
            return
        self._closed = True
        route_publisher = self.route_publisher
        preview_publisher = self.preview_publisher
        self.route_publisher = None
        self.preview_publisher = None
        try:
            if route_publisher is not None:
                try:
                    if self._route_keys:
                        array = MarkerArray()
                        for namespace, marker_id in sorted(self._route_keys):
                            array.markers.append(
                                _delete_marker(namespace, marker_id))
                        route_publisher.publish(array)
                        time.sleep(CLOSE_FLUSH_DELAY)
                except Exception:
                    pass
                finally:
                    try:
                        route_publisher.unregister()
                    except Exception:
                        pass
            if preview_publisher is not None:
                try:
                    if self._preview_keys:
                        array = MarkerArray()
                        for namespace, marker_id in sorted(self._preview_keys):
                            array.markers.append(
                                _delete_marker(namespace, marker_id))
                        preview_publisher.publish(array)
                        time.sleep(CLOSE_FLUSH_DELAY)
                except Exception:
                    pass
                finally:
                    try:
                        preview_publisher.unregister()
                    except Exception:
                        pass
        finally:
            self._route_cache = {}
            self._route_keys = set()
            self._route_snapshot = []
            self._preview_pose = None
            self._preview_velocity = None
            self._preview_keys = set()
            self._preview_snapshot = []

# eof
