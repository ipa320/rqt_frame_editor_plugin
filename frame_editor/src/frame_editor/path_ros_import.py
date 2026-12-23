#!/usr/bin/env python

import rospy
from geometry_msgs.msg import Transform, Twist
from trajectory_msgs.msg import (
    MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint)

from frame_editor.paths import decode_paths


SEND_TOPIC = "/frame_editor/send_path"


def _duration_seconds(duration, label):
    if duration is None:
        raise ValueError("{}: missing time_from_start".format(label))
    try:
        to_sec = getattr(duration, "to_sec", None)
        if callable(to_sec):
            value = float(to_sec())
        else:
            value = float(duration.secs) + float(duration.nsecs) * 1e-9
    except Exception:
        raise ValueError("{}: invalid time_from_start".format(label))
    return value


def cartesian_from_ros(message):
    """Convert a MultiDOFJointTrajectory message to a CartesianPath.

    The message must carry exactly one joint and one transform/velocity per
    point. Publication stamp, angular velocity and accelerations are ignored.
    """
    header = getattr(message, "header", None)
    frame_id = getattr(header, "frame_id", None) if header is not None else None
    if not isinstance(frame_id, str) or frame_id.strip() == "":
        raise ValueError("Message header.frame_id must be nonblank")
    frame_id = frame_id.strip()

    joint_names = getattr(message, "joint_names", None)
    if not isinstance(joint_names, (list, tuple)) or len(joint_names) != 1:
        count = len(joint_names) if isinstance(
            joint_names, (list, tuple)) else 0
        raise ValueError(
            "Expected exactly one joint name (got {})".format(count))
    joint_name = joint_names[0]
    if not isinstance(joint_name, str) or joint_name.strip() == "":
        raise ValueError("Joint name must be nonblank")
    joint_name = joint_name.strip()

    points = getattr(message, "points", None)
    if not isinstance(points, (list, tuple)) or len(points) == 0:
        raise ValueError("Trajectory has no points")

    samples = []
    for index, point in enumerate(points):
        label = "point {}".format(index + 1)
        transforms = getattr(point, "transforms", None)
        if not isinstance(transforms, (list, tuple)) or len(transforms) != 1:
            count = len(transforms) if isinstance(
                transforms, (list, tuple)) else 0
            raise ValueError(
                "{}: expected exactly one transform (got {})".format(
                    label, count))
        velocities = getattr(point, "velocities", None)
        if not isinstance(velocities, (list, tuple)) or len(velocities) != 1:
            count = len(velocities) if isinstance(
                velocities, (list, tuple)) else 0
            raise ValueError(
                "{}: expected exactly one velocity (got {})".format(
                    label, count))
        transform = transforms[0]
        velocity = velocities[0]
        time_s = _duration_seconds(
            getattr(point, "time_from_start", None), label)
        translation = transform.translation
        rotation = transform.rotation
        linear = velocity.linear
        samples.append({
            "time_s": time_s,
            "position": [
                translation.x, translation.y, translation.z],
            "orientation": [
                rotation.x, rotation.y, rotation.z, rotation.w],
            "velocity": [linear.x, linear.y, linear.z],
        })

    data = {
        "version": 1,
        "paths": [{
            "name": joint_name,
            "kind": "cartesian",
            "reference_frame": frame_id,
            "samples": samples,
        }],
    }
    try:
        return decode_paths(data)[0]
    except ValueError as error:
        raise ValueError(str(error))


def trajectory_from_preview(path, keys):
    """Build a world-frame MultiDOFJointTrajectory for a path preview.

    The path name travels in ``joint_names`` so the standard message carries
    the requested path identity. Frame paths use zero feed-forward velocity;
    Cartesian paths preserve the supplied velocity rotated into world.
    """
    message = MultiDOFJointTrajectory()
    message.header.frame_id = "world"
    message.header.stamp = rospy.Time.now()
    message.joint_names = [path.name]
    for time_s, position, orientation, velocity in keys:
        point = MultiDOFJointTrajectoryPoint()
        point.time_from_start = rospy.Duration.from_sec(float(time_s))
        transform = Transform()
        transform.translation.x = float(position[0])
        transform.translation.y = float(position[1])
        transform.translation.z = float(position[2])
        transform.rotation.x = float(orientation[0])
        transform.rotation.y = float(orientation[1])
        transform.rotation.z = float(orientation[2])
        transform.rotation.w = float(orientation[3])
        twist = Twist()
        if velocity is not None:
            twist.linear.x = float(velocity[0])
            twist.linear.y = float(velocity[1])
            twist.linear.z = float(velocity[2])
        point.transforms = [transform]
        point.velocities = [twist]
        point.accelerations = []
        message.points.append(point)
    return message

# eof
