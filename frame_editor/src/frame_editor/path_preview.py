#!/usr/bin/env python

import math

import tf.transformations as transformations

from frame_editor.paths import (
    CartesianPath, CartesianSample, FramePath)


def _normalize(quaternion):
    norm = math.sqrt(sum(float(value) * float(value) for value in quaternion))
    if norm == 0.0:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(float(value) / norm for value in quaternion)


def _same_rotation(first, second):
    dot = abs(sum(a * b for a, b in zip(first, second)))
    return dot >= 1.0 - 1e-12


def _distance(first, second):
    return math.sqrt(sum(
        (float(b) - float(a)) ** 2 for a, b in zip(first, second)))


def _frame_preview(path, poses):
    if not isinstance(path.duration_s, (int, float)) or isinstance(
            path.duration_s, bool) or not math.isfinite(
            float(path.duration_s)) or path.duration_s <= 0.0:
        raise ValueError("Duration must be finite and positive")
    if len(path.waypoints) < 2:
        raise ValueError(
            "Frame path '{}' needs at least two waypoints".format(path.name))
    resolved = []
    for index, waypoint in enumerate(path.waypoints):
        pose = poses.get(waypoint) if hasattr(poses, "get") else None
        if pose is None and waypoint == "world":
            pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        if pose is None:
            raise ValueError(
                "Waypoint {} '{}' is unresolved (missing TF)".format(
                    index + 1, waypoint))
        position, orientation = pose
        resolved.append((
            tuple(float(value) for value in position),
            _normalize(orientation)))

    legs = []
    for index in range(len(resolved) - 1):
        start = resolved[index]
        end = resolved[index + 1]
        distance = _distance(start[0], end[0])
        rotation = not _same_rotation(start[1], end[1])
        if distance == 0.0 and not rotation:
            continue
        if distance == 0.0:
            legs.append(("turn", distance, start, end))
        else:
            legs.append(("translation", distance, start, end))

    if not legs:
        raise ValueError("No movement to preview")

    duration = float(path.duration_s)
    turns = [leg for leg in legs if leg[0] == "turn"]
    translations = [leg for leg in legs if leg[0] == "translation"]
    total_distance = sum(leg[1] for leg in translations)

    shares = {}
    if turns and translations:
        turn_share = (0.1 * duration) / len(turns)
        translation_total = 0.9 * duration
        for leg in turns:
            shares[id(leg)] = turn_share
        for leg in translations:
            shares[id(leg)] = (
                translation_total * leg[1] / total_distance)
    elif turns:
        turn_share = duration / len(turns)
        for leg in turns:
            shares[id(leg)] = turn_share
    else:
        for leg in translations:
            shares[id(leg)] = duration * leg[1] / total_distance

    keys = [(0.0, resolved[0][0], resolved[0][1], None)]
    elapsed = 0.0
    for leg in legs:
        elapsed += shares[id(leg)]
        end = leg[3]
        keys.append((elapsed, end[0], end[1], None))
    if keys[-1][0] != duration:
        keys[-1] = (
            duration, keys[-1][1], keys[-1][2], keys[-1][3])
    return tuple(keys)


def _cartesian_preview(path, poses):
    if len(path.samples) < 2:
        raise ValueError(
            "Cartesian path '{}' needs at least two samples".format(
                path.name))
    reference = path.reference_frame
    if reference == "world":
        reference_pose = poses.get("world") if hasattr(poses, "get") else None
        if reference_pose is None:
            reference_pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    else:
        reference_pose = poses.get(reference) if hasattr(poses, "get") else None
        if reference_pose is None:
            raise ValueError(
                "Reference frame '{}' is unresolved (missing TF)".format(
                    reference))
    reference_position, reference_orientation = reference_pose
    reference_position = tuple(
        float(value) for value in reference_position)
    reference_orientation = _normalize(reference_orientation)
    matrix = transformations.quaternion_matrix(reference_orientation)[:3, :3]

    def rotate(vector):
        return tuple(
            float(sum(matrix[row][column] * float(vector[column])
                        for column in range(3)))
            for row in range(3))

    keys = []
    previous_time = None
    for index, sample in enumerate(path.samples):
        time_s = float(sample.time_s)
        if not math.isfinite(time_s):
            raise ValueError(
                "Sample {} time must be finite".format(index + 1))
        if previous_time is not None and time_s <= previous_time:
            raise ValueError(
                "Sample times must be strictly increasing "
                "(sample {})".format(index + 1))
        previous_time = time_s
        rotated_position = rotate(sample.position)
        world_position = tuple(
            reference_position[i] + rotated_position[i]
            for i in range(3))
        world_orientation = _normalize(
            transformations.quaternion_multiply(
                reference_orientation, _normalize(sample.orientation)))
        world_velocity = rotate(sample.velocity)
        keys.append((
            time_s, world_position, world_orientation, world_velocity))
    return tuple(keys)


def rebase_cartesian_samples(samples, source_pose, target_pose):
    """Rebase Cartesian samples from one reference frame to another.

    The samples keep their world pose: positions and velocities are
    transformed so that the world result is unchanged when expressed in
    ``target_pose`` instead of ``source_pose``. ``source_pose`` and
    ``target_pose`` are ``(position, orientation)`` world tuples with
    x/y/z/w quaternions.
    """
    if samples is None:
        samples = ()
    if not samples:
        return ()
    try:
        source_position = tuple(float(value) for value in
                                source_pose[0])
        source_orientation = _normalize(tuple(
            float(value) for value in source_pose[1]))
        target_position = tuple(float(value) for value in
                                target_pose[0])
        target_orientation = _normalize(tuple(
            float(value) for value in target_pose[1]))
    except (TypeError, ValueError):
        raise ValueError(
            "Rebase poses must be (position3, quaternion4) tuples "
            "of finite numbers")
    if (len(source_position) != 3 or len(target_position) != 3 or
            len(source_orientation) != 4 or len(target_orientation) != 4):
        raise ValueError(
            "Rebase poses must be (position3, quaternion4) tuples "
            "of finite numbers")
    if not all(math.isfinite(value) for value in
               source_position + target_position +
               source_orientation + target_orientation):
        raise ValueError("Rebase poses must contain finite numbers")
    source_matrix = transformations.quaternion_matrix(
        source_orientation)[:3, :3]
    target_matrix = transformations.quaternion_matrix(
        target_orientation)[:3, :3]

    def transpose_matrix(matrix):
        return [[float(matrix[column][row]) for column in range(3)]
                for row in range(3)]

    inverse_target = transpose_matrix(target_matrix)
    target_inverse = transformations.quaternion_inverse(target_orientation)

    def rotate(matrix, vector):
        return tuple(
            float(sum(matrix[row][column] * float(vector[column])
                      for column in range(3)))
            for row in range(3))

    rebased = []
    for index, sample in enumerate(samples):
        try:
            time_s = float(sample.time_s)
            position = tuple(float(value) for value in sample.position)
            orientation = _normalize(tuple(
                float(value) for value in sample.orientation))
            velocity = tuple(float(value) for value in sample.velocity)
        except (TypeError, ValueError):
            raise ValueError(
                "Sample {} is not a valid Cartesian sample".format(
                    index + 1))
        if (len(position) != 3 or len(velocity) != 3 or
                not math.isfinite(time_s) or
                not all(math.isfinite(value) for value in
                        position + velocity)):
            raise ValueError(
                "Sample {} must have finite time, position3 and "
                "velocity3".format(index + 1))
        world_position = tuple(
            source_position[i] + source_matrix[i, 0] * position[0] +
            source_matrix[i, 1] * position[1] +
            source_matrix[i, 2] * position[2] for i in range(3))
        world_orientation = _normalize(
            transformations.quaternion_multiply(
                source_orientation, orientation))
        world_velocity = rotate(source_matrix, velocity)
        new_position = rotate(
            inverse_target,
            tuple(world_position[i] - target_position[i]
                  for i in range(3)))
        new_orientation = _normalize(
            transformations.quaternion_multiply(
                target_inverse, world_orientation))
        new_velocity = rotate(inverse_target, world_velocity)
        rebased.append(CartesianSample(
            time_s, new_position, new_orientation, new_velocity))
    return tuple(rebased)


def build_preview(path, poses):
    """Return immutable playback keys for a frame or Cartesian path.

    Keys are ``(time_s, world_position, world_orientation,
    world_velocity_or_none)``. Raises ValueError with a user-visible reason
    when the path cannot be previewed.
    """
    if isinstance(path, CartesianPath):
        return _cartesian_preview(path, poses)
    if isinstance(path, FramePath):
        return _frame_preview(path, poses)
    raise ValueError("Unknown path type: {!r}".format(path))


def sample_preview(keys, elapsed_s):
    """Sample a key sequence at ``elapsed_s`` seconds."""
    if not keys:
        raise ValueError("No preview keys")
    first = keys[0]
    last = keys[-1]
    elapsed = float(elapsed_s)
    if elapsed <= first[0]:
        return first[1], first[2], first[3]
    if elapsed >= last[0]:
        return last[1], last[2], last[3]

    low = 0
    high = len(keys) - 1
    while high - low > 1:
        middle = (low + high) // 2
        if keys[middle][0] <= elapsed:
            low = middle
        else:
            high = middle
    start = keys[low]
    end = keys[high]
    span = end[0] - start[0]
    fraction = 0.0 if span <= 0.0 else (elapsed - start[0]) / span
    fraction = max(0.0, min(1.0, fraction))
    position = tuple(
        float(a + (b - a) * fraction)
        for a, b in zip(start[1], end[1]))
    orientation = tuple(float(value) for value in transformations.quaternion_slerp(
        start[2], end[2], fraction, shortestpath=True))
    if start[3] is None or end[3] is None:
        velocity = None
    else:
        velocity = tuple(
            float(a + (b - a) * fraction)
            for a, b in zip(start[3], end[3]))
    return position, orientation, velocity

# eof
