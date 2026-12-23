#!/usr/bin/env python

import math
import os
import tempfile
from collections.abc import Mapping
from dataclasses import dataclass

import yaml

from frame_editor.safe_yaml import SafeFrameLoader


@dataclass(frozen=True)
class FramePath(object):
    name: str
    waypoints: tuple
    duration_s: float

    @property
    def kind(self):
        return "frames"


@dataclass(frozen=True)
class CartesianSample(object):
    time_s: float
    position: tuple
    orientation: tuple
    velocity: tuple


@dataclass(frozen=True)
class CartesianPath(object):
    name: str
    reference_frame: str
    samples: tuple

    @property
    def kind(self):
        return "cartesian"


class _DuplicateCheckingLoader(SafeFrameLoader):
    """Path-only loader that rejects duplicate mapping keys."""

    def construct_mapping(self, node, deep=False):
        if isinstance(node, yaml.MappingNode):
            self.flatten_mapping(node)
            seen = set()
            for key_node, _ in node.value:
                key = self.construct_object(key_node, deep=True)
                try:
                    duplicate = key in seen
                except TypeError:
                    continue
                if duplicate:
                    raise yaml.constructor.ConstructorError(
                        "while constructing a mapping", node.start_mark,
                        "found duplicate key {!r}".format(key),
                        key_node.start_mark)
                seen.add(key)
        return yaml.constructor.BaseConstructor.construct_mapping(
            self, node, deep=deep)


def _exact_fields(mapping, expected, label):
    actual = set(mapping.keys())
    expected = set(expected)
    missing = sorted(str(key) for key in expected - actual)
    if missing:
        raise ValueError("{}: missing field(s): {}".format(
            label, ", ".join(missing)))
    extra = sorted(str(key) for key in actual - expected)
    if extra:
        raise ValueError("{}: unexpected field(s): {}".format(
            label, ", ".join(extra)))


def _number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("{} must be a number".format(label))
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("{} must be finite".format(label))
    return number


def _vector(value, length, label):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise ValueError("{} must be {} numbers".format(label, length))
    return tuple(_number(component, "{}[{}]".format(label, index))
                 for index, component in enumerate(value))


def _quaternion(value, label):
    components = _vector(value, 4, label)
    norm = math.sqrt(sum(component * component for component in components))
    if norm == 0.0:
        raise ValueError("{} must not be zero".format(label))
    return tuple(component / norm for component in components)


def _tf_name(value, label):
    if not isinstance(value, str) or value == "":
        raise ValueError("{} must be a non-empty string".format(label))
    if any(character.isspace() for character in value):
        raise ValueError("{} must not contain whitespace".format(label))
    return value


def valid_tf_name(value):
    try:
        _tf_name(value, "frame name")
        return True
    except ValueError:
        return False


def _display_name(value, label):
    if not isinstance(value, str):
        raise ValueError("{} must be a string".format(label))
    name = value.strip()
    if name == "":
        raise ValueError("{} must not be empty".format(label))
    return name


def _decode_frame_path(entry, label):
    _exact_fields(
        entry, ("name", "kind", "duration_s", "waypoints"), label)
    name = _display_name(entry["name"], label + " name")
    label = "path '{}'".format(name)
    duration = _number(entry["duration_s"], label + " duration_s")
    if duration <= 0.0:
        raise ValueError("{} duration_s must be positive".format(label))
    raw_waypoints = entry["waypoints"]
    if not isinstance(raw_waypoints, (list, tuple)):
        raise ValueError("{} waypoints must be a list".format(label))
    waypoints = tuple(
        _tf_name(waypoint, "{} waypoint {}".format(label, index + 1))
        for index, waypoint in enumerate(raw_waypoints))
    return FramePath(name, waypoints, duration)


def _decode_cartesian_path(entry, label):
    _exact_fields(
        entry, ("name", "kind", "reference_frame", "samples"), label)
    name = _display_name(entry["name"], label + " name")
    label = "path '{}'".format(name)
    reference = _tf_name(entry["reference_frame"],
                         label + " reference_frame")
    raw_samples = entry["samples"]
    if not isinstance(raw_samples, (list, tuple)):
        raise ValueError("{} samples must be a list".format(label))
    samples = []
    previous_time = None
    for index, sample in enumerate(raw_samples):
        sample_label = "{} sample {}".format(label, index + 1)
        if not isinstance(sample, Mapping):
            raise ValueError("{} must be a mapping".format(sample_label))
        _exact_fields(
            sample, ("time_s", "position", "orientation", "velocity"),
            sample_label)
        time_s = _number(sample["time_s"], sample_label + " time_s")
        if time_s < 0.0:
            raise ValueError(
                "{} time_s must be nonnegative".format(sample_label))
        if previous_time is not None and time_s <= previous_time:
            raise ValueError(
                "{} time_s must be strictly increasing ({} follows {})".format(
                    sample_label, time_s, previous_time))
        previous_time = time_s
        position = _vector(
            sample["position"], 3, sample_label + " position")
        orientation = _quaternion(
            sample["orientation"], sample_label + " orientation")
        velocity = _vector(
            sample["velocity"], 3, sample_label + " velocity")
        samples.append(CartesianSample(
            time_s, position, orientation, velocity))
    return CartesianPath(name, reference, tuple(samples))


def decode_paths(data):
    """Validate decoded YAML data and return a tuple of path records."""
    if not isinstance(data, Mapping):
        raise ValueError("Expected a mapping with 'version' and 'paths'")
    _exact_fields(data, ("version", "paths"), "paths document")
    version = data["version"]
    if isinstance(version, bool) or not isinstance(version, int) or version != 1:
        raise ValueError("version must be the integer 1")
    raw_paths = data["paths"]
    if not isinstance(raw_paths, (list, tuple)):
        raise ValueError("paths must be a list")
    paths = []
    names = set()
    for index, entry in enumerate(raw_paths):
        base_label = "path {}".format(index + 1)
        if not isinstance(entry, Mapping):
            raise ValueError("{} must be a mapping".format(base_label))
        if "kind" not in entry:
            raise ValueError("{}: missing field(s): kind".format(base_label))
        kind = entry["kind"]
        if kind == "frames":
            path = _decode_frame_path(entry, base_label)
        elif kind == "cartesian":
            path = _decode_cartesian_path(entry, base_label)
        else:
            raise ValueError(
                "{} kind must be 'frames' or 'cartesian'".format(base_label))
        if path.name in names:
            raise ValueError(
                "duplicate path name '{}'".format(path.name))
        names.add(path.name)
        paths.append(path)
    return tuple(paths)


def _serialize(paths):
    entries = []
    for path in paths:
        if isinstance(path, CartesianPath):
            samples = []
            for sample in path.samples:
                samples.append({
                    "time_s": float(sample.time_s),
                    "position": [float(value) for value in sample.position],
                    "orientation": [
                        float(value) for value in sample.orientation],
                    "velocity": [float(value) for value in sample.velocity],
                })
            entries.append({
                "name": path.name,
                "kind": "cartesian",
                "reference_frame": path.reference_frame,
                "samples": samples,
            })
        elif isinstance(path, FramePath):
            entries.append({
                "name": path.name,
                "kind": "frames",
                "duration_s": float(path.duration_s),
                "waypoints": list(path.waypoints),
            })
        else:
            raise ValueError("Unknown path record: {!r}".format(path))
    return {"version": 1, "paths": entries}


def encode_paths(paths):
    """Validate path records and return plain YAML-serializable data."""
    raw = _serialize(paths)
    normalized = decode_paths(raw)
    return _serialize(normalized)


def read_paths(filename):
    with open(filename, 'r', encoding='utf-8') as stream:
        try:
            documents = list(yaml.load_all(
                stream, Loader=_DuplicateCheckingLoader))
        except yaml.YAMLError as error:
            raise ValueError("Invalid paths YAML: {}".format(error))
    if len(documents) == 0:
        raise ValueError("Empty paths file")
    if len(documents) > 1:
        raise ValueError("Expected exactly one YAML document")
    if documents[0] is None:
        raise ValueError("Empty paths file")
    return decode_paths(documents[0])


def write_paths(filename, paths):
    data = encode_paths(paths)
    text = yaml.safe_dump(data, sort_keys=False, default_flow_style=False)
    directory = os.path.dirname(os.path.abspath(filename)) or "."
    descriptor, temporary = tempfile.mkstemp(
        prefix=".frame-editor-paths-", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, filename)
    except Exception:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise

# eof
