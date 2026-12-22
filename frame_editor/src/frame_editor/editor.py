#!/usr/bin/env python

import os
import sys

import time
import threading
from collections.abc import Mapping
import yaml

import rospy
import rosparam
import rospkg

from frame_editor.objects import *
from frame_editor.commands import *

from frame_editor.constructors_geometry import *
from frame_editor.constructors_std import *

from python_qt_binding import QtCore
from python_qt_binding.QtWidgets import QUndoStack

## Views
from frame_editor.interface import EditorClosed
from frame_editor.interface_interactive_marker import FrameEditor_InteractiveMarker
from frame_editor.interface_services import FrameEditor_Services
from frame_editor.interface_markers import FrameEditor_Markers
from frame_editor.interface_tf import FrameEditor_TF


## Isolated YAML loader: like yaml.SafeLoader, but without the rosparam
## !radians / !degrees constructors, which evaluate arbitrary expressions.
## A subclass never mutates the shared SafeLoader registries.
class _SafeFrameLoader(yaml.SafeLoader):

    _DANGEROUS_TAGS = ('!radians', '!degrees')

    def __init__(self, stream):
        super(_SafeFrameLoader, self).__init__(stream)
        self.yaml_constructors = {
            tag: constructor
            for tag, constructor in yaml.SafeLoader.yaml_constructors.items()
            if tag not in self._DANGEROUS_TAGS
        }
        self.yaml_implicit_resolvers = {
            prefix: [(tag, pattern) for tag, pattern in resolvers
                     if tag not in self._DANGEROUS_TAGS]
            for prefix, resolvers in yaml.SafeLoader.yaml_implicit_resolvers.items()
        }


class _OwnerRequest(object):

    __slots__ = ('operation', 'synchronous', 'event', 'result', 'exception',
                 'cancelled', 'done')

    def __init__(self, operation, synchronous):
        self.operation = operation
        self.synchronous = synchronous
        self.event = threading.Event() if synchronous else None
        self.result = None
        self.exception = None
        self.cancelled = False
        self.done = False


class FrameEditor(QtCore.QObject):

    file_path_changed = QtCore.Signal()
    topology_warning_changed = QtCore.Signal(str)
    _dispatch_requested = QtCore.Signal(object)

    def __init__(self, context=None):
        try:
            argv = context.argv()
        except AttributeError:
            argv = context if context is not None else []
        self.static = FrameEditor.parse_args_static(argv)
        Frame.init_tf(self.static)
        super(FrameEditor, self).__init__()

        self.frames = {}
        self.active_frame = None

        ## Undo/Redo
        self.observers = []
        self.undo_level = 0
        self.undo_elements = []
        self.undo_stack = QUndoStack()
        self.undo_stack.indexChanged.connect(self.undo_stack_changed)

        self.namespace = "frame_editor"
        self.full_file_path = None
        self.hz = 200
        self.filter_style = "hide"

        self._topology_last_snapshot = {}
        self._topology_warnings = []
        self._retired_owned_ids = set()

        ## Owner-thread dispatch
        self._owner_thread = threading.current_thread()
        self._dispatch_lock = threading.Lock()
        self._accepting_requests = True
        self._live_requests = set()
        self._shutdown_done = False
        self._dispatch_requested.connect(
            self._run_request, QtCore.Qt.QueuedConnection)


    def get_file_name(self):
        if self.full_file_path is None:
            return ""
        else:
            return os.path.basename(self.full_file_path)

    def get_full_file_path(self):
        if self.full_file_path is None:
            return ""
        else:
            return self.full_file_path

    ## Undo/Redo ##
    ##
    @QtCore.Slot(int)
    def undo_stack_changed(self, idx):
        '''Updates all observers, whenever a command has been undone/redone'''
        level = self.undo_level
        elements = self.undo_elements
        self.undo_level = 0
        self.undo_elements = []
        self.update_obsevers(level, elements)

    def add_undo_level(self, level, elements=None):
        '''Used by commands to add a level for updating'''
        self.undo_level = self.undo_level | level
        if elements:
            self.undo_elements.extend(elements)

    def command(self, command):
        '''Push a command to the stack'''
        self.undo_stack.push(command)

    def call_on_owner(self, operation):
        if threading.current_thread() is self._owner_thread:
            with self._dispatch_lock:
                if not self._accepting_requests:
                    raise EditorClosed("frame editor is shutting down")
            return operation()

        request = _OwnerRequest(operation, True)
        with self._dispatch_lock:
            if not self._accepting_requests:
                raise EditorClosed("frame editor is shutting down")
            self._live_requests.add(request)
        self._dispatch_requested.emit(request)
        request.event.wait()
        with self._dispatch_lock:
            self._live_requests.discard(request)
        if request.exception is not None:
            raise request.exception
        return request.result

    def post_to_owner(self, operation):
        if threading.current_thread() is self._owner_thread:
            with self._dispatch_lock:
                if not self._accepting_requests:
                    return
            try:
                operation()
            except Exception as e:
                rospy.logerr("Frame editor feedback error: {}".format(e))
            return

        request = _OwnerRequest(operation, False)
        with self._dispatch_lock:
            if not self._accepting_requests:
                return
            self._live_requests.add(request)
        self._dispatch_requested.emit(request)

    @QtCore.Slot(object)
    def _run_request(self, request):
        with self._dispatch_lock:
            if request.cancelled or not self._accepting_requests:
                if not request.done:
                    request.cancelled = True
                    if request.synchronous:
                        request.exception = EditorClosed(
                            "frame editor is shutting down")
                    request.done = True
                self._live_requests.discard(request)
                if request.synchronous:
                    request.event.set()
                return

        try:
            request.result = request.operation()
        except Exception as e:
            request.exception = e
            if not request.synchronous:
                rospy.logerr("Frame editor feedback error: {}".format(e))
        finally:
            with self._dispatch_lock:
                request.done = True
                self._live_requests.discard(request)
            if request.synchronous:
                request.event.set()

    def stop_accepting_requests(self):
        with self._dispatch_lock:
            if not self._accepting_requests:
                return
            self._accepting_requests = False
            for request in list(self._live_requests):
                if not request.done:
                    request.cancelled = True
                    if request.synchronous:
                        request.exception = EditorClosed(
                            "frame editor is shutting down")
                    request.done = True
                    if request.event is not None:
                        request.event.set()
            self._live_requests.clear()

    def select_frame(self, name):
        '''Updates the selected frame and notifies observers without a stack entry.'''
        if name is None:
            frame = None
        else:
            frame = self.frames.get(name)
            if frame is None:
                raise KeyError(name)
        if frame is self.active_frame:
            return
        self.active_frame = frame
        self.update_obsevers(2, [])

    def update_obsevers(self, level, elements=None):
        '''Updates all registered observers.'''
        if elements is None:
            elements = []
        self._check_topology()
        for observer in list(self.observers):
            observer.update(self, level, elements)

    def _check_topology(self):
        owned = {name: frame.parent for name, frame in self.frames.items()}
        if owned == self._topology_last_snapshot:
            return

        previous_owned = self._topology_last_snapshot
        self._topology_last_snapshot = dict(owned)

        for name in previous_owned:
            if name not in owned:
                self._retired_owned_ids.add(name)
        for name in list(self._retired_owned_ids):
            if name in owned:
                self._retired_owned_ids.discard(name)

        tf = self.tf_dict()
        for name in list(self._retired_owned_ids):
            entry = tf.get(name)
            if isinstance(entry, dict) and entry.get("broadcaster") != rospy.get_name():
                self._retired_owned_ids.discard(name)

        excluded = set(owned) | self._retired_owned_ids
        external_parents = {}
        external_known = set()
        for child, entry in tf.items():
            if not isinstance(child, str) or child in excluded:
                continue
            if not isinstance(entry, dict):
                continue
            parent = entry.get("parent")
            if isinstance(parent, str) and parent:
                external_parents[child] = parent
                external_known.add(child)
                if parent not in self._retired_owned_ids:
                    external_known.add(parent)
            else:
                external_known.add(child)

        combined = dict(external_parents)
        combined.update(owned)
        known = set(owned) | {"world"} | (external_known - self._retired_owned_ids)

        warnings = []

        seen_cycles = set()
        for start in sorted(owned):
            path = []
            indices = {}
            node = start
            while isinstance(node, str) and node in combined and node not in indices:
                indices[node] = len(path)
                path.append(node)
                node = combined[node]
            if isinstance(node, str) and node in indices:
                cycle = path[indices[node]:]
                if any(name in owned for name in cycle):
                    min_id = min(cycle)
                    idx = cycle.index(min_id)
                    canonical = tuple(cycle[idx:] + cycle[:idx])
                    if canonical not in seen_cycles:
                        seen_cycles.add(canonical)
                        warnings.append(
                            "TF cycle: " + " -> ".join(list(canonical) + [canonical[0]]))

        for child in sorted(owned):
            parent = owned[child]
            if parent in known:
                continue
            warnings.append(
                "TF parent '{}' is unavailable for '{}'".format(parent, child))

        warnings = sorted(set(warnings))

        previous_warnings = set(self._topology_warnings)
        for warning in warnings:
            if warning not in previous_warnings:
                rospy.logwarn(warning)
        self._topology_warnings = warnings
        self.topology_warning_changed.emit("\n".join(warnings))

    @staticmethod
    def tf_dict():
        y = Frame.tf_buffer.all_frames_as_yaml()
        try:
            d = yaml.load(y, Loader=yaml.BaseLoader)
        except yaml.YAMLError:
            rospy.logwarn('Got invalid yaml from tf2: '+str(y))
            return {}
        if isinstance(d, dict):
            return d
        else:
            rospy.logwarn('Got invalid yaml from tf2: '+str(y))
            return {}

    @staticmethod
    def frame_is_temporary(frame_id):
        return str(frame_id).startswith('_')

    @staticmethod
    def all_frame_ids(include_temp=True):
        ids = []
        for child, entry in FrameEditor.tf_dict().items():
            parent = entry.get('parent') if isinstance(entry, dict) else None
            for frame_id in (child, parent):
                if not isinstance(frame_id, str) or frame_id == "":
                    continue
                if FrameEditor.frame_is_temporary(frame_id) and not include_temp:
                    continue
                if frame_id not in ids:
                    ids.append(frame_id)
        return ids

    def all_editor_frame_ids(self, include_temp=True):
        return [str(f) for f in self.frames.keys() if
                not FrameEditor.frame_is_temporary(f) or include_temp]

    def iter_frames(self, include_temp=True):
        for f in self.frames.values():
            if not self.frame_is_temporary(f.name) or include_temp:
                yield f


    ## PRINT ##
    ##
    def print_all(self):
        rospy.loginfo("> Printing all frames")

        for frame in self.frames.values():
            frame.print_all()


    ## FILE I/O ##
    ##
    @staticmethod
    def _number(mapping, key, label):
        if not isinstance(mapping, Mapping) or key not in mapping:
            raise ValueError("missing {}".format(label))
        value = mapping[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("{} must be a number".format(label))
        return float(value)

    @classmethod
    def decode_frames(cls, data):
        if not isinstance(data, Mapping):
            raise ValueError("Expected a 'frames' mapping")
        if "frames" not in data or not isinstance(data["frames"], Mapping):
            raise ValueError("Expected a 'frames' mapping")

        frames = {}
        for name, record in data["frames"].items():
            try:
                if not isinstance(name, str) or name == "":
                    raise ValueError("frame name must be a non-empty string")
                if not isinstance(record, Mapping):
                    raise ValueError("expected a mapping")
                parent = record.get("parent")
                if not isinstance(parent, str) or parent == "":
                    raise ValueError("parent must be a non-empty string")
                position_record = record.get("position")
                orientation_record = record.get("orientation")
                if not isinstance(position_record, Mapping):
                    raise ValueError("position must be a mapping with x, y, z")
                if not isinstance(orientation_record, Mapping):
                    raise ValueError("orientation must be a mapping with x, y, z, w")
                position = (
                    cls._number(position_record, "x", "position.x"),
                    cls._number(position_record, "y", "position.y"),
                    cls._number(position_record, "z", "position.z"),
                )
                orientation = (
                    cls._number(orientation_record, "x", "orientation.x"),
                    cls._number(orientation_record, "y", "orientation.y"),
                    cls._number(orientation_record, "z", "orientation.z"),
                    cls._number(orientation_record, "w", "orientation.w"),
                )

                style = record.get("style", "none")
                if not isinstance(style, str) or style not in ("plane", "cube", "sphere", "axis", "mesh"):
                    style = "none"

                group = record.get("group", "")
                if group is None:
                    group = ""
                if not isinstance(group, str):
                    raise ValueError("group must be a string")

                if style == "none":
                    frame = Frame(name, position, orientation, parent, group=group)
                else:
                    data_record = record.get("data")
                    if not isinstance(data_record, Mapping):
                        raise ValueError("data must be a mapping for style '{}'".format(style))

                    color = (0.0, 0.5, 0.5, 0.75)
                    if "color" in data_record:
                        raw_color = data_record["color"]
                        if (not isinstance(raw_color, (list, tuple)) or len(raw_color) != 4 or
                                any(isinstance(c, bool) or not isinstance(c, (int, float)) for c in raw_color)):
                            raise ValueError("data.color must be four numbers")
                        color = tuple(float(c) for c in raw_color)

                    if style == "plane":
                        frame = Object_Plane(
                            name, position, orientation, parent,
                            cls._number(data_record, "length", "data.length"),
                            cls._number(data_record, "width", "data.width"),
                            group=group)
                    elif style == "cube":
                        frame = Object_Cube(
                            name, position, orientation, parent,
                            cls._number(data_record, "length", "data.length"),
                            cls._number(data_record, "width", "data.width"),
                            cls._number(data_record, "height", "data.height"),
                            group=group)
                    elif style == "sphere":
                        frame = Object_Sphere(
                            name, position, orientation, parent,
                            cls._number(data_record, "diameter", "data.diameter"),
                            group=group)
                    elif style == "axis":
                        frame = Object_Axis(
                            name, position, orientation, parent,
                            cls._number(data_record, "length", "data.length"),
                            cls._number(data_record, "width", "data.width"),
                            group=group)
                    else:
                        mesh_path = data_record.get("path")
                        if not isinstance(mesh_path, str):
                            raise ValueError("data.path must be a string")
                        package = data_record.get("package", "")
                        if package is None:
                            package = ""
                        if not isinstance(package, str):
                            raise ValueError("data.package must be a string")
                        scale = cls._number(data_record, "scale", "data.scale")
                        frame = Object_Mesh(
                            name, position, orientation, parent, package, mesh_path, scale,
                            group=group)
                    frame.set_color(color)
            except Exception as e:
                raise ValueError("Invalid frame '{}': {}".format(name, e))
            frames[name] = frame
        return frames

    def _prepare_apply(self, incoming, replace):
        if replace:
            return dict(incoming), None
        merged = dict(self.frames)
        merged.update(incoming)
        active = self.active_frame
        if active is not None:
            name = active.name
            if name in incoming:
                active = incoming[name]
            elif name in merged:
                active = merged[name]
            else:
                active = None
        return merged, active

    @staticmethod
    def load_first_yaml_document(file_name):
        """Read the first YAML document of a project file.

        Uses the isolated _SafeFrameLoader so rosparam-style !radians /
        !degrees payloads are never evaluated. Explicit unknown tags (including
        !radians, !degrees and any !!python/... tag) raise yaml.ConstructorError.
        Returns the first document, or None if the file has no documents.
        """
        with open(file_name, 'r', encoding='utf-8') as stream:
            documents = yaml.load_all(stream, Loader=_SafeFrameLoader)
            for document in documents:
                return document
            return None

    def load_file(self, file_name, replace=False):
        if file_name:
            rospy.loginfo("> Loading file")
            data = self.load_first_yaml_document(file_name)
            incoming = self.decode_frames(data)
            retained = (not replace) and any(
                (not self.frame_is_temporary(frame.name)) and frame.name not in incoming
                for frame in self.frames.values())
            merged, active = self._prepare_apply(incoming, replace)
            new_path = file_name
        else:
            incoming = {}
            merged, active = {}, None
            retained = False
            new_path = None

        self.undo_stack.push(Command_ApplyFrames(self, merged, active))
        self.undo_stack.clear()
        self.full_file_path = new_path
        if retained:
            self.undo_stack.resetClean()
        else:
            self.undo_stack.setClean()
        self.file_path_changed.emit()
        return True

    def load_params(self, namespace):
        if not rosparam.list_params(namespace):
            rospy.logwarn("> No data to load")
        else:
            data = rosparam.get_param(namespace)
            self.load_data(data)

    def load_data(self, data, replace=False):
        incoming = self.decode_frames(data)
        merged, active = self._prepare_apply(incoming, replace)
        self.undo_stack.push(Command_ApplyFrames(self, merged, active))
        return True

    def save_file(self, filename):
        if not filename:
            filename = self.full_file_path
        if not filename:
            raise ValueError("No YAML filename specified")

        ## Data
        data = {}
        frames = {}

        for frame in self.iter_frames(include_temp=False):
            t = {}
            t["x"] = float(frame.position[0])
            t["y"] = float(frame.position[1])
            t["z"] = float(frame.position[2])

            o = {}
            o["x"] = float(frame.orientation[0])
            o["y"] = float(frame.orientation[1])
            o["z"] = float(frame.orientation[2])
            o["w"] = float(frame.orientation[3])

            f = {}
            f["parent"] = frame.parent
            f["position"] = t
            f["orientation"] = o

            f["style"] = frame.style
            f["group"] = frame.group

            if frame.style == "plane":
                f["data"] = { "length": frame.length, "width":frame.width, "color": frame.color }

            elif frame.style == "cube":
                f["data"] = { "length": frame.length, "width": frame.width, "height": frame.height , "color": frame.color}

            elif frame.style == "sphere":
                f["data"] = { "diameter": frame.diameter, "color": frame.color }

            elif frame.style == "axis":
                f["data"] = { "length": frame.length, "width": frame.width, "color": frame.color }

            elif frame.style == "mesh":
                f["data"] = { "package" : frame.package, "path" : frame.path, "scale" : frame.scale, "color": frame.color }

            frames[frame.name] = f

        data["frames"] = frames

        ## To parameter server
        rospy.set_param(self.namespace, data)

        ## Dump param to file
        rospy.loginfo("Saving to file {}".format(filename))
        rosparam.dump_params(filename, self.namespace)
        rospy.loginfo("Saving done")

        self.full_file_path = filename
        self.undo_stack.setClean()
        self.file_path_changed.emit()
        return True

    def run(self):
        rospy.loginfo("> Going for some spins")
        rate = rospy.Rate(self.hz)
        while not rospy.is_shutdown():
            self.broadcast()
            rate.sleep()

    def broadcast(self):
        for observer in list(self.observers):
            observer.broadcast(self)

    @staticmethod
    def parse_args_static(argv):
        from argparse import ArgumentParser
        parser = ArgumentParser()
        parser.add_argument("-s", "--static", action="store_true", help="Use static tf broadcaster")
        args, unknowns = parser.parse_known_args(argv)
        return args.static

    def parse_args(self, argv):
        ## Args ##
        ##
        # Process standalone plugin command-line arguments
        from argparse import ArgumentParser
        parser = ArgumentParser()
        parser.add_argument("-l", "--load", action="append",
                      dest="file",
                      help="Load a file at startup. [rospack filepath/file]")
        parser.add_argument(
            "--filter_style",
            type=str,
            choices=["grey", "hide"],
            help="Choose the filter style: 'grey' or 'hide' (default: 'hide')",
            default="hide",
        )
        parser.add_argument("-r", "--rate", type=int, help="Rate for broadcasting. Does not involve tf frames. Only effective for non-static broadcaster.")
        parser.add_argument("-s", "--static", action="store_true", help="Use static tf broadcaster")

        args, unknowns = parser.parse_known_args(argv)
        rospy.loginfo('arguments: {}'.format(args))
        unknowns = [u for u in unknowns if not u.startswith('__')]
        if unknowns:
            rospy.logwarn('unknown parameters found: {}'.format(unknowns))

        self.static = args.static

        if args.rate is not None:
            if args.rate <= 0:
                raise ValueError("Rate must be positive")
            self.hz = args.rate
        else:
            self.hz = 100

        if args.filter_style:
            self.filter_style = args.filter_style

        ## Load file ##
        if args.file:
            arg_path = args.file[0].split()
            if len(arg_path) == 1:
                filename = arg_path[0]
                rospy.loginfo("Loading {}".format(filename))
                try:
                    success = self.load_file(str(filename))
                except Exception as e:
                    rospy.logerr("ERROR LOADING FILE: {}".format(e))
                    success = False
            elif len(arg_path) == 2:
                rospack = rospkg.RosPack()
                filename = os.path.join(rospack.get_path(arg_path[0]), arg_path[1])
                rospy.loginfo("Loading {}".format(filename))
                try:
                    success = self.load_file(str(filename))
                except Exception as e:
                    rospy.logerr("ERROR LOADING FILE: {}".format(e))
                    success = False
            else:
                rospy.logwarn("Load argument not understood! --load {}".format(arg_path))
                rospy.logwarn("Please use --load 'myRosPackage pathInMyPackage/myYaml.yaml'")
                rospy.logwarn("or use --load 'fullPathToMyYaml.yaml'")
                success = None

            if success:
                return filename
            elif success == False:
                rospy.logerr("ERROR LOADING FILE")
            return ''

    def init_views(self):
        try:
            ## Views
            self.services = FrameEditor_Services(self)
            self.interface_markers = FrameEditor_Markers(self)
            self.interface_markers.publish_current()
            self.interactive = FrameEditor_InteractiveMarker(self)
            self.interface_tf = FrameEditor_TF(self)

            self._marker_timer = QtCore.QTimer(self)
            self._marker_timer.setInterval(2000)
            self._marker_timer.timeout.connect(self._publish_markers)

            self.interface_tf.start(self.hz)
            self._marker_timer.start()
        except Exception:
            self.shutdown()
            raise

    def _publish_markers(self):
        markers = getattr(self, 'interface_markers', None)
        if markers is not None:
            markers.publish_current()

    def shutdown(self):
        if self._shutdown_done:
            return
        self._shutdown_done = True

        self.stop_accepting_requests()

        services = getattr(self, 'services', None)
        if services is not None:
            try:
                services.close()
            except Exception as e:
                rospy.logerr("Frame editor service shutdown error: {}".format(e))

        timer = getattr(self, '_marker_timer', None)
        if timer is not None:
            try:
                timer.stop()
            except Exception:
                pass

        interface_tf = getattr(self, 'interface_tf', None)
        if interface_tf is not None:
            try:
                interface_tf.close()
            except Exception as e:
                rospy.logerr("Frame editor TF shutdown error: {}".format(e))

        interactive = getattr(self, 'interactive', None)
        if interactive is not None:
            try:
                interactive.close()
            except Exception as e:
                rospy.logerr("Frame editor interactive marker shutdown error: {}".format(e))

        markers = getattr(self, 'interface_markers', None)
        if markers is not None:
            try:
                markers.close()
            except Exception as e:
                rospy.logerr("Frame editor marker shutdown error: {}".format(e))

        try:
            self.undo_stack.indexChanged.disconnect(self.undo_stack_changed)
        except (TypeError, RuntimeError):
            pass
        self.observers = []

if __name__ == "__main__":

    rospy.init_node('frame_editor')
    app = QtCore.QCoreApplication([sys.argv[0]])

    editor = FrameEditor(sys.argv[1:])

    def _queue_quit():
        QtCore.QMetaObject.invokeMethod(
            app, "quit", QtCore.Qt.QueuedConnection)

    rospy.on_shutdown(_queue_quit)
    app.aboutToQuit.connect(editor.shutdown)

    try:
        editor.parse_args(sys.argv[1:])
        editor.init_views()

        rospy.loginfo("Frame editor ready!")
        app.exec_()
    finally:
        editor.shutdown()

# eof
