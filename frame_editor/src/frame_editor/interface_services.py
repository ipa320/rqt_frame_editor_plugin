#!/usr/bin/env python

import os

import rospy
import tf2_ros

from frame_editor.objects import *
from frame_editor.commands import *
from frame_editor.interface import Interface, EditorClosed

from frame_editor.constructors_geometry import *
from frame_editor.constructors_std import *

from frame_editor.srv import *


class FrameEditor_Services(Interface):

    def __init__(self, frame_editor):

        self.editor = frame_editor
        self.services = []

        registrations = [
            ("~align_frame", AlignFrame, self.callback_align_frame),
            ("~edit_frame", EditFrame, self.callback_edit_frame),
            ("~get_frame", GetFrame, self.callback_get_frame),
            ("~get_frame_names", GetFrameNames, self.callback_get_frame_names),
            ("~remove_frame", RemoveFrame, self.callback_remove_frame),
            ("~set_frame", SetFrame, self.callback_set_frame),
            ("~set_parent", SetParentFrame, self.callback_set_parent_frame),
            ("~copy_frame", CopyFrame, self.callback_copy_frame),
            ("~rename_frame", RenameFrame, self.callback_rename_frame),
            ("~load_yaml", LoadYaml, self.callback_load_yaml),
            ("~save_yaml", SaveYaml, self.callback_save_yaml),
            ("~send_path", SendPath, self.callback_send_path),
        ]

        try:
            for service_name, service_type, callback in registrations:
                handle = rospy.Service(
                    service_name, service_type, self._make_handler(callback))
                self.services.append(handle)
        except Exception:
            self.close()
            raise

    def _make_handler(self, callback):
        def handler(request):
            try:
                return self.editor.call_on_owner(
                    lambda: callback(request))
            except EditorClosed as e:
                raise rospy.ServiceException(str(e))
        return handler

    def close(self):
        services = self.services
        self.services = []
        for handle in services:
            try:
                handle.shutdown("frame editor closed")
            except Exception:
                pass

    def callback_send_path(self, request):
        rospy.loginfo("> Request to send path '{}'".format(request.name))
        response = SendPathResponse()
        response.success = False
        response.message = ""
        response.name = ""
        response.kind = ""
        response.topic = ""
        panel = getattr(self.editor, 'paths_panel', None)
        if panel is None:
            response.message = "Paths panel is not available"
        else:
            try:
                result = panel.send_path(request.name)
            except Exception as error:
                result = (False, "Exception: {}".format(error))
            if isinstance(result, dict):
                response.success = bool(result.get('success', False))
                response.message = str(result.get('message', ''))
                response.name = str(result.get('name', ''))
                response.kind = str(result.get('kind', ''))
                response.topic = str(result.get('topic', ''))
            elif isinstance(result, tuple) and len(result) == 2:
                response.success = bool(result[0])
                response.message = str(result[1])
            else:
                response.message = "Unexpected send_path result"
        if response.success:
            rospy.loginfo(
                "> Sent path '{}' on {}".format(
                    response.name, response.topic))
        else:
            rospy.logerr(" Error: {}".format(response.message))
        return response

    def callback_align_frame(self, request):
        rospy.loginfo("> Request to align frame {} with frame {} mode {}".format(request.name, request.source_name, request.mode))

        response = AlignFrameResponse()
        response.error_code = 0

        if request.name == "":
            rospy.logerr(" Error: No name given")
            response.error_code = 1

        elif request.source_name == "":
            rospy.logerr(" Error: No source name given")
            response.error_code = 3

        elif request.name not in self.editor.frames:
            rospy.logerr(" Error: Frame not found: {}".format(request.name))
            response.error_code = 2

        else:
            frame = self.editor.frames[request.name]

            m = request.mode
            mode = []
            if m & 1: mode.append("x")
            if m & 2: mode.append("y")
            if m & 4: mode.append("z")
            if m & 8: mode.append("a")
            if m & 16: mode.append("b")
            if m & 32: mode.append("c")

            try:
                command = Command_AlignElement(
                    self.editor, frame, request.source_name, mode)
            except Exception as e:
                rospy.logerr(" Error: Cannot align frame: {}".format(e))
                response.error_code = 9
                return response
            self.editor.command(command)

        return response


    def callback_edit_frame(self, request):
        rospy.loginfo("> Request to edit frame {}".format(request.name))

        response = EditFrameResponse()
        response.error_code = 0

        if request.name == "":
            ## Reset
            self.editor.select_frame(None)

        elif request.name not in self.editor.frames:
            rospy.logerr(" Error: Frame not found: {}".format(request.name))
            response.error_code = 2

        else:
            ## Set
            self.editor.select_frame(request.name)

        return response


    def callback_get_frame(self, request):
        rospy.loginfo("> Request to get frame {}".format(request.name))

        response = GetFrameResponse()
        response.error_code = 0

        if request.name == "":
            rospy.logerr(" Error: No name given")
            response.error_code = 1

        elif request.name not in self.editor.frames:
            rospy.logerr(" Error: Frame not found: {}".format(request.name))
            response.error_code = 2

        else:
            f = self.editor.frames[request.name]
            f.print_all()
            response.name = f.name
            response.parent = f.parent
            response.pose = ToPose(f.position, f.orientation)

        return response


    def callback_get_frame_names(self, request):
        rospy.loginfo("> Request to get frame names")

        response = GetFrameNamesResponse()
        response.error_code = 0

        for frame in self.editor.frames.values():
            response.names.append(frame.name)

        return response


    def callback_remove_frame(self, request):
        rospy.loginfo("> Request to remove frame {}".format(request.name))

        response = RemoveFrameResponse()
        response.error_code = 0

        if request.name == "":
            rospy.logerr(" Error: No name given")
            response.error_code = 1

        elif request.name not in self.editor.frames:
            rospy.logerr(" Error: Frame not found: {}".format(request.name))
            response.error_code = 2

        else:
            self.editor.command(Command_RemoveElement(self.editor, self.editor.frames[request.name]))

        return response


    def callback_set_frame(self, request):
        rospy.loginfo("> Request to set (or add) frame {} {}".format(request.name, request.parent))

        response = SetFrameResponse()

        if request.name == "":
            rospy.logerr(" Error: No name given")
            response.error_code = 1
            return response

        position = FromPoint(request.pose.position)
        orientation = FromQuaternion(request.pose.orientation)

        if request.name in self.editor.frames:
            frame = self.editor.frames[request.name]
            parent = request.parent if request.parent != "" else frame.parent
            self.editor.command(
                Command_SetFrame(self.editor, frame, position, orientation, parent))
        else:
            if request.parent == "":
                rospy.logerr("Error: No parent given and frame previously not existing")
                response.error_code = 2
                return response
            f = Frame(request.name, position, orientation, request.parent)
            self.editor.command(Command_AddElement(self.editor, f))

        response.error_code = 0
        return response


    def callback_set_parent_frame(self, request):
        rospy.loginfo("> Request to set parent_frame {} {}".format(request.name, request.parent))

        response = SetParentFrameResponse()
        response.error_code = 0

        if request.name == "":
            rospy.logerr(" Error: No frame_name given")
            response.error_code = 1

        elif request.parent == "":
            rospy.logerr(" Error: No parent_name given")
            response.error_code = 2

        elif request.name not in self.editor.frames:
            rospy.logerr(" Error: Frame not found: {}".format(request.name))
            response.error_code = 3

        else:
            f = self.editor.frames[request.name]
            try:
                command = Command_SetParent(self.editor, f, request.parent, request.keep_absolute)
            except Exception as e:
                rospy.logerr(" Error: Cannot set parent: {}".format(e))
                response.error_code = 9
                return response
            self.editor.command(command)

        return response

    def callback_load_yaml(self, request):
        rospy.loginfo("> Request to load yaml file:'{}'".format(request.filename))

        response = LoadYamlResponse()
        try:
            self.editor.load_file(os.path.expanduser(request.filename))
            response.success = True
            response.message = "file loaded"
        except Exception as e:
            response.success = False
            response.message = "Exception: {}".format(str(e))

        return response

    def callback_save_yaml(self, request):
        rospy.loginfo("> Request to save yaml file to:'{}'".format(request.filename))

        response = SaveYamlResponse()
        try:
            self.editor.save_file(os.path.expanduser(request.filename))
            response.success = True
            response.message = "file saved"
        except Exception as e:
            response.success = False
            response.message = "Exception: {}".format(str(e))

        return response

    def callback_copy_frame(self, request):
        rospy.loginfo("> Request to copy frame '{}' with new name '{}' and new parent name '{}'".format(request.source_name, request.name, request.parent))

        response = CopyFrameResponse()
        response.error_code = 0

        if request.name == "":
            rospy.logerr(" Error: No name given")
            response.error_code = 1
            return response

        if request.source_name == "":
            rospy.logerr(" Error: No source name given")
            response.error_code = 3
            return response

        destination = self.editor.frames.get(request.name)
        source = self.editor.frames.get(request.source_name)

        if request.parent != "":
            parent_name = request.parent
        elif destination is not None:
            parent_name = destination.parent
        elif source is not None:
            parent_name = source.parent
        else:
            rospy.logerr(" Error: No parent name given")
            response.error_code = 3
            return response

        try:
            if source is not None and parent_name == source.parent:
                position = source.position
                orientation = source.orientation
            else:
                position, orientation = FromTransformStamped(
                    Frame.tf_buffer.lookup_transform(
                        parent_name, request.source_name, rospy.Time(0)))
        except tf2_ros.TransformException as e:
            rospy.logerr("Frame editor Copy: cannot transform from '{}' to '{}': {}".format(
                request.source_name, parent_name, e))
            response.error_code = 9
            return response
        except Exception as e:
            rospy.logerr("Frame editor Copy: invalid transform from '{}' to '{}': {}".format(
                request.source_name, parent_name, e))
            response.error_code = 9
            return response

        try:
            if destination is not None:
                command = Command_SetFrame(
                    self.editor, destination, position, orientation, parent_name)
            else:
                if source is not None:
                    element = source.clone(
                        request.name, position, orientation, parent_name)
                else:
                    element = Frame(
                        request.name, position, orientation, parent_name)
                command = Command_AddElement(self.editor, element)
            self.editor.command(command)
        except Exception as e:
            rospy.logerr("Frame editor Copy: cannot commit copy: {}".format(e))
            response.error_code = 9

        return response

    def callback_rename_frame(self, request):
        rospy.loginfo("> Request to rename frame '{}' with new name '{}'".format(request.source_name, request.new_name))

        response = RenameFrameResponse()
        response.error_code = 0

        if request.new_name == "":
            rospy.logerr(" Error: No name given")
            response.error_code = 1

        elif request.source_name == "":
            rospy.logerr(" Error: No source name given")
            response.error_code = 3

        elif request.source_name not in self.editor.frames:
            rospy.logerr(f" Error: Source Frame not found: {request.source_name}")
            response.error_code = 2

        elif request.new_name in self.editor.frames:
            rospy.logerr(f" Error: New frame name already exists: {request.new_name}")
            response.error_code = 4

        else:
            try:
                self.editor.command(Command_RenameElement(self.editor, self.editor.frames.get(request.source_name), request.new_name))
            except AttributeError as e:
                rospy.logerr("Error: The source frame was not found. {}".format(e))
                response.error_code = 9
            except Exception as e:
                rospy.logerr("Error: unhandled exception {}".format(e))
                response.error_code = 9

        return response

# eof
