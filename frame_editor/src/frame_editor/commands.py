#!/usr/bin/env python

import time

import rospy
import tf

from python_qt_binding.QtWidgets import QUndoCommand

from frame_editor.constructors_geometry import FromTransformStamped
from frame_editor.objects import *


class Command_ApplyFrames(QUndoCommand):
    '''Replaces the complete frame mapping and selection atomically.'''

    def __init__(self, editor, frames, active_frame):
        QUndoCommand.__init__(self, "Apply frames")
        self.editor = editor
        self.new_frames = dict(frames)
        self.old_frames = dict(editor.frames)
        self.new_active = active_frame
        self.old_active = editor.active_frame

    def _apply(self, from_frames, to_frames, from_active, to_active):
        hidden_elements = []
        visible_elements = []

        for name, element in from_frames.items():
            if to_frames.get(name) is not element:
                element.hidden = True
                hidden_elements.append(element)

        for name, element in to_frames.items():
            if from_frames.get(name) is not element:
                element.hidden = False
                visible_elements.append(element)

        self.editor.frames = dict(to_frames)

        level = 0
        elements = []
        if hidden_elements or visible_elements:
            level |= 1
            elements.extend(hidden_elements)
            elements.extend(visible_elements)

        if from_active is not to_active:
            level |= 2
            if from_active is not None and to_active is not None:
                level |= 4

        self.editor.active_frame = to_active

        if level:
            self.editor.add_undo_level(level, elements)

    def redo(self):
        self._apply(self.old_frames, self.new_frames, self.old_active, self.new_active)

    def undo(self):
        self._apply(self.new_frames, self.old_frames, self.new_active, self.old_active)


class Command_AddElement(QUndoCommand):

    def __init__(self, editor, element):
        QUndoCommand.__init__(self, "Add")
        self.editor = editor

        self.element = element

    def redo(self):
        self.editor.frames[self.element.name] = self.element
        self.element.hidden = False
        self.editor.add_undo_level(1, [self.element])

    def undo(self):
        del self.editor.frames[self.element.name]
        self.element.hidden = True
        self.editor.add_undo_level(1, [self.element])


class Command_RemoveElement(QUndoCommand):

    def __init__(self, editor, element):
        QUndoCommand.__init__(self, "Remove")
        self.editor = editor

        self.element = element
        self.deselected = False

    def redo(self):
        self.deselected = self.editor.active_frame is self.element
        if self.deselected:
            self.editor.active_frame = None
            self.editor.add_undo_level(2)

        del self.editor.frames[self.element.name]
        self.element.hidden = True
        self.editor.add_undo_level(1, [self.element])

    def undo(self):
        self.editor.frames[self.element.name] = self.element
        self.element.hidden = False
        self.editor.add_undo_level(1, [self.element])

        if self.deselected and self.editor.active_frame is None:
            self.editor.active_frame = self.element
            self.editor.add_undo_level(2)


class Command_AlignElement(QUndoCommand):

    def __init__(self, editor, element, source_name, mode):
        QUndoCommand.__init__(self, "Align")
        self.editor = editor

        self.element = element

        self.old_position = element.position
        self.old_orientation = element.orientation

        ## New Pose ##
        ##
        position, orientation = FromTransformStamped(
            element.tf_buffer.lookup_transform(
                element.parent, source_name, rospy.Time(0)))

        ## Position
        pos = list(element.position)
        if "x" in mode:
            pos[0] = position[0]
        if "y" in mode:
            pos[1] = position[1]
        if "z" in mode:
            pos[2] = position[2]
        self.new_position = tuple(pos)

        ## Orientation
        rpy = list(tf.transformations.euler_from_quaternion(element.orientation))
        rpy_new = tf.transformations.euler_from_quaternion(orientation)
        if "a" in mode:
            rpy[0] = rpy_new[0]
        if "b" in mode:
            rpy[1] = rpy_new[1]
        if "c" in mode:
            rpy[2] = rpy_new[2]

        if "a" in mode or "b" in mode or "c" in mode:
            self.new_orientation = tf.transformations.quaternion_from_euler(*rpy)
        else:
            self.new_orientation = self.old_orientation

    def redo(self):
        self.element.position = self.new_position
        self.element.orientation = self.new_orientation
        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.position = self.old_position
        self.element.orientation = self.old_orientation
        self.editor.add_undo_level(4, [self.element])


class Command_RenameElement(QUndoCommand):
    '''Renames a frame and updates all direct children in place.'''

    def __init__(self, editor, element, new_name):
        QUndoCommand.__init__(self, "Rename")
        self.editor = editor
        self.element = element

        self.new_name = str(new_name)
        self.old_name = element.name

    def _rename(self, from_name, to_name):
        if self.editor.frames.get(from_name) is self.element:
            del self.editor.frames[from_name]

        self.element.name = to_name
        if getattr(self.element, 'marker', None) is not None:
            self.element.update_marker()
        self.editor.frames[to_name] = self.element

        changed_children = []
        for frame in self.editor.frames.values():
            if frame.parent == from_name:
                frame.parent = to_name
                if frame is not self.element:
                    changed_children.append(frame)

        level = 1
        active = self.editor.active_frame
        if active is self.element:
            level |= 2 | 4
        elif active in changed_children:
            level |= 4

        elements = [self.element] + changed_children
        self.editor.add_undo_level(level, elements)
        self.editor.frame_renamed.emit(from_name, to_name)

    def redo(self):
        self._rename(self.old_name, self.new_name)

    def undo(self):
        self._rename(self.new_name, self.old_name)


class Command_SetFrame(QUndoCommand):
    '''Updates an existing frame's pose and parent in place.'''

    def __init__(self, editor, element, position, orientation, parent):
        QUndoCommand.__init__(self, "Set frame")
        self.editor = editor
        self.element = element

        self.new_position = tuple(position)
        self.new_orientation = tuple(orientation)
        self.new_parent = str(parent)
        self.old_position = element.position
        self.old_orientation = element.orientation
        self.old_parent = element.parent

    def redo(self):
        self.element.position = self.new_position
        self.element.orientation = self.new_orientation
        self.element.parent = self.new_parent
        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.position = self.old_position
        self.element.orientation = self.old_orientation
        self.element.parent = self.old_parent
        self.editor.add_undo_level(4, [self.element])


class Command_SetPose(QUndoCommand):

    def __init__(self, editor, element, position, orientation):
        QUndoCommand.__init__(self, "Position")
        self.editor = editor

        self.element = element

        self.time = time.time()

        self.new_position = position
        self.new_orientation = orientation
        self.old_position = element.position
        self.old_orientation = element.orientation

    def redo(self):
        self.element.position = self.new_position
        self.element.orientation = self.new_orientation
        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.position = self.old_position
        self.element.orientation = self.old_orientation
        self.editor.add_undo_level(4, [self.element])

    def id(self):
        return 1

    def mergeWith(self, command):
        if self.id() != command.id():
            return False
        if self.element is not command.element:
            return False
        if time.time() - self.time > 1.0:
            return False # don't merge if too old

        ## Merge
        self.time = time.time()
        self.new_position = command.new_position
        self.new_orientation = command.new_orientation
        return True


class Command_SetPosition(QUndoCommand):

    def __init__(self, editor, element, position):
        QUndoCommand.__init__(self, "Position")
        self.editor = editor

        self.element = element

        self.new_position = position
        self.old_position = element.position

    def redo(self):
        self.element.position = self.new_position
        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.position = self.old_position
        self.editor.add_undo_level(4, [self.element])


class Command_SetOrientation(QUndoCommand):

    def __init__(self, editor, element, orientation):
        QUndoCommand.__init__(self, "Orientation")
        self.editor = editor

        self.element = element

        self.new_orientation = orientation
        self.old_orientation = element.orientation

    def redo(self):
        self.element.orientation = self.new_orientation
        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.orientation = self.old_orientation
        self.editor.add_undo_level(4, [self.element])


class Command_SetValue(QUndoCommand):

    def __init__(self, editor, element, symbol, value):
        QUndoCommand.__init__(self, "Value")
        self.editor = editor

        self.element = element
        self.symbol = symbol

        self.new_value = value
        self.old_value = element.value(symbol)

    def redo(self):
        self.element.set_value(self.symbol, self.new_value)
        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.set_value(self.symbol, self.old_value)
        self.editor.add_undo_level(4, [self.element])


class Command_SetParent(QUndoCommand):

    def __init__(self, editor, element, parent_name, keep_absolute=True):
        QUndoCommand.__init__(self, "Parent")
        self.editor = editor

        self.element = element
        self.keep_absolute = keep_absolute

        self.new_parent_name = parent_name
        self.old_parent_name = element.parent

        if self.keep_absolute:
            position, orientation = FromTransformStamped(
                element.tf_buffer.lookup_transform(
                    parent_name, element.name, rospy.Time(0)))
            self.new_position = position
            self.new_orientation = orientation

            self.old_position = element.position
            self.old_orientation = element.orientation

    def redo(self):
        self.element.parent = self.new_parent_name

        if self.keep_absolute:
            self.element.position = self.new_position
            self.element.orientation = self.new_orientation

        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.parent = self.old_parent_name

        if self.keep_absolute:
            self.element.position = self.old_position
            self.element.orientation = self.old_orientation

        self.editor.add_undo_level(4, [self.element])


class Command_SetStyle(QUndoCommand):

    def __init__(self, editor, element, style):
        QUndoCommand.__init__(self, "Style")
        self.editor = editor

        self.old_element = element

        if style == "plane":
            self.new_element = Object_Plane(element.name, element.position, element.orientation, element.parent, group=element.group)
        elif style == "cube":
            self.new_element = Object_Cube(element.name, element.position, element.orientation, element.parent, group=element.group)
        elif style == "sphere":
            self.new_element = Object_Sphere(element.name, element.position, element.orientation, element.parent, group=element.group)
        elif style == "axis":
            self.new_element = Object_Axis(element.name, element.position, element.orientation, element.parent, group=element.group)
        elif style == "mesh":
            self.new_element = Object_Mesh(element.name, element.position, element.orientation, element.parent, group=element.group)
        else:
            self.new_element = Frame(element.name, element.position, element.orientation, element.parent, group=element.group)

    def _replace(self, old_element, new_element):
        was_active = self.editor.active_frame is old_element

        old_element.hidden = True
        new_element.hidden = False

        if self.editor.frames.get(old_element.name) is old_element:
            del self.editor.frames[old_element.name]
        self.editor.frames[new_element.name] = new_element

        level = 1
        if was_active:
            self.editor.active_frame = new_element
            level |= 2 | 4
        self.editor.add_undo_level(level, [old_element, new_element])

    def redo(self):
        self._replace(self.old_element, self.new_element)

    def undo(self):
        self._replace(self.new_element, self.old_element)


class Command_SetStyleColor(QUndoCommand):

    def __init__(self, editor, element, color_rgba):
        QUndoCommand.__init__(self, "Style Color")
        self.editor = editor

        self.element = element
        self.old_color = element.color
        self.new_color = color_rgba

    def redo(self):
        self.element.set_color(self.new_color)
        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.set_color(self.old_color)
        self.editor.add_undo_level(4, [self.element])


class Command_SetSize(QUndoCommand):

    def __init__(self, editor, element, size):
        QUndoCommand.__init__(self, "size")
        self.editor = editor

        self.element = element
        self.old_size = element.scale
        self.new_size = size

    def redo(self):
        self.element.set_size(self.new_size)
        self.editor.add_undo_level(4, [self.element])

    def undo(self):
        self.element.set_size(self.old_size)
        self.editor.add_undo_level(4, [self.element])


class Command_SetGeometry(QUndoCommand):

    def __init__(self, editor, element, parameter, value):
        QUndoCommand.__init__(self, "Style Geometry")
        self.editor = editor

        self.element = element
        self.parameter = parameter
        self.old_value = getattr(element, parameter)
        self.new_value = value

    def redo(self):
        setattr(self.element, self.parameter, self.new_value)
        self.element.update_marker()
        self.editor.add_undo_level(4, [self.element])


    def undo(self):
        setattr(self.element, self.parameter, self.old_value)
        self.element.update_marker()
        self.editor.add_undo_level(4, [self.element])


class Command_SetGroup(QUndoCommand):

    def __init__(self, editor, element, group_name:str):
        QUndoCommand.__init__(self, "Group")
        self.editor = editor

        self.element = element
        self.old_group = element.group
        self.new_group = group_name

    def redo(self):
        self.element.set_group(self.new_group)
        self.editor.add_undo_level(1+4, [self.element])

    def undo(self):
        self.element.set_group(self.old_group)
        self.editor.add_undo_level(1+4, [self.element])


# eof
