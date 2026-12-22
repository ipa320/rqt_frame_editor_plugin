#!/usr/bin/env python

import os
import math

import rospy
import rospkg
import tf
import tf2_ros

from python_qt_binding import loadUi, QtCore, QtWidgets
from python_qt_binding.QtWidgets import QWidget, QTreeWidgetItem, QTreeWidget, QProgressBar
from python_qt_binding.QtCore import Slot, Qt, QTimer
from python_qt_binding.QtGui import QColor

from frame_editor.editor import Frame, FrameEditor
from frame_editor.commands import *
from frame_editor.constructors_geometry import *

from frame_editor.project_plugin import ProjectPlugin

from frame_editor.interface import Interface

## Views
from frame_editor.interface_gui import FrameEditor_StyleWidget


class LoadingTreeWidgetItem(QTreeWidgetItem):
    def __init__(self, parent, load_time=0.5):
        super().__init__(parent)
        self.parent = parent

        # Create a QProgressBar to simulate loading
        self.progress_bar = QProgressBar()
        self.load_increments = load_time / (100/1000)
        self.progress_bar.setRange(0, self.load_increments)
        self.progress_bar.setValue(0)
        self.progress_bar.setTextVisible(False)  # Hide the text inside the progress bar

        # Set the progress bar widget to the tree item
        self.parent.setItemWidget(self, 0, self.progress_bar)

        # Add a timer to simulate progress increment
        self.timer = QTimer(self.parent)
        self.timer.timeout.connect(self.update_progress)
        self.timer.start(100)  # Update every 100 ms

    def update_progress(self):
        """Update progress bar value to simulate loading."""
        current_value = self.progress_bar.value()

        if current_value < self.progress_bar.maximum():
            self.progress_bar.setValue(current_value + 1)
        else:
            self.timer.stop()  # Stop the timer when loading completes
            self.progress_bar.setValue(0)  # Reset the progress bar or hide it


class FrameEditorGUI(ProjectPlugin, Interface):

    signal_update = QtCore.Signal(int)
    signal_update_tf = QtCore.Signal(bool, bool)
    signal_load_animation = QtCore.Signal()

    def __init__(self, context):
        super(FrameEditorGUI, self).__init__(context)

        self.setObjectName('FrameEditorGUI')

        self.file_type = "YAML files(*.yaml)"

        self.editor.parse_args(context.argv())
        self.editor.init_views()

        # Update filename display
        self.update_current_filename()

        self.update_all(3)
        self._absolute_timer.start()
        self.update_absolute_fields()

    def create_editor(self, context):
        editor = FrameEditor(context)

        editor.observers.append(self)

        self.signal_update.connect(self.update_all)
        self.signal_update_tf.connect(self.update_frame_buffer)
        self.signal_load_animation.connect(self.set_tf_loading_animation)

        self._refreshing = False
        self._reference_status_override = None

        return editor

    def create_main_widget(self):

        ## Main widget
        widget = QWidget()
        ui_file = os.path.join(rospkg.RosPack().get_path('frame_editor'), 'src/frame_editor', 'FrameEditorGUI.ui')
        loadUi(ui_file, widget)
        widget.setObjectName('FrameEditorGUIUi')

        widget.setWindowTitle("frame editor")

        ## Views
        self.interface_style = FrameEditor_StyleWidget(self.editor)

        widget.style_frame.layout().addWidget(self.interface_style.get_widget())

        ## Connections ##
        ##
        widget.btn_add.clicked.connect(self.btn_add_clicked)
        widget.btn_delete.clicked.connect(self.btn_delete_clicked)
        widget.btn_rename.clicked.connect(self.btn_rename_clicked)
        widget.btn_duplicate.clicked.connect(self.btn_duplicate_clicked)
        widget.list_frames.currentItemChanged.connect(self.selected_frame_changed)
        widget.list_tf.currentItemChanged.connect(self.update_measurement)
        widget.pinned_box.stateChanged.connect(self.set_pinned)

        widget.btn_refresh.clicked.connect(self.refresh_tf_list)

        widget.btn_set_parent_rel.clicked.connect(self.btn_set_parent_rel_clicked)
        widget.btn_set_parent_abs.clicked.connect(self.btn_set_parent_abs_clicked)
        widget.btn_set_pose.clicked.connect(self.btn_set_pose_clicked)
        widget.btn_set_position.clicked.connect(self.btn_set_position_clicked)
        widget.btn_set_orientation.clicked.connect(self.btn_set_orientation_clicked)
        widget.btn_set_x.clicked.connect(self.btn_set_x_clicked)
        widget.btn_set_y.clicked.connect(self.btn_set_y_clicked)
        widget.btn_set_z.clicked.connect(self.btn_set_z_clicked)
        widget.btn_set_a.clicked.connect(self.btn_set_a_clicked)
        widget.btn_set_b.clicked.connect(self.btn_set_b_clicked)
        widget.btn_set_c.clicked.connect(self.btn_set_c_clicked)

        widget.searchLine.textChanged.connect(self.update_search_suggestions)
        widget.search_tf.textChanged.connect(self.update_tf_list)

        widget.btn_reset_position_rel.clicked.connect(self.btn_reset_position_rel_clicked)
        widget.btn_reset_position_abs.clicked.connect(self.btn_reset_position_abs_clicked)
        widget.btn_reset_orientation_rel.clicked.connect(self.btn_reset_orientation_rel_clicked)
        widget.btn_reset_orientation_abs.clicked.connect(self.btn_reset_orientation_abs_clicked)

        widget.txt_x.editingFinished.connect(self.x_valueChanged)
        widget.txt_y.editingFinished.connect(self.y_valueChanged)
        widget.txt_z.editingFinished.connect(self.z_valueChanged)
        widget.txt_a.editingFinished.connect(self.a_valueChanged)
        widget.txt_b.editingFinished.connect(self.b_valueChanged)
        widget.txt_c.editingFinished.connect(self.c_valueChanged)

        widget.txt_group.returnPressed.connect(self.group_valueChanged)
        widget.txt_name.returnPressed.connect(self.frameName_valueChanged)

        widget.btn_rad.toggled.connect(self.update_fields)

        widget.combo_style.currentIndexChanged.connect(self.frame_style_changed)
        widget.combo_reference_frame.currentIndexChanged.connect(self.reference_frame_changed)

        self.editor.topology_warning_changed.connect(self.update_topology_warning)

        self._absolute_timer = QtCore.QTimer(widget)
        self._absolute_timer.setInterval(200)
        self._absolute_timer.timeout.connect(self.update_absolute_fields)

        self.last_selected_frame = None
        widget.pinned_box.setEnabled(False)

        return widget

    @Slot(str)
    def update_topology_warning(self, message):
        self.widget.lab_tf_warning.setText(message)

    def update(self, editor, level, elements):
        self.signal_update.emit(level)

    @Slot(int)
    def update_all(self, level):
        self._refreshing = True
        try:
            ## Update list widgets
            if level & 1:
                self.update_frame_list()
                self.update_tf_list()

            ## Update the currently selected frame
            if level & 2:
                self.update_active_frame()

            ## Update only text fields, spin boxes,...
            if level & 4:
                self.update_fields()
        finally:
            self._refreshing = False

    def refresh_tf_list(self):
        self.update_tf_list()

    @Slot()
    def set_tf_loading_animation(self):
        self.widget.list_tf.clear()
        LoadingTreeWidgetItem(self.widget.list_tf, load_time=self.get_sleep_time()*0.99)
        self.widget.list_tf.expandAll()

    @Slot(bool, bool)
    def update_frame_buffer(self, animation=False, reset_buffer=True):
        if animation:
            self.signal_load_animation.emit()
        timer = getattr(self, 'timer_update_list', None)
        if timer is None:
            timer = QTimer(self)
            timer.setSingleShot(True)
            timer.timeout.connect(self.update_tf_list)
            self.timer_update_list = timer
        timer.start(self.get_sleep_time() * 1000)

    def get_sleep_time(self):
        return max(5.0 / self.editor.hz, 0.1)

    ## Frame and TF trees ##
    def _find_selectable_item(self, tree, name):
        def search(item):
            for index in range(item.childCount()):
                child = item.child(index)
                if child.text(0) == name and (child.flags() & Qt.ItemIsSelectable):
                    return child
                found = search(child)
                if found is not None:
                    return found
            return None

        for index in range(tree.topLevelItemCount()):
            item = tree.topLevelItem(index)
            if item.text(0) == name and (item.flags() & Qt.ItemIsSelectable):
                return item
            found = search(item)
            if found is not None:
                return found
        return None

    def find_item_in_children(self, parent_item, name):
        for i in range(parent_item.childCount()):
            child_item = parent_item.child(i)
            if child_item.text(0) == name:
                return child_item
            found = self.find_item_in_children(child_item, name)
            if found is not None:
                return found
        return None

    def update_tf_list_search(self, search_query=""):
        list_widget = self.widget.list_tf
        blocked = list_widget.blockSignals(True)
        try:
            current_item = list_widget.currentItem()
            current_name = current_item.text(0) if current_item else ""
            last_selected_name = None
            last_selected = getattr(self, 'last_selected_frame', None)
            if last_selected is not None:
                try:
                    last_selected_name = last_selected.text(0)
                except RuntimeError:
                    self.last_selected_frame = None
            pinned_names = {}
            for frame_name, frame in self.editor.frames.items():
                pinned_item = getattr(frame, 'pinned_frame', None)
                if pinned_item is not None:
                    try:
                        pinned_names[frame_name] = pinned_item.text(0)
                    except RuntimeError:
                        frame.pinned_frame = None

            list_widget.clear()

            frame_group = QTreeWidgetItem(list_widget)
            frame_group.setText(0, "Frames")
            frame_group.setExpanded(True)

            other_group = QTreeWidgetItem(list_widget)
            other_group.setText(0, "Others")
            other_group.setExpanded(True)

            items = sorted(self.editor.all_frame_ids(include_temp=False))
            for item in items:
                tree_item = QTreeWidgetItem()
                tree_item.setText(0, item)
                if item in self.editor.frames.keys():
                    group = frame_group
                else:
                    group = other_group

                if search_query.lower() in item.lower() or self.editor.filter_style == "grey":
                    if self.editor.filter_style == "grey":
                        if search_query.lower() in item.lower():
                            tree_item.setForeground(0, QColor(0, 0, 0))
                        else:
                            tree_item.setForeground(0, QColor(169, 169, 169))
                    group.addChild(tree_item)

            list_widget.sortItems(0, Qt.AscendingOrder)
            if current_name:
                found = self.find_item_in_children(list_widget.invisibleRootItem(), current_name)
                if found is not None:
                    list_widget.setCurrentItem(found)
            if last_selected_name:
                found = self.find_item_in_children(
                    list_widget.invisibleRootItem(), last_selected_name)
                if found is not None:
                    self.last_selected_frame = found
            for frame_name, pinned_name in pinned_names.items():
                frame = self.editor.frames.get(frame_name)
                if frame is not None:
                    frame.pinned_frame = self.find_item_in_children(
                        list_widget.invisibleRootItem(), pinned_name)
        finally:
            list_widget.blockSignals(blocked)

    @Slot()
    def update_tf_list(self, *args):
        search_query = self.widget.search_tf.text()
        self.update_tf_list_search(search_query)
        self.update_reference_frame_list()

    def update_reference_frame_list(self):
        combo = self.widget.combo_reference_frame
        current = combo.currentText() or "world"
        names = set(self.known_frame_names(include_temp=False))
        names.add("world")
        names.add(current)
        items = ["world"] + sorted(name for name in names if name != "world")
        blocked = combo.blockSignals(True)
        try:
            combo.clear()
            combo.addItems(items)
            index = combo.findText(current)
            if index < 0:
                combo.addItem(current)
                index = combo.findText(current)
            combo.setCurrentIndex(index)
        finally:
            combo.blockSignals(blocked)

    def known_frame_names(self, include_temp=False):
        names = {"world"}
        for name in self.editor.frames.keys():
            if include_temp or not self.editor.frame_is_temporary(name):
                names.add(name)
        for name in self.editor.all_frame_ids(include_temp=include_temp):
            names.add(name)
        return sorted(names)

    @Slot(int)
    def reference_frame_changed(self, index):
        self._reference_status_override = None
        self.update_absolute_fields()

    def update_frame_list(self, search_query=""):
        list_widget = self.widget.list_frames
        blocked = list_widget.blockSignals(True)
        try:
            current_item = list_widget.currentItem()
            current_name = current_item.text(0) if current_item else ""

            list_widget.clear()

            items = sorted(self.editor.frames.keys())
            group_list = {}

            for element in items:
                group = self.editor.frames[element].group
                if group != "":
                    if group not in group_list:
                        frame_group = QTreeWidgetItem(list_widget)
                        frame_group.setText(0, group)
                        frame_group.setExpanded(True)
                        frame_group.setFlags(frame_group.flags() & ~Qt.ItemIsSelectable)
                        group_list[group] = frame_group

            for item in items:
                group = self.editor.frames[item].group
                if group != "":
                    group_item = group_list[group]
                else:
                    group_item = list_widget

                match_found = search_query.lower() in item.lower()
                if match_found or self.editor.filter_style == "grey":
                    tree_item = QTreeWidgetItem()
                    tree_item.setText(0, item)
                    tree_item.setFlags(tree_item.flags() | Qt.ItemIsSelectable)
                    if self.editor.filter_style == "grey":
                        if match_found:
                            tree_item.setForeground(0, QColor(0, 0, 0))
                        else:
                            tree_item.setForeground(0, QColor(169, 169, 169))
                    if self.editor.filter_style == "hide" and group_item is list_widget and not match_found:
                        continue
                    if group_item is list_widget:
                        list_widget.addTopLevelItem(tree_item)
                    else:
                        group_item.addChild(tree_item)

            list_widget.sortItems(0, Qt.AscendingOrder)

            if current_name:
                found = self._find_selectable_item(list_widget, current_name)
                if found is not None:
                    list_widget.setCurrentItem(found)
        finally:
            list_widget.blockSignals(blocked)

    def update_search_suggestions(self):
        search_query = self.widget.searchLine.text()
        self.update_frame_list(search_query)

    def update_active_frame(self):
        list_widget = self.widget.list_frames
        blocked = list_widget.blockSignals(True)
        try:
            if not self.editor.active_frame:
                list_widget.setCurrentItem(None)
                self.widget.box_edit.setEnabled(False)
            else:
                self.widget.box_edit.setEnabled(True)
                name = self.editor.active_frame.name
                found = self._find_selectable_item(list_widget, name)
                if found is not None:
                    list_widget.setCurrentItem(found)
        finally:
            list_widget.blockSignals(blocked)

        if self.editor.active_frame:
            self.update_fields()
        else:
            self.update_absolute_fields()

    def update_fields(self):
        if getattr(self, '_refreshing', False):
            # Allow update_fields to be called directly from update_all, but
            # guard re-entry from programmatic widget changes.
            if not getattr(self, '_in_update_fields', False):
                pass
            else:
                return
        previous_refreshing = getattr(self, '_refreshing', False)
        previous_in_update = getattr(self, '_in_update_fields', False)
        self._refreshing = True
        self._in_update_fields = True
        try:
            self._update_fields_contents()
        finally:
            self._in_update_fields = previous_in_update
            self._refreshing = previous_refreshing

    def _update_fields_contents(self):
        f = self.editor.active_frame
        if not f:
            return

        w = self.widget

        w.txt_name.setText(f.name)
        w.txt_parent.setText(f.parent)
        w.txt_group.setText(f.group)
        self.update_measurement()

        ## Relative
        w.txt_x.setValue(f.position[0])
        w.txt_y.setValue(f.position[1])
        w.txt_z.setValue(f.position[2])

        rot = tf.transformations.euler_from_quaternion(f.orientation)
        if self.widget.btn_deg.isChecked():
            rot = (180.0*rot[0]/math.pi, 180.0*rot[1]/math.pi, 180.0*rot[2]/math.pi)

        w.txt_a.setValue(rot[0])
        w.txt_b.setValue(rot[1])
        w.txt_c.setValue(rot[2])

        ## Style
        combo_style = self.widget.combo_style
        blocked = combo_style.blockSignals(True)
        try:
            combo_style.setCurrentIndex(combo_style.findText(f.style))
        finally:
            combo_style.blockSignals(blocked)

        self.update_absolute_fields()

    @Slot()
    def update_absolute_fields(self):
        w = self.widget
        if w is None:
            return
        reference = w.combo_reference_frame.currentText() or "world"
        frame = self.editor.active_frame
        txt_abs_pos = (w.txt_abs_x, w.txt_abs_y, w.txt_abs_z)
        txt_abs_rot = (w.txt_abs_a, w.txt_abs_b, w.txt_abs_c)
        txt_abs_all = txt_abs_pos + txt_abs_rot

        if frame is None:
            self._reference_status_override = None
            for txt in txt_abs_all:
                txt.setEnabled(False)
            w.btn_reset_position_abs.setEnabled(False)
            w.btn_reset_orientation_abs.setEnabled(False)
            w.lab_reference_status.setText("")
            return

        key = (id(frame), frame.parent, reference)
        try:
            position, orientation = FromTransformStamped(
                frame.tf_buffer.lookup_transform(reference, frame.name, rospy.Time(0)))
        except tf2_ros.TransformException:
            for txt in txt_abs_all:
                txt.setEnabled(False)
            override = self._reference_status_override
            if override is not None and override[:3] == key:
                w.lab_reference_status.setText(override[3])
            else:
                w.lab_reference_status.setText(
                    "No transform from '{}' to '{}'".format(frame.name, reference))
        else:
            self._reference_status_override = None
            for txt, p in zip(txt_abs_pos, position):
                txt.setEnabled(True)
                txt.setValue(p)
            rot = tf.transformations.euler_from_quaternion(orientation)
            if w.btn_deg.isChecked():
                rot = tuple(math.degrees(r) for r in rot)
            for txt, r in zip(txt_abs_rot, rot):
                txt.setEnabled(True)
                txt.setValue(r)
            w.lab_reference_status.setText("")

        try:
            self._get_parent_reference_transform(frame, reference)
        except tf2_ros.TransformException:
            reset_ok = False
        else:
            reset_ok = True
        w.btn_reset_position_abs.setEnabled(reset_ok)
        w.btn_reset_orientation_abs.setEnabled(reset_ok)

    def _get_parent_reference_transform(self, frame, reference):
        if frame.parent == reference:
            return (0, 0, 0), (0, 0, 0, 1)
        return FromTransformStamped(
            frame.tf_buffer.lookup_transform(
                frame.parent, reference, rospy.Time(0)))

    @Slot(QTreeWidgetItem, QTreeWidgetItem)
    def selected_frame_changed(self, item, previous):
        if getattr(self, '_refreshing', False):
            return
        if item is None:
            if self.editor.active_frame is not None:
                self.editor.select_frame(None)
            return

        name = item.text(0)
        if name not in self.editor.frames:
            return
        if name == "":
            return

        if not self.editor.active_frame or (self.editor.active_frame.name != name):
            self.editor.select_frame(name)
            self.widget.pinned_box.blockSignals(True)
            try:
                active = self.editor.active_frame
                if active is not None and active.pinned_frame is not None:
                    if previous is not None and previous.text(0) in self.editor.frames:
                        if not self.editor.frames[previous.text(0)].pinned_frame:
                            self.last_selected_frame = self.widget.list_tf.currentItem()
                    self.widget.pinned_box.setChecked(True)
                    self.widget.list_tf.setCurrentItem(active.pinned_frame)
                else:
                    if self.last_selected_frame:
                        self.widget.list_tf.setCurrentItem(self.last_selected_frame)
                    self.widget.pinned_box.setChecked(False)
            finally:
                self.widget.pinned_box.blockSignals(False)
        self.update_measurement()

    def update_measurement(self, *args):
        source = self.widget.list_tf.currentItem()
        if not source:
            self.widget.pinned_box.setEnabled(False)
            return
        self.widget.pinned_box.setEnabled(True)
        source_name = source.text(0)
        frame = self.editor.active_frame
        if frame is None:
            return
        try:
            position, orientation = FromTransformStamped(
                    frame.tf_buffer.lookup_transform(source_name, frame.name, rospy.Time(0)))

            rot = tf.transformations.euler_from_quaternion(orientation)
            if self.widget.btn_deg.isChecked():
                rot = (180.0*rot[0]/math.pi, 180.0*rot[1]/math.pi, 180.0*rot[2]/math.pi)

            pos_str = [f"{p:.4f}" for p in position]
            rot_str = [f"{r:.4f}" for r in rot]
        except tf2_ros.TransformException:
            pos_str  = ['N/A', 'N/A', 'N/A']
            rot_str = pos_str

        self.widget.valx.setText(pos_str[0])
        self.widget.valy.setText(pos_str[1])
        self.widget.valz.setText(pos_str[2])

        self.widget.vala.setText(rot_str[0])
        self.widget.valb.setText(rot_str[1])
        self.widget.valc.setText(rot_str[2])

    def set_pinned(self, state):
        active = self.editor.active_frame
        if active is None:
            return
        if state == Qt.Checked:
            active.pinned_frame = self.widget.list_tf.currentItem()
        elif state == Qt.Unchecked:
            active.pinned_frame = None

    ## BUTTONS ##
    ##
    def write_file(self, file_name):
        return self.editor.save_file(file_name)

    def get_valid_frame_name(self, window_title, default_name="my_frame"):
        existing_tf_frames = set(self.editor.all_frame_ids())
        existing_editor_frames = set(self.editor.all_editor_frame_ids())

        name, ok = QtWidgets.QInputDialog.getText(
            self.widget, window_title, "Name:", QtWidgets.QLineEdit.Normal, default_name)
        if not ok:
            return None
        if name == "":
            rospy.logwarn("Frame name must not be empty")
            return None
        if name in existing_editor_frames or (name in existing_tf_frames and not Frame.was_published_by_frameeditor(name)):
            rospy.logwarn("Frame name already exists: {}".format(name))
            return None
        return name

    @Slot(bool)
    def btn_add_clicked(self, checked):
        name = self.get_valid_frame_name("Add New Frame")
        if not name:
            return

        available_parents = self.known_frame_names(include_temp=False)
        if not available_parents:
            available_parents = ["world"]

        parent, ok = QtWidgets.QInputDialog.getItem(self.widget, "Add New Frame", "Parent Name:", sorted(available_parents))
        if not ok or parent == "":
            return

        self.editor.command(Command_AddElement(self.editor, Frame(name, parent=parent)))
        self.signal_update_tf.emit(False, False)

    @Slot(bool)
    def btn_duplicate_clicked(self, checked):
        item = self.widget.list_frames.currentItem()
        if not item:
            return
        source_name = item.text(0)
        source = self.editor.frames.get(source_name)
        if source is None:
            return
        parent_name = source.parent

        name = self.get_valid_frame_name("Duplicate Frame", default_name=source_name)
        if not name:
            return
        if self.editor.frames.get(source_name) is not source:
            return

        self.editor.command(Command_AddElement(
            self.editor,
            source.clone(name, source.position, source.orientation, parent_name)))
        self.signal_update_tf.emit(False, False)

    @Slot(bool)
    def btn_rename_clicked(self, checked):
        item = self.widget.list_frames.currentItem()
        if not item:
            return

        source_name = item.text(0)
        if self.editor.frames.get(source_name) is None:
            return

        new_name = self.get_valid_frame_name("Rename Frame", default_name=source_name)
        if not new_name or new_name == source_name:
            return

        self.editor.command(Command_RenameElement(self.editor, self.editor.frames[source_name], new_name))
        self.signal_update_tf.emit(True, True)

    @Slot()
    def group_valueChanged(self):
        if getattr(self, '_refreshing', False):
            return
        frame = self.editor.active_frame
        if frame is None:
            return
        value = self.widget.txt_group.text()
        if frame.group != value:
            self.editor.command(Command_SetGroup(self.editor, frame, value))

    @Slot()
    def frameName_valueChanged(self):
        if getattr(self, '_refreshing', False):
            return
        frame = self.editor.active_frame
        if frame is None:
            return
        source_name = frame.name
        new_name = self.widget.txt_name.text()

        if source_name == new_name:
            return

        existing_tf_frames = set(self.editor.all_frame_ids())
        existing_editor_frames = set(self.editor.all_editor_frame_ids())

        if new_name == "" or new_name in existing_editor_frames or (new_name in existing_tf_frames and not Frame.was_published_by_frameeditor(new_name)):
            self.widget.txt_name.setText(source_name)
            QtWidgets.QMessageBox.warning(self.widget, "Invalid Frame Name",
            f"The frame name <b>{new_name}</b> already exists. Cannot create a new frame with the same name.")
            return None

        self.editor.command(Command_RenameElement(self.editor, frame, new_name))
        self.signal_update_tf.emit(True, True)

    @Slot(bool)
    def btn_delete_clicked(self, checked):
        item = self.widget.list_frames.currentItem()
        if not item:
            return

        source_name = item.text(0)
        if self.editor.frames.get(source_name) is None:
            return

        self.editor.command(Command_RemoveElement(self.editor, self.editor.frames[source_name]))
        self.signal_update_tf.emit(True, True)

    ## PARENTING ##
    ##
    @Slot(bool)
    def btn_set_parent_rel_clicked(self, checked):
        self.set_parent(False)

    @Slot(bool)
    def btn_set_parent_abs_clicked(self, checked):
        self.set_parent(True)

    def set_parent(self, keep_absolute):
        frame = self.editor.active_frame
        parent = self.widget.list_tf.currentItem()
        if frame is None or not parent:
            return

        try:
            command = Command_SetParent(self.editor, frame, parent.text(0), keep_absolute)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self.widget, "Set parent failed", str(e))
            return
        self.editor.command(command)

    ## SET BUTTONS ##
    ##
    @Slot(bool)
    def btn_set_pose_clicked(self, checked):
        self.set_pose(["x", "y", "z", "a", "b", "c"])

    @Slot(bool)
    def btn_set_position_clicked(self, checked):
        self.set_pose(["x", "y", "z"])

    @Slot(bool)
    def btn_set_orientation_clicked(self, checked):
        self.set_pose(["a", "b", "c"])

    @Slot(bool)
    def btn_set_x_clicked(self, checked):
        self.set_pose(["x"])
    @Slot(bool)
    def btn_set_y_clicked(self, checked):
        self.set_pose(["y"])
    @Slot(bool)
    def btn_set_z_clicked(self, checked):
        self.set_pose(["z"])
    @Slot(bool)
    def btn_set_a_clicked(self, checked):
        self.set_pose(["a"])
    @Slot(bool)
    def btn_set_b_clicked(self, checked):
        self.set_pose(["b"])
    @Slot(bool)
    def btn_set_c_clicked(self, checked):
        self.set_pose(["c"])

    def set_pose(self, mode):
        source = self.widget.list_tf.currentItem()
        if not source:
            return

        frame = self.editor.active_frame
        if frame is None:
            return
        try:
            command = Command_AlignElement(self.editor, frame, source.text(0), mode)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self.widget, "Align failed", str(e))
            return
        self.editor.command(command)

    ## RESET BUTTONS ##
    ##
    @Slot(bool)
    def btn_reset_position_rel_clicked(self, checked):
        if self.editor.active_frame is None:
            return
        self.editor.command(Command_SetPosition(self.editor, self.editor.active_frame, (0, 0, 0)))

    def _absolute_reset_transform(self):
        frame = self.editor.active_frame
        if frame is None:
            return None
        reference = self.widget.combo_reference_frame.currentText() or "world"
        try:
            return frame, self._get_parent_reference_transform(frame, reference)
        except tf2_ros.TransformException:
            key = (id(frame), frame.parent, reference)
            message = "No transform from '{}' to '{}'".format(reference, frame.parent)
            self._reference_status_override = key + (message,)
            self.widget.lab_reference_status.setText(message)
            return None

    @Slot(bool)
    def btn_reset_position_abs_clicked(self, checked):
        result = self._absolute_reset_transform()
        if result is None:
            return
        frame, (position, orientation) = result
        self._reference_status_override = None
        self.editor.command(Command_SetPosition(self.editor, frame, position))

    @Slot(bool)
    def btn_reset_orientation_rel_clicked(self, checked):
        if self.editor.active_frame is None:
            return
        self.editor.command(Command_SetOrientation(self.editor, self.editor.active_frame, (0, 0, 0, 1)))

    @Slot(bool)
    def btn_reset_orientation_abs_clicked(self, checked):
        result = self._absolute_reset_transform()
        if result is None:
            return
        frame, (position, orientation) = result
        self._reference_status_override = None
        self.editor.command(Command_SetOrientation(self.editor, frame, orientation))

    ## Spin Boxes ##
    ##
    def set_value(self, widget, symbol):
        if getattr(self, '_refreshing', False):
            return
        frame = self.editor.active_frame
        if frame is None:
            return
        value = widget.value()

        ## Deg to rad
        if self.widget.btn_deg.isChecked() and symbol in ['a', 'b', 'c']:
            value = value * math.pi / 180.0

        if frame.value(symbol) != value:
            self.editor.command(Command_SetValue(self.editor, frame, symbol, value))

    @Slot()
    def x_valueChanged(self):
        self.set_value(self.widget.txt_x, 'x')
    @Slot()
    def y_valueChanged(self):
        self.set_value(self.widget.txt_y, 'y')
    @Slot()
    def z_valueChanged(self):
        self.set_value(self.widget.txt_z, 'z')
    @Slot()
    def a_valueChanged(self):
        self.set_value(self.widget.txt_a, 'a')
    @Slot()
    def b_valueChanged(self):
        self.set_value(self.widget.txt_b, 'b')
    @Slot()
    def c_valueChanged(self):
        self.set_value(self.widget.txt_c, 'c')

    ## FRAME STYLE ##
    ##
    @Slot(int)
    def frame_style_changed(self, id):
        if getattr(self, '_refreshing', False):
            return
        frame = self.editor.active_frame
        if frame is None:
            return
        style = self.widget.combo_style.currentText().lower()
        if frame.style != style:
            self.editor.command(Command_SetStyle(self.editor, frame, style))

    ## PLUGIN ##
    ##
    def shutdown_plugin(self):
        try:
            super(FrameEditorGUI, self).shutdown_plugin()
        finally:
            timer = getattr(self, '_absolute_timer', None)
            if timer is not None:
                timer.stop()
            timer = getattr(self, 'timer_update_list', None)
            if timer is not None:
                timer.stop()

# eof
