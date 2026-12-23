#!/usr/bin/env python

import math
import os
import re
import tempfile
import threading
import time

import rospy

from python_qt_binding import QtCore, QtWidgets, QtGui

from frame_editor.path_preview import (
    build_preview, rebase_cartesian_samples, sample_preview)
from frame_editor.path_ros_import import (
    SEND_TOPIC, cartesian_from_ros, trajectory_from_preview)
from frame_editor.paths import (
    CartesianPath, CartesianSample, FramePath, read_paths, valid_tf_name,
    write_paths)
from frame_editor.paths_rviz import (
    PATH_PALETTE, PathsRviz, clamp_path_scale, resolve_path_frames)

from trajectory_msgs.msg import MultiDOFJointTrajectory


def _format_number(value):
    return "{:.6g}".format(float(value))


def _parse_number(text, label):
    try:
        value = float(text.strip())
    except (AttributeError, ValueError):
        raise ValueError("{} must be a number".format(label))
    if not math.isfinite(value):
        raise ValueError("{} must be finite".format(label))
    return value


class _Route(object):

    __slots__ = ("route_id", "path", "checked")

    def __init__(self, route_id, path, checked):
        self.route_id = route_id
        self.path = path
        self.checked = bool(checked)

    @property
    def name(self):
        return self.path.name

    @property
    def color(self):
        return PATH_PALETTE[(self.route_id - 1) % len(PATH_PALETTE)]

    @property
    def namespace(self):
        return "Path {}: {}".format(self.route_id, self.path.name)


class _SamplesTableModel(QtCore.QAbstractTableModel):

    HEADERS = (
        "Time (s)",
        "Position (m)",
        "Orientation (x,y,z,w)",
        "Velocity (m/s)",
    )

    def __init__(self, parent=None):
        super(_SamplesTableModel, self).__init__(parent)
        self._samples = ()

    @property
    def samples(self):
        return self._samples

    def rowCount(self, parent=QtCore.QModelIndex()):
        if parent.isValid():
            return 0
        return len(self._samples)

    def columnCount(self, parent=QtCore.QModelIndex()):
        if parent.isValid():
            return 0
        return len(self.HEADERS)

    def headerData(self, section, orientation, role=QtCore.Qt.DisplayRole):
        if role != QtCore.Qt.DisplayRole:
            return None
        if orientation == QtCore.Qt.Horizontal:
            if 0 <= section < len(self.HEADERS):
                return self.HEADERS[section]
            return None
        return section + 1

    def flags(self, index):
        if not index.isValid():
            return QtCore.Qt.NoItemFlags
        return QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable

    def data(self, index, role=QtCore.Qt.DisplayRole):
        if not index.isValid() or role not in (
                QtCore.Qt.DisplayRole, QtCore.Qt.EditRole):
            return None
        row = index.row()
        if row < 0 or row >= len(self._samples):
            return None
        sample = self._samples[row]
        column = index.column()
        if column == 0:
            return "{:.3f}".format(sample.time_s)
        if column == 1:
            return "({:.3f}, {:.3f}, {:.3f})".format(*sample.position)
        if column == 2:
            return "({:.3f}, {:.3f}, {:.3f}, {:.3f})".format(
                *sample.orientation)
        if column == 3:
            return "({:.3f}, {:.3f}, {:.3f})".format(*sample.velocity)
        return None

    def set_samples(self, samples):
        self.beginResetModel()
        self._samples = samples
        self.endResetModel()

    def replace_row(self, row, samples):
        self._samples = samples
        if 0 <= row < len(samples):
            self.dataChanged.emit(
                self.index(row, 0),
                self.index(row, self.columnCount() - 1))

    def append_row(self, row, samples):
        self.beginInsertRows(QtCore.QModelIndex(), row, row)
        self._samples = samples
        self.endInsertRows()

    def remove_row(self, row, samples):
        self.beginRemoveRows(QtCore.QModelIndex(), row, row)
        self._samples = samples
        self.endRemoveRows()


class _FramePickerDialog(QtWidgets.QDialog):
    """Editable frame picker with case-insensitive substring completion."""

    def __init__(self, parent, title, names, current=""):
        super(_FramePickerDialog, self).__init__(parent)
        self.setWindowTitle(title)
        self.setModal(True)
        self._selected_name = None
        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(QtWidgets.QLabel("Frame name:", self))
        self.combo = QtWidgets.QComboBox(self)
        self.combo.setObjectName("combo_frame_picker")
        self.combo.setEditable(True)
        self.combo.setInsertPolicy(QtWidgets.QComboBox.NoInsert)
        self.combo.addItems(list(names))
        completer = self.combo.completer()
        completer.setCompletionMode(
            QtWidgets.QCompleter.PopupCompletion)
        completer.setFilterMode(QtCore.Qt.MatchContains)
        completer.setCaseSensitivity(QtCore.Qt.CaseInsensitive)
        self.combo.setEditText(current)
        layout.addWidget(self.combo)
        self.error_label = QtWidgets.QLabel("", self)
        self.error_label.setWordWrap(True)
        layout.addWidget(self.error_label)
        self.button_box = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.Ok |
            QtWidgets.QDialogButtonBox.Cancel, self)
        self.button_box.accepted.connect(self._accept)
        self.button_box.rejected.connect(self.reject)
        layout.addWidget(self.button_box)

    def _accept(self):
        name = self.combo.currentText()
        if not valid_tf_name(name):
            self.error_label.setText(
                "Enter a non-empty frame name without whitespace.")
            return
        self._selected_name = name
        self.accept()

    def selected_name(self):
        return self._selected_name


class _SampleDialog(QtWidgets.QDialog):
    """Numeric form for adding or editing a Cartesian sample."""

    def __init__(self, parent, title, sample, previous_time, next_time):
        super(_SampleDialog, self).__init__(parent)
        self.setWindowTitle(title)
        self.setModal(True)
        self._sample = None
        self._previous_time = previous_time
        self._next_time = next_time
        layout = QtWidgets.QVBoxLayout(self)
        form = QtWidgets.QFormLayout()
        layout.addLayout(form)
        self.edit_time = QtWidgets.QLineEdit(_format_number(sample.time_s))
        form.addRow("Time (s):", self.edit_time)
        self.position_edits = []
        for label, value in zip(("x", "y", "z"), sample.position):
            edit = QtWidgets.QLineEdit(_format_number(value))
            self.position_edits.append(edit)
            form.addRow("Position {} (m):".format(label), edit)
        self.orientation_edits = []
        for label, value in zip(
                ("x", "y", "z", "w"), sample.orientation):
            edit = QtWidgets.QLineEdit(_format_number(value))
            self.orientation_edits.append(edit)
            form.addRow("Orientation {}:".format(label), edit)
        self.velocity_edits = []
        for label, value in zip(("x", "y", "z"), sample.velocity):
            edit = QtWidgets.QLineEdit(_format_number(value))
            self.velocity_edits.append(edit)
            form.addRow("Velocity {} (m/s):".format(label), edit)
        self.error_label = QtWidgets.QLabel("", self)
        self.error_label.setObjectName("lab_sample_error")
        self.error_label.setWordWrap(True)
        layout.addWidget(self.error_label)
        self.button_box = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.Ok |
            QtWidgets.QDialogButtonBox.Cancel, self)
        self.button_box.accepted.connect(self._accept)
        self.button_box.rejected.connect(self.reject)
        layout.addWidget(self.button_box)

    def _accept(self):
        try:
            time_s = _parse_number(self.edit_time.text(), "Time")
            if time_s < 0.0:
                raise ValueError("Time must be nonnegative")
            if self._previous_time is not None and time_s <= self._previous_time:
                raise ValueError(
                    "Time must be greater than the previous sample ({})".format(
                        self._previous_time))
            if self._next_time is not None and time_s >= self._next_time:
                raise ValueError(
                    "Time must be less than the next sample ({})".format(
                        self._next_time))
            position = tuple(
                _parse_number(edit.text(), "Position")
                for edit in self.position_edits)
            orientation = tuple(
                _parse_number(edit.text(), "Orientation")
                for edit in self.orientation_edits)
            norm = math.sqrt(sum(value * value for value in orientation))
            if norm == 0.0:
                raise ValueError("Orientation must not be zero")
            orientation = tuple(value / norm for value in orientation)
            velocity = tuple(
                _parse_number(edit.text(), "Velocity")
                for edit in self.velocity_edits)
        except ValueError as error:
            self.error_label.setText(str(error))
            return
        self._sample = CartesianSample(
            time_s, position, orientation, velocity)
        self.accept()

    def selected_sample(self):
        return self._sample


class PathsPanel(QtCore.QObject):

    _import_message_received = QtCore.Signal(object, object)
    IMPORT_TIMEOUT_MS = 5000
    PLAY_INTERVAL_MS = 33
    TOPIC_PATTERN = re.compile(
        r"^[~]?/?[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*$")

    def __init__(self, editor, is_active=None, parent=None):
        super(PathsPanel, self).__init__(parent)
        self.editor = editor
        self._is_active_callback = is_active
        self._closed = False
        self._shutdown_started = False
        self._rviz = None
        self._send_publisher = None
        self._path_scale = 1.0
        self._next_route_id = 1
        self._routes = []
        self._saved_paths = ()
        self._full_file_path = None
        self._selected_route_id = None
        self._selected_waypoint_row = None
        self._rebuilding = False
        self._suppress_selection_change = False
        self._checkbox_previous_route_id = None

        self._preview_keys = ()
        self._preview_route_id = None
        self._preview_active = False
        self._preview_playing = False
        self._preview_held = False
        self._preview_elapsed = 0.0
        self._preview_duration = 0.0
        self._preview_start = 0.0

        self._import_token = None
        self._import_topic = None
        self._import_pending = False
        self._import_claimed = False
        self._import_subscriber = None
        self._import_lock = threading.Lock()

        self._play_timer = QtCore.QTimer(self)
        self._play_timer.setInterval(self.PLAY_INTERVAL_MS)
        self._play_timer.timeout.connect(self._on_play_tick)
        self._import_timeout_timer = QtCore.QTimer(self)
        self._import_timeout_timer.setSingleShot(True)
        self._import_timeout_timer.timeout.connect(self._on_import_timeout)
        self._import_message_received.connect(
            self._on_import_message, QtCore.Qt.QueuedConnection)

        self._build_ui()
        try:
            self.editor.frame_renamed.connect(self._on_frame_renamed)
        except Exception:
            pass
        self._apply_document((), None)

    ## UI construction ##
    def _build_ui(self):
        self.widget = QtWidgets.QWidget()
        self.widget.setObjectName("paths_panel")
        layout = QtWidgets.QVBoxLayout(self.widget)

        file_row = QtWidgets.QHBoxLayout()
        self.lab_file_name = QtWidgets.QLabel("Untitled - paths")
        self.lab_file_name.setObjectName("lab_paths_file_name")
        file_row.addWidget(self.lab_file_name)
        file_row.addStretch(1)
        self.btn_new = QtWidgets.QPushButton("New")
        self.btn_open = QtWidgets.QPushButton("Open...")
        self.btn_save = QtWidgets.QPushButton("Save")
        self.btn_save_as = QtWidgets.QPushButton("Save As...")
        self.btn_import = QtWidgets.QPushButton("Import ROS Trajectory...")
        for button in (self.btn_new, self.btn_open, self.btn_save,
                       self.btn_save_as, self.btn_import):
            file_row.addWidget(button)
        layout.addLayout(file_row)

        import_row = QtWidgets.QHBoxLayout()
        self.lab_import_status = QtWidgets.QLabel("")
        self.lab_import_status.setObjectName("lab_paths_import_status")
        self.lab_import_status.setWordWrap(True)
        import_row.addWidget(self.lab_import_status, 1)
        self.btn_cancel_import = QtWidgets.QPushButton("Cancel Import")
        self.btn_cancel_import.setEnabled(False)
        self.btn_cancel_import.setVisible(False)
        import_row.addWidget(self.btn_cancel_import)
        layout.addLayout(import_row)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        layout.addWidget(splitter, 1)

        left = QtWidgets.QWidget()
        left_layout = QtWidgets.QVBoxLayout(left)
        self.route_list = QtWidgets.QTableWidget(0, 3)
        self.route_list.setObjectName("route_list")
        self.route_list.setHorizontalHeaderLabels(["Show", "Name", "Type"])
        self.route_list.setSelectionBehavior(
            QtWidgets.QAbstractItemView.SelectRows)
        self.route_list.setSelectionMode(
            QtWidgets.QAbstractItemView.SingleSelection)
        self.route_list.setEditTriggers(
            QtWidgets.QAbstractItemView.NoEditTriggers)
        self.route_list.verticalHeader().setVisible(False)
        self.route_list.setColumnWidth(0, 55)
        self.route_list.setColumnWidth(1, 170)
        self.route_list.setColumnWidth(2, 110)
        self.route_list.viewport().installEventFilter(self)
        left_layout.addWidget(self.route_list, 1)
        route_buttons = QtWidgets.QHBoxLayout()
        self.btn_new_frame_path = QtWidgets.QPushButton("New Frame Path...")
        self.btn_new_cartesian_path = QtWidgets.QPushButton(
            "New Cartesian Trajectory...")
        self.btn_rename_path = QtWidgets.QPushButton("Rename...")
        self.btn_delete_path = QtWidgets.QPushButton("Delete")
        for button in (self.btn_new_frame_path,
                       self.btn_new_cartesian_path,
                       self.btn_rename_path, self.btn_delete_path):
            route_buttons.addWidget(button)
        left_layout.addLayout(route_buttons)
        splitter.addWidget(left)

        right = QtWidgets.QWidget()
        right_layout = QtWidgets.QVBoxLayout(right)
        splitter.addWidget(right)
        self.editor_stack = QtWidgets.QStackedWidget()
        right_layout.addWidget(self.editor_stack)

        empty_page = QtWidgets.QLabel("Select or create a path.")
        self.editor_stack.addWidget(empty_page)

        frames_page = QtWidgets.QWidget()
        frames_layout = QtWidgets.QVBoxLayout(frames_page)
        duration_row = QtWidgets.QHBoxLayout()
        duration_row.addWidget(QtWidgets.QLabel("Duration (s):"))
        self.duration_edit = QtWidgets.QLineEdit("6.0")
        self.duration_edit.setObjectName("duration_edit")
        duration_row.addWidget(self.duration_edit)
        duration_row.addStretch(1)
        frames_layout.addLayout(duration_row)
        self.waypoint_table = QtWidgets.QTableWidget(0, 3)
        self.waypoint_table.setObjectName("waypoint_table")
        self.waypoint_table.setHorizontalHeaderLabels(
            ["#", "Frame", "Status"])
        self.waypoint_table.setSelectionBehavior(
            QtWidgets.QAbstractItemView.SelectRows)
        self.waypoint_table.setSelectionMode(
            QtWidgets.QAbstractItemView.SingleSelection)
        self.waypoint_table.setEditTriggers(
            QtWidgets.QAbstractItemView.NoEditTriggers)
        self.waypoint_table.verticalHeader().setVisible(False)
        self.waypoint_table.setColumnWidth(0, 45)
        self.waypoint_table.setColumnWidth(1, 200)
        self.waypoint_table.setColumnWidth(2, 110)
        frames_layout.addWidget(self.waypoint_table, 1)
        waypoint_buttons = QtWidgets.QHBoxLayout()
        self.btn_add_frame = QtWidgets.QPushButton("Add Frame...")
        self.btn_replace_frame = QtWidgets.QPushButton("Replace Frame...")
        self.btn_remove_frame = QtWidgets.QPushButton("Remove")
        self.btn_move_up = QtWidgets.QPushButton("Move Up")
        self.btn_move_down = QtWidgets.QPushButton("Move Down")
        for button in (self.btn_add_frame, self.btn_replace_frame,
                       self.btn_remove_frame, self.btn_move_up,
                       self.btn_move_down):
            waypoint_buttons.addWidget(button)
        frames_layout.addLayout(waypoint_buttons)
        self.editor_stack.addWidget(frames_page)

        cartesian_page = QtWidgets.QWidget()
        cartesian_layout = QtWidgets.QVBoxLayout(cartesian_page)
        reference_row = QtWidgets.QHBoxLayout()
        self.lab_reference_frame = QtWidgets.QLabel(
            "Reference frame: world")
        self.lab_reference_frame.setObjectName("lab_reference_frame")
        reference_row.addWidget(self.lab_reference_frame)
        self.btn_choose_reference = QtWidgets.QPushButton(
            "Change Reference...")
        reference_row.addWidget(self.btn_choose_reference)
        self.lab_reference_status = QtWidgets.QLabel("")
        self.lab_reference_status.setObjectName("lab_reference_status")
        reference_row.addWidget(self.lab_reference_status, 1)
        cartesian_layout.addLayout(reference_row)
        self.sample_model = _SamplesTableModel(self)
        self.sample_table = QtWidgets.QTableView()
        self.sample_table.setObjectName("sample_table")
        self.sample_table.setModel(self.sample_model)
        self.sample_table.setSelectionBehavior(
            QtWidgets.QAbstractItemView.SelectRows)
        self.sample_table.setSelectionMode(
            QtWidgets.QAbstractItemView.SingleSelection)
        self.sample_table.setEditTriggers(
            QtWidgets.QAbstractItemView.NoEditTriggers)
        self.sample_table.verticalHeader().setVisible(False)
        header = self.sample_table.horizontalHeader()
        header.setSectionResizeMode(
            QtWidgets.QHeaderView.Interactive)
        self.sample_table.setColumnWidth(0, 90)
        self.sample_table.setColumnWidth(1, 150)
        self.sample_table.setColumnWidth(2, 190)
        self.sample_table.setColumnWidth(3, 150)
        cartesian_layout.addWidget(self.sample_table, 1)
        sample_buttons = QtWidgets.QHBoxLayout()
        self.btn_add_sample = QtWidgets.QPushButton("Add Sample...")
        self.btn_edit_sample = QtWidgets.QPushButton("Edit Sample...")
        self.btn_remove_sample = QtWidgets.QPushButton("Remove Sample")
        for button in (self.btn_add_sample, self.btn_edit_sample,
                       self.btn_remove_sample):
            sample_buttons.addWidget(button)
        cartesian_layout.addLayout(sample_buttons)
        self.editor_stack.addWidget(cartesian_page)

        preview_layout = QtWidgets.QHBoxLayout()
        self.btn_play = QtWidgets.QPushButton("Play")
        self.btn_pause = QtWidgets.QPushButton("Pause")
        self.btn_stop = QtWidgets.QPushButton("Stop")
        self.btn_loop = QtWidgets.QPushButton("Loop")
        self.btn_loop.setCheckable(True)
        self.btn_publish = QtWidgets.QPushButton("Publish Path")
        self.btn_publish.setObjectName("btn_publish_path")
        self.btn_publish.setToolTip(
            "Publish the selected path on {}".format(SEND_TOPIC))
        self.lab_preview_time = QtWidgets.QLabel("0.00 / 0.00 s")
        self.lab_preview_time.setObjectName("lab_preview_time")
        self.lab_feed_forward = QtWidgets.QLabel("Feed-forward: 0.00 m/s")
        self.lab_feed_forward.setObjectName("lab_feed_forward")
        self.lab_feed_forward.setVisible(False)
        for widget in (self.btn_play, self.btn_pause, self.btn_stop,
                       self.btn_loop, self.btn_publish,
                       self.lab_preview_time, self.lab_feed_forward):
            preview_layout.addWidget(widget)
        preview_layout.addStretch(1)
        right_layout.addLayout(preview_layout)
        self.lab_preview_message = QtWidgets.QLabel("")
        self.lab_preview_message.setObjectName("lab_preview_message")
        self.lab_preview_message.setWordWrap(True)
        right_layout.addWidget(self.lab_preview_message)

        ## Connections ##
        self.btn_new.clicked.connect(self.new_document)
        self.btn_open.clicked.connect(self.open_document)
        self.btn_save.clicked.connect(self.save)
        self.btn_save_as.clicked.connect(self.save_as)
        self.btn_import.clicked.connect(self.begin_ros_import)
        self.btn_cancel_import.clicked.connect(self.cancel_ros_import)
        self.btn_new_frame_path.clicked.connect(self.new_frame_path)
        self.btn_new_cartesian_path.clicked.connect(
            self.new_cartesian_path)
        self.btn_rename_path.clicked.connect(self.rename_path)
        self.btn_delete_path.clicked.connect(self.delete_path)
        self.route_list.currentCellChanged.connect(
            self._on_route_selection_changed)
        self.route_list.itemChanged.connect(self._on_route_item_changed)
        self.duration_edit.editingFinished.connect(self._duration_edited)
        self.waypoint_table.currentCellChanged.connect(
            self._on_waypoint_selection_changed)
        self.btn_add_frame.clicked.connect(self.add_frame_waypoint)
        self.btn_replace_frame.clicked.connect(self.replace_frame_waypoint)
        self.btn_remove_frame.clicked.connect(self.remove_frame_waypoint)
        self.btn_move_up.clicked.connect(
            lambda: self.move_frame_waypoint(-1))
        self.btn_move_down.clicked.connect(
            lambda: self.move_frame_waypoint(1))
        self.btn_choose_reference.clicked.connect(self.choose_reference)
        self.sample_table.selectionModel().currentRowChanged.connect(
            self._on_sample_selection_changed)
        self.btn_add_sample.clicked.connect(self.add_sample)
        self.btn_edit_sample.clicked.connect(self.edit_sample)
        self.btn_remove_sample.clicked.connect(self.remove_sample)
        self.btn_play.clicked.connect(self.play)
        self.btn_pause.clicked.connect(self.pause)
        self.btn_stop.clicked.connect(self.stop)
        self.btn_publish.clicked.connect(self.publish_selected_path)
        self._update_controls()

    def get_widget(self):
        return self.widget

    def start(self):
        if self._rviz is not None or self._closed:
            return
        rviz = PathsRviz()
        try:
            send_publisher = rospy.Publisher(
                SEND_TOPIC, MultiDOFJointTrajectory, queue_size=1,
                latch=True)
        except Exception:
            rviz.close()
            raise
        self._rviz = rviz
        self._send_publisher = send_publisher
        rviz.set_scale(self._path_scale)
        self._load_startup_paths()

    def _load_startup_paths(self):
        try:
            filename = rospy.get_param('~paths_file', '')
        except Exception:
            filename = ''
        if not isinstance(filename, str) or not filename.strip():
            return
        filename = os.path.expanduser(filename.strip())
        try:
            paths = read_paths(filename)
        except Exception as error:
            message = "Failed to load paths file '{}': {}".format(
                filename, error)
            rospy.logerr(message)
            self.lab_import_status.setText(message)
            return
        self._apply_document(paths, filename)

    def set_path_scale(self, scale):
        """Set the RViz path marker scale and apply it to live markers."""
        self._path_scale = clamp_path_scale(scale)
        if self._rviz is not None:
            self._rviz.set_scale(self._path_scale)

    def send_path(self, name):
        """Publish the named loaded path as a world-frame trajectory."""
        if not isinstance(name, str) or not name.strip():
            return {
                'success': False,
                'message': "Path name must not be empty",
                'name': "", 'kind': "", 'topic': SEND_TOPIC,
            }
        name = name.strip()
        route = None
        for candidate in self._routes:
            if candidate.path.name == name:
                route = candidate
                break
        if route is None:
            return {
                'success': False,
                'message': "Path not found: '{}'".format(name),
                'name': name, 'kind': "", 'topic': SEND_TOPIC,
            }
        if self._send_publisher is None:
            return {
                'success': False,
                'message': "Path publish topic is not available",
                'name': name, 'kind': route.path.kind,
                'topic': SEND_TOPIC,
            }
        path = route.path
        try:
            if isinstance(path, FramePath):
                poses = resolve_path_frames(
                    self.editor, list(path.waypoints))
                keys = build_preview(path, poses)
            elif isinstance(path, CartesianPath):
                poses = resolve_path_frames(
                    self.editor, [path.reference_frame])
                keys = build_preview(path, poses)
            else:
                raise ValueError(
                    "Unknown path type: {!r}".format(path))
            message = trajectory_from_preview(path, keys)
            self._send_publisher.publish(message)
        except Exception as error:
            return {
                'success': False,
                'message': str(error),
                'name': path.name, 'kind': path.kind,
                'topic': SEND_TOPIC,
            }
        return {
            'success': True,
            'message': "Sent '{}' on {}".format(path.name, SEND_TOPIC),
            'name': path.name,
            'kind': path.kind,
            'topic': SEND_TOPIC,
        }

    def publish_selected_path(self):
        route = self._selected_route()
        if route is None:
            self.lab_preview_message.setText(
                "Select a path to publish")
            return False
        result = self.send_path(route.path.name)
        self.lab_preview_message.setText(result.get('message', ''))
        return bool(result.get('success', False))

    ## Document state helpers ##
    def _current_paths(self):
        return tuple(route.path for route in self._routes)

    def is_dirty(self):
        return self._current_paths() != self._saved_paths

    def _selected_route(self):
        for route in self._routes:
            if route.route_id == self._selected_route_id:
                return route
        return None

    def _route_by_id(self, route_id):
        for route in self._routes:
            if route.route_id == route_id:
                return route
        return None

    def _unique_name(self, base):
        existing = {route.path.name for route in self._routes}
        if base not in existing:
            return base
        suffix = 2
        while "{} ({})".format(base, suffix) in existing:
            suffix += 1
        return "{} ({})".format(base, suffix)

    def _update_file_label(self):
        if self._full_file_path:
            name = os.path.basename(self._full_file_path)
        else:
            name = "Untitled"
        suffix = " *" if self.is_dirty() else ""
        self.lab_file_name.setText("{}{} - paths".format(name, suffix))

    def _paths_tab_active(self):
        if self._is_active_callback is None:
            return True
        try:
            return bool(self._is_active_callback())
        except Exception:
            return True

    def _new_route(self, path, checked=True):
        route = _Route(self._next_route_id, path, checked)
        self._next_route_id += 1
        return route

    def _apply_document(self, paths, file_path):
        self.cancel_ros_import(silent=True)
        self._stop_preview(clear=True)
        self._routes = []
        for index, path in enumerate(paths):
            self._routes.append(self._new_route(path, checked=(index == 0)))
        self._full_file_path = file_path
        self._saved_paths = tuple(paths)
        self._selected_route_id = (
            self._routes[0].route_id if self._routes else None)
        self._selected_waypoint_row = None
        self._rebuild_route_list()
        self._load_selected_editor()
        self._update_file_label()
        self._update_controls()
        self.refresh()
        if self._rviz is not None:
            self._rviz.set_preview(None)

    def _rebuild_route_list(self):
        self._rebuilding = True
        try:
            self.route_list.blockSignals(True)
            self.route_list.clearContents()
            self.route_list.setRowCount(len(self._routes))
            selected_row = -1
            for row, route in enumerate(self._routes):
                show_item = QtWidgets.QTableWidgetItem("")
                show_item.setFlags(
                    QtCore.Qt.ItemIsUserCheckable |
                    QtCore.Qt.ItemIsEnabled |
                    QtCore.Qt.ItemIsSelectable)
                show_item.setCheckState(
                    QtCore.Qt.Checked if route.checked
                    else QtCore.Qt.Unchecked)
                self.route_list.setItem(row, 0, show_item)

                name_item = QtWidgets.QTableWidgetItem(route.name)
                name_item.setFlags(
                    QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable)
                color = route.color
                pixmap = QtGui.QPixmap(16, 16)
                pixmap.fill(QtGui.QColor(
                    int(round(color[0] * 255)),
                    int(round(color[1] * 255)),
                    int(round(color[2] * 255))))
                name_item.setIcon(QtGui.QIcon(pixmap))
                self.route_list.setItem(row, 1, name_item)

                type_name = (
                    "Cartesian" if isinstance(route.path, CartesianPath)
                    else "Frames")
                type_item = QtWidgets.QTableWidgetItem(type_name)
                type_item.setFlags(
                    QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable)
                self.route_list.setItem(row, 2, type_item)
                if route.route_id == self._selected_route_id:
                    selected_row = row
            if selected_row >= 0:
                self.route_list.setCurrentCell(selected_row, 1)
            else:
                self.route_list.setCurrentCell(-1, -1)
                self.route_list.clearSelection()
            self.route_list.blockSignals(False)
        finally:
            self._rebuilding = False

    def _load_selected_editor(self):
        route = self._selected_route()
        self._selected_waypoint_row = None
        if route is None:
            self.editor_stack.setCurrentIndex(0)
        elif isinstance(route.path, FramePath):
            self.editor_stack.setCurrentIndex(1)
            self.duration_edit.blockSignals(True)
            try:
                self.duration_edit.setText(
                    _format_number(route.path.duration_s))
            finally:
                self.duration_edit.blockSignals(False)
            self._populate_waypoint_table(route)
        elif isinstance(route.path, CartesianPath):
            self.editor_stack.setCurrentIndex(2)
            self.sample_model.set_samples(route.path.samples)
            self.lab_reference_frame.setText(
                "Reference frame: {}".format(route.path.reference_frame))
            self.lab_reference_status.setText("")
            self.sample_table.clearSelection()
        self._update_controls()

    def _populate_waypoint_table(self, route):
        self._rebuilding = True
        try:
            self.waypoint_table.blockSignals(True)
            self.waypoint_table.clearContents()
            waypoints = route.path.waypoints
            self.waypoint_table.setRowCount(len(waypoints))
            for row, waypoint in enumerate(waypoints):
                number = QtWidgets.QTableWidgetItem(str(row + 1))
                name = QtWidgets.QTableWidgetItem(waypoint)
                status = QtWidgets.QTableWidgetItem("")
                for item in (number, name, status):
                    item.setFlags(
                        QtCore.Qt.ItemIsEnabled |
                        QtCore.Qt.ItemIsSelectable)
                self.waypoint_table.setItem(row, 0, number)
                self.waypoint_table.setItem(row, 1, name)
                self.waypoint_table.setItem(row, 2, status)
            if self._selected_waypoint_row is not None and \
                    0 <= self._selected_waypoint_row < len(waypoints):
                self.waypoint_table.setCurrentCell(
                    self._selected_waypoint_row, 1)
            else:
                self._selected_waypoint_row = None
                self.waypoint_table.setCurrentCell(-1, -1)
            self.waypoint_table.blockSignals(False)
        finally:
            self._rebuilding = False

    def _select_waypoint_row(self, row):
        count = self.waypoint_table.rowCount()
        if row is None or row < 0 or row >= count:
            self._selected_waypoint_row = None
            self.waypoint_table.blockSignals(True)
            self.waypoint_table.setCurrentCell(-1, -1)
            self.waypoint_table.clearSelection()
            self.waypoint_table.blockSignals(False)
        else:
            self._selected_waypoint_row = row
            self.waypoint_table.blockSignals(True)
            self.waypoint_table.setCurrentCell(row, 1)
            self.waypoint_table.blockSignals(False)
        self._update_controls()

    def _select_sample_row(self, row):
        count = self.sample_model.rowCount()
        if row is None or row < 0 or row >= count:
            self.sample_table.clearSelection()
            self.sample_table.setCurrentIndex(QtCore.QModelIndex())
        else:
            self.sample_table.selectRow(row)
        self._update_controls()

    ## File actions ##
    def _ok_to_replace(self):
        if not self.is_dirty():
            return True
        reply = QtWidgets.QMessageBox.warning(
            self.widget, "paths editor",
            "The paths file has been modified.\n"
            "Do you want to save your changes?",
            QtWidgets.QMessageBox.Yes |
            QtWidgets.QMessageBox.No |
            QtWidgets.QMessageBox.Cancel,
            QtWidgets.QMessageBox.Yes)
        if reply == QtWidgets.QMessageBox.Yes:
            return bool(self.save())
        if reply == QtWidgets.QMessageBox.Cancel:
            return False
        return True

    def new_document(self):
        if self._closed:
            return
        if not self._ok_to_replace():
            return
        self._apply_document((), None)

    def open_document(self):
        if self._closed:
            return
        if not self._ok_to_replace():
            return
        start_folder = ""
        try:
            settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')
            start_folder = settings.value('paths_last_folder', '') or ''
        except Exception:
            start_folder = ""
        file_name, _ = QtWidgets.QFileDialog.getOpenFileName(
            self.widget, "Select a paths file to open", start_folder,
            "YAML files (*.yaml *.yml)")
        if not file_name:
            return
        try:
            paths = read_paths(file_name)
        except Exception as error:
            QtWidgets.QMessageBox.warning(
                self.widget, "Open failed", str(error))
            return
        self._apply_document(paths, file_name)
        try:
            settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')
            settings.setValue(
                'paths_last_folder', os.path.dirname(file_name))
            settings.sync()
        except Exception:
            pass

    def save(self):
        if not self._full_file_path:
            return self.save_as()
        return self.save_file(self._full_file_path)

    def save_as(self):
        start_path = self._full_file_path or ""
        if not start_path:
            try:
                settings = QtCore.QSettings(
                    'rqt_frame_editor', 'frame_editor')
                start_path = settings.value('paths_last_folder', '') or ""
            except Exception:
                start_path = ""
        file_name, _ = QtWidgets.QFileDialog.getSaveFileName(
            self.widget, "Save paths file", start_path,
            "YAML files (*.yaml)")
        if not file_name:
            return False
        if os.path.splitext(file_name)[1] == "":
            file_name += ".yaml"
        return self.save_file(file_name)

    def save_file(self, file_name):
        try:
            write_paths(file_name, self._current_paths())
        except Exception as error:
            QtWidgets.QMessageBox.warning(
                self.widget, "Save failed", str(error))
            return False
        self._full_file_path = file_name
        self._saved_paths = self._current_paths()
        self._update_file_label()
        try:
            settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')
            settings.setValue(
                'paths_last_folder', os.path.dirname(file_name))
            settings.sync()
        except Exception:
            pass
        return True

    ## Route list ##
    def eventFilter(self, obj, event):
        try:
            viewport = self.route_list.viewport()
        except RuntimeError:
            return False
        if obj is viewport:
            if event.type() == QtCore.QEvent.MouseButtonPress:
                index = self.route_list.indexAt(event.pos())
                if index.isValid() and index.column() == 0:
                    self._suppress_selection_change = True
                    self._checkbox_previous_route_id = (
                        self._selected_route_id)
            elif event.type() == QtCore.QEvent.MouseButtonRelease and \
                    self._suppress_selection_change:
                QtCore.QTimer.singleShot(
                    0, self._finish_checkbox_click)
        return super(PathsPanel, self).eventFilter(obj, event)

    def _finish_checkbox_click(self):
        if not self._suppress_selection_change:
            return
        self._suppress_selection_change = False
        previous_id = self._checkbox_previous_route_id
        self._checkbox_previous_route_id = None
        previous_row = -1
        for row, route in enumerate(self._routes):
            if route.route_id == previous_id:
                previous_row = row
                break
        self.route_list.blockSignals(True)
        try:
            if previous_row >= 0:
                self.route_list.setCurrentCell(previous_row, 1)
            else:
                self.route_list.setCurrentCell(-1, -1)
                self.route_list.clearSelection()
        finally:
            self.route_list.blockSignals(False)

    def _on_route_item_changed(self, item):
        if self._rebuilding:
            return
        if item.column() != 0:
            return
        row = item.row()
        if row < 0 or row >= len(self._routes):
            return
        route = self._routes[row]
        checked = item.checkState() == QtCore.Qt.Checked
        if route.checked != checked:
            route.checked = checked
            self.refresh()

    def _on_route_selection_changed(
            self, current_row, current_column, previous_row, previous_column):
        if self._rebuilding or self._suppress_selection_change:
            return
        route = None
        if 0 <= current_row < len(self._routes):
            route = self._routes[current_row]
        route_id = route.route_id if route is not None else None
        if route_id == self._selected_route_id:
            return
        self._stop_preview(clear=True)
        self._selected_route_id = route_id
        self.lab_preview_message.setText("")
        self._load_selected_editor()
        self.refresh()

    def _row_for_route(self, route):
        for row, candidate in enumerate(self._routes):
            if candidate is route:
                return row
        return -1

    def _replace_route_path(self, route, new_path):
        if route is None:
            return
        route.path = new_path
        if self._preview_active and self._preview_route_id == route.route_id:
            self._stop_preview(clear=True)
        self._update_file_label()
        self.refresh()

    def new_frame_path(self):
        if self._closed:
            return
        path = FramePath(self._unique_name("New path"), (), 6.0)
        route = self._new_route(path, checked=True)
        self._routes.append(route)
        self._selected_route_id = route.route_id
        self._rebuild_route_list()
        self._load_selected_editor()
        self._update_file_label()
        self.refresh()

    def new_cartesian_path(self):
        if self._closed:
            return
        path = CartesianPath(
            self._unique_name("New trajectory"), "world", ())
        route = self._new_route(path, checked=True)
        self._routes.append(route)
        self._selected_route_id = route.route_id
        self._rebuild_route_list()
        self._load_selected_editor()
        self._update_file_label()
        self.refresh()

    def rename_path(self):
        route = self._selected_route()
        if route is None:
            return
        current = route.path.name
        text, accepted = QtWidgets.QInputDialog.getText(
            self.widget, "Rename Path", "Name:", text=current)
        if not accepted:
            return
        name = text.strip()
        if not name:
            QtWidgets.QMessageBox.warning(
                self.widget, "Invalid name",
                "Path name must not be empty.")
            return
        if any(other is not route and other.path.name == name
               for other in self._routes):
            QtWidgets.QMessageBox.warning(
                self.widget, "Invalid name",
                "A path named '{}' already exists.".format(name))
            return
        if name == current:
            return
        if isinstance(route.path, FramePath):
            new_path = FramePath(
                name, route.path.waypoints, route.path.duration_s)
        else:
            new_path = CartesianPath(
                name, route.path.reference_frame, route.path.samples)
        self._replace_route_path(route, new_path)
        self._rebuild_route_list()

    def delete_path(self):
        route = self._selected_route()
        if route is None:
            return
        reply = QtWidgets.QMessageBox.question(
            self.widget, "Delete Path",
            "Delete path '{}'?".format(route.path.name),
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No)
        if reply != QtWidgets.QMessageBox.Yes:
            return
        index = self._row_for_route(route)
        if self._preview_active and self._preview_route_id == route.route_id:
            self._stop_preview(clear=True)
        self._routes.remove(route)
        if self._routes:
            if index >= len(self._routes):
                index = len(self._routes) - 1
            self._selected_route_id = self._routes[index].route_id
        else:
            self._selected_route_id = None
        self._selected_waypoint_row = None
        self._rebuild_route_list()
        self._load_selected_editor()
        self._update_file_label()
        self.refresh()

    ## Frame path editing ##
    def _candidate_frame_names(self):
        names = {"world"}
        try:
            names.update(str(name) for name in self.editor.frames.keys())
        except Exception:
            pass
        try:
            tf_dict = self.editor.tf_dict()
        except Exception:
            tf_dict = {}
        if isinstance(tf_dict, dict):
            for child, entry in tf_dict.items():
                if isinstance(child, str) and child:
                    names.add(child)
                if isinstance(entry, dict):
                    parent = entry.get("parent")
                    if isinstance(parent, str) and parent:
                        names.add(parent)
        return sorted(names)

    def _pick_frame_name(self, title, current=""):
        dialog = _FramePickerDialog(
            self.widget, title, self._candidate_frame_names(), current)
        if dialog.exec_() != QtWidgets.QDialog.Accepted:
            return None
        return dialog.selected_name()

    def add_frame_waypoint(self):
        route = self._selected_route()
        if route is None or not isinstance(route.path, FramePath):
            return
        name = self._pick_frame_name("Add Frame")
        if name is None:
            return
        waypoints = route.path.waypoints + (name,)
        new_path = FramePath(
            route.path.name, waypoints, route.path.duration_s)
        self._replace_route_path(route, new_path)
        self._populate_waypoint_table(route)
        self._select_waypoint_row(len(waypoints) - 1)

    def replace_frame_waypoint(self):
        route = self._selected_route()
        if route is None or not isinstance(route.path, FramePath):
            return
        row = self._selected_waypoint_row
        if row is None or row < 0 or row >= len(route.path.waypoints):
            return
        current = route.path.waypoints[row]
        name = self._pick_frame_name("Replace Frame", current)
        if name is None or name == current:
            return
        waypoints = list(route.path.waypoints)
        waypoints[row] = name
        new_path = FramePath(
            route.path.name, tuple(waypoints), route.path.duration_s)
        self._replace_route_path(route, new_path)
        self._populate_waypoint_table(route)
        self._select_waypoint_row(row)

    def remove_frame_waypoint(self):
        route = self._selected_route()
        if route is None or not isinstance(route.path, FramePath):
            return
        row = self._selected_waypoint_row
        if row is None or row < 0 or row >= len(route.path.waypoints):
            return
        waypoints = list(route.path.waypoints)
        del waypoints[row]
        new_path = FramePath(
            route.path.name, tuple(waypoints), route.path.duration_s)
        self._replace_route_path(route, new_path)
        self._populate_waypoint_table(route)
        if waypoints:
            self._select_waypoint_row(min(row, len(waypoints) - 1))
        else:
            self._select_waypoint_row(None)

    def move_frame_waypoint(self, direction):
        route = self._selected_route()
        if route is None or not isinstance(route.path, FramePath):
            return
        row = self._selected_waypoint_row
        waypoints = list(route.path.waypoints)
        if row is None or row < 0 or row >= len(waypoints):
            return
        target = row + direction
        if target < 0 or target >= len(waypoints):
            return
        waypoints[row], waypoints[target] = (
            waypoints[target], waypoints[row])
        new_path = FramePath(
            route.path.name, tuple(waypoints), route.path.duration_s)
        self._replace_route_path(route, new_path)
        self._populate_waypoint_table(route)
        self._select_waypoint_row(target)

    def _duration_edited(self):
        if self._rebuilding:
            return
        route = self._selected_route()
        if route is None or not isinstance(route.path, FramePath):
            return
        old = route.path.duration_s
        try:
            value = _parse_number(self.duration_edit.text(), "Duration")
            if value <= 0.0:
                raise ValueError("Duration must be positive")
        except ValueError:
            self.duration_edit.setText(_format_number(old))
            return
        if value == old:
            self.duration_edit.setText(_format_number(old))
            return
        self.duration_edit.setText(_format_number(value))
        new_path = FramePath(
            route.path.name, route.path.waypoints, value)
        self._replace_route_path(route, new_path)

    ## Cartesian path editing ##
    def choose_reference(self):
        route = self._selected_route()
        if route is None or not isinstance(route.path, CartesianPath):
            return
        current = route.path.reference_frame
        name = self._pick_frame_name(
            "Choose Reference Frame", current)
        if name is None or name == current:
            return
        if not route.path.samples:
            new_path = CartesianPath(
                route.path.name, name, route.path.samples)
            self._replace_route_path(route, new_path)
            self._load_selected_editor()
            return
        mode = self._ask_reference_mode(name)
        if mode is None:
            return
        if mode == "absolute":
            poses = resolve_path_frames(self.editor, [current, name])
            if poses.get(current) is None or poses.get(name) is None:
                missing = current if poses.get(current) is None else name
                QtWidgets.QMessageBox.warning(
                    self.widget, "Change Reference Frame",
                    "Cannot keep the absolute pose: reference frame '{}' "
                    "is missing a transform. The reference was not "
                    "changed.".format(missing))
                return
            try:
                samples = rebase_cartesian_samples(
                    route.path.samples, poses[current], poses[name])
            except ValueError as error:
                QtWidgets.QMessageBox.warning(
                    self.widget, "Change Reference Frame",
                    "Cannot keep the absolute pose: {}".format(error))
                return
        else:
            samples = route.path.samples
        new_path = CartesianPath(route.path.name, name, samples)
        self._replace_route_path(route, new_path)
        self._load_selected_editor()

    def _ask_reference_mode(self, name):
        dialog = QtWidgets.QMessageBox(self.widget)
        dialog.setWindowTitle("Change Reference Frame")
        dialog.setInformativeText(
            "Reference frame '{}' is about to become '{}'.\n\n"
            "Keep relative: the position, orientation and velocity "
            "numbers stay unchanged and are interpreted in the new "
            "frame.\n"
            "Keep absolute: every sample is transformed so the pose and "
            "velocity in world stay unchanged.".format(
                self._selected_route().path.reference_frame, name))
        relative = dialog.addButton(
            "Keep relative", QtWidgets.QMessageBox.AcceptRole)
        absolute = dialog.addButton(
            "Keep absolute", QtWidgets.QMessageBox.AcceptRole)
        cancel = dialog.addButton(
            "Cancel", QtWidgets.QMessageBox.RejectRole)
        dialog.setDefaultButton(relative)
        dialog.exec_()
        clicked = dialog.clickedButton()
        if clicked is relative:
            return "relative"
        if clicked is absolute:
            return "absolute"
        if clicked is cancel or clicked is None:
            return None
        return "relative"

    def _selected_sample_row(self):
        index = self.sample_table.currentIndex()
        if not index.isValid():
            return None
        row = index.row()
        if 0 <= row < self.sample_model.rowCount():
            return row
        return None

    def add_sample(self):
        route = self._selected_route()
        if route is None or not isinstance(route.path, CartesianPath):
            return
        samples = route.path.samples
        if samples:
            last = samples[-1]
            initial = CartesianSample(
                last.time_s + 1.0, last.position, last.orientation,
                last.velocity)
            previous_time = last.time_s
        else:
            initial = CartesianSample(
                0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0),
                (0.0, 0.0, 0.0))
            previous_time = None
        dialog = _SampleDialog(
            self.widget, "Add Sample", initial, previous_time, None)
        if dialog.exec_() != QtWidgets.QDialog.Accepted:
            return
        sample = dialog.selected_sample()
        if sample is None:
            return
        new_samples = samples + (sample,)
        new_path = CartesianPath(
            route.path.name, route.path.reference_frame, new_samples)
        route.path = new_path
        if self._preview_active and self._preview_route_id == route.route_id:
            self._stop_preview(clear=True)
        self.sample_model.append_row(len(samples), new_samples)
        self._update_file_label()
        self._select_sample_row(len(new_samples) - 1)
        self.refresh()

    def edit_sample(self):
        route = self._selected_route()
        if route is None or not isinstance(route.path, CartesianPath):
            return
        row = self._selected_sample_row()
        samples = route.path.samples
        if row is None or row < 0 or row >= len(samples):
            return
        sample = samples[row]
        previous_time = samples[row - 1].time_s if row > 0 else None
        next_time = (
            samples[row + 1].time_s if row + 1 < len(samples) else None)
        dialog = _SampleDialog(
            self.widget, "Edit Sample", sample, previous_time, next_time)
        if dialog.exec_() != QtWidgets.QDialog.Accepted:
            return
        updated = dialog.selected_sample()
        if updated is None:
            return
        new_samples = list(samples)
        new_samples[row] = updated
        new_samples = tuple(new_samples)
        new_path = CartesianPath(
            route.path.name, route.path.reference_frame, new_samples)
        route.path = new_path
        if self._preview_active and self._preview_route_id == route.route_id:
            self._stop_preview(clear=True)
        self.sample_model.replace_row(row, new_samples)
        self._update_file_label()
        self._select_sample_row(row)
        self.refresh()

    def remove_sample(self):
        route = self._selected_route()
        if route is None or not isinstance(route.path, CartesianPath):
            return
        row = self._selected_sample_row()
        samples = route.path.samples
        if row is None or row < 0 or row >= len(samples):
            return
        remaining = samples[:row] + samples[row + 1:]
        new_path = CartesianPath(
            route.path.name, route.path.reference_frame, remaining)
        route.path = new_path
        if self._preview_active and self._preview_route_id == route.route_id:
            self._stop_preview(clear=True)
        self.sample_model.remove_row(row, remaining)
        self._update_file_label()
        if remaining:
            self._select_sample_row(min(row, len(remaining) - 1))
        else:
            self._select_sample_row(None)
        self.refresh()

    ## Rename bridge ##
    def _on_frame_renamed(self, from_name, to_name):
        if self._closed or not from_name or from_name == to_name:
            return
        changed_routes = []
        for route in self._routes:
            path = route.path
            if isinstance(path, FramePath):
                if from_name in path.waypoints:
                    waypoints = tuple(
                        to_name if waypoint == from_name else waypoint
                        for waypoint in path.waypoints)
                    route.path = FramePath(
                        path.name, waypoints, path.duration_s)
                    changed_routes.append(route)
            elif isinstance(path, CartesianPath):
                if path.reference_frame == from_name:
                    route.path = CartesianPath(
                        path.name, to_name, path.samples)
                    changed_routes.append(route)
        if not changed_routes:
            return
        if self._preview_active and any(
                route.route_id == self._preview_route_id
                for route in changed_routes):
            self._stop_preview(clear=True)
        selected = self._selected_route()
        if selected in changed_routes:
            if isinstance(selected.path, FramePath):
                row = self._selected_waypoint_row
                self._populate_waypoint_table(selected)
                if row is not None:
                    self._select_waypoint_row(row)
            else:
                self.lab_reference_frame.setText(
                    "Reference frame: {}".format(
                        selected.path.reference_frame))
        self._update_file_label()
        self.refresh()

    ## Preview ##
    def _on_waypoint_selection_changed(
            self, current_row, current_column, previous_row, previous_column):
        if self._rebuilding:
            return
        if current_row >= 0 and current_row < self.waypoint_table.rowCount():
            self._selected_waypoint_row = current_row
        else:
            self._selected_waypoint_row = None
        self._update_controls()

    def _on_sample_selection_changed(self, current, previous):
        self._update_controls()

    def _update_controls(self):
        route = self._selected_route()
        frame_route = route is not None and isinstance(
            route.path, FramePath)
        cartesian_route = route is not None and isinstance(
            route.path, CartesianPath)
        has_target = False
        if frame_route:
            has_target = len(route.path.waypoints) >= 1
        elif cartesian_route:
            has_target = len(route.path.samples) >= 1
        self.btn_play.setEnabled(has_target)
        self.btn_publish.setEnabled(has_target)
        self.btn_pause.setEnabled(
            self._preview_active and self._preview_playing)
        self.btn_stop.setEnabled(
            self._preview_active or self._preview_playing)
        self.lab_feed_forward.setVisible(cartesian_route)
        if not cartesian_route and not self._preview_active:
            self.lab_feed_forward.setText("Feed-forward: 0.00 m/s")
        elif cartesian_route and not self._preview_active:
            self.lab_feed_forward.setText("Feed-forward: 0.00 m/s")

        self.btn_rename_path.setEnabled(route is not None)
        self.btn_delete_path.setEnabled(route is not None)

        if frame_route:
            count = len(route.path.waypoints)
            row = self._selected_waypoint_row
            valid = row is not None and 0 <= row < count
            self.btn_add_frame.setEnabled(True)
            self.btn_replace_frame.setEnabled(valid)
            self.btn_remove_frame.setEnabled(valid)
            self.btn_move_up.setEnabled(valid and row > 0)
            self.btn_move_down.setEnabled(valid and row < count - 1)
        else:
            self.btn_add_frame.setEnabled(False)
            self.btn_replace_frame.setEnabled(False)
            self.btn_remove_frame.setEnabled(False)
            self.btn_move_up.setEnabled(False)
            self.btn_move_down.setEnabled(False)

        if cartesian_route:
            sample_row = self._selected_sample_row()
            count = len(route.path.samples)
            valid = sample_row is not None and 0 <= sample_row < count
            self.btn_add_sample.setEnabled(True)
            self.btn_edit_sample.setEnabled(valid)
            self.btn_remove_sample.setEnabled(valid)
        else:
            self.btn_add_sample.setEnabled(False)
            self.btn_edit_sample.setEnabled(False)
            self.btn_remove_sample.setEnabled(False)

    def _emit_preview(self, elapsed):
        if not self._preview_keys:
            return
        position, orientation, velocity = sample_preview(
            self._preview_keys, elapsed)
        if self._rviz is not None:
            self._rviz.set_preview((position, orientation), velocity)
        self.lab_preview_time.setText(
            "{:.2f} / {:.2f} s".format(
                elapsed, self._preview_duration))
        route = self._selected_route()
        if route is not None and isinstance(route.path, CartesianPath):
            speed = 0.0
            if velocity is not None:
                speed = math.sqrt(
                    sum(float(component) ** 2 for component in velocity))
            self.lab_feed_forward.setText(
                "Feed-forward: {:.2f} m/s".format(speed))

    def play(self):
        if self._closed:
            return
        if self._preview_active and not self._preview_playing and \
                not self._preview_held:
            self._preview_start = (
                time.monotonic() - self._preview_elapsed)
            self._preview_playing = True
            self.lab_preview_message.setText("")
            self._play_timer.start()
            self._update_controls()
            return
        route = self._selected_route()
        if route is None:
            self.lab_preview_message.setText("Select a path to preview")
            return
        path = route.path
        try:
            if isinstance(path, FramePath):
                poses = resolve_path_frames(
                    self.editor, list(path.waypoints))
                keys = build_preview(path, poses)
            elif isinstance(path, CartesianPath):
                poses = resolve_path_frames(
                    self.editor, [path.reference_frame])
                keys = build_preview(path, poses)
            else:
                raise ValueError("Unknown path type")
        except ValueError as error:
            self.lab_preview_message.setText(str(error))
            return
        self.lab_preview_message.setText("")
        self._preview_keys = keys
        self._preview_route_id = route.route_id
        self._preview_duration = float(keys[-1][0])
        self._preview_elapsed = 0.0
        self._preview_active = True
        self._preview_playing = True
        self._preview_held = False
        self._preview_start = time.monotonic()
        self._play_timer.start()
        self._emit_preview(0.0)
        self._update_controls()

    def pause(self):
        if not self._preview_active or not self._preview_playing:
            return
        elapsed = time.monotonic() - self._preview_start
        duration = self._preview_duration
        if self.btn_loop.isChecked() and duration > 0.0:
            elapsed = elapsed % duration
        elif elapsed >= duration:
            elapsed = duration
            self._preview_held = True
        self._preview_elapsed = elapsed
        self._preview_playing = False
        self._play_timer.stop()
        self._emit_preview(elapsed)
        self._update_controls()

    def _on_play_tick(self):
        if not self._preview_active or not self._preview_playing:
            return
        elapsed = time.monotonic() - self._preview_start
        duration = self._preview_duration
        if self.btn_loop.isChecked():
            if duration > 0.0:
                elapsed = elapsed % duration
            else:
                elapsed = 0.0
        elif elapsed >= duration:
            elapsed = duration
            self._preview_elapsed = duration
            self._preview_playing = False
            self._preview_held = True
            self._play_timer.stop()
            self._emit_preview(duration)
            self._update_controls()
            return
        self._preview_elapsed = elapsed
        self._emit_preview(elapsed)

    def stop(self):
        self._stop_preview(clear=True)

    def _stop_preview(self, clear=True):
        self._play_timer.stop()
        self._preview_active = False
        self._preview_playing = False
        self._preview_held = False
        self._preview_keys = ()
        self._preview_route_id = None
        self._preview_elapsed = 0.0
        self._preview_duration = 0.0
        if clear:
            if self._rviz is not None:
                self._rviz.set_preview(None)
            self.lab_preview_time.setText("0.00 / 0.00 s")
            route = self._selected_route()
            if route is not None and isinstance(
                    route.path, CartesianPath):
                self.lab_feed_forward.setText(
                    "Feed-forward: 0.00 m/s")
            self.lab_preview_message.setText("")
        self._update_controls()

    ## Periodic refresh ##
    def refresh(self):
        if self._closed and self._rviz is None:
            return
        if self._rviz is None and not self._routes:
            self._update_controls()
            return
        names = []

        def add_name(name):
            if isinstance(name, str) and name not in names:
                names.append(name)

        for route in self._routes:
            if not route.checked:
                continue
            path = route.path
            if isinstance(path, FramePath):
                for waypoint in path.waypoints:
                    add_name(waypoint)
            elif isinstance(path, CartesianPath):
                add_name(path.reference_frame)
        selected = self._selected_route()
        tab_active = self._paths_tab_active()
        if selected is not None and tab_active:
            if isinstance(selected.path, FramePath):
                for waypoint in selected.path.waypoints:
                    add_name(waypoint)
            elif isinstance(selected.path, CartesianPath):
                add_name(selected.path.reference_frame)

        poses = resolve_path_frames(self.editor, names) if names else {}
        if self._rviz is not None:
            routes = [
                (route.namespace, route.color, route.path)
                for route in self._routes if route.checked]
            self._rviz.set_routes(routes, poses)
            self._rviz.republish_if_due(time.monotonic())

        if selected is not None and tab_active:
            if isinstance(selected.path, FramePath):
                if self.waypoint_table.rowCount() == len(
                        selected.path.waypoints):
                    for row, waypoint in enumerate(selected.path.waypoints):
                        pose = poses.get(waypoint)
                        if pose is None and waypoint == "world":
                            pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
                        status = "Missing" if pose is None else "OK"
                        item = self.waypoint_table.item(row, 2)
                        if item is not None and item.text() != status:
                            item.setText(status)
            elif isinstance(selected.path, CartesianPath):
                pose = poses.get(selected.path.reference_frame)
                if pose is None and \
                        selected.path.reference_frame == "world":
                    pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
                if pose is None:
                    text = "Missing reference: {}".format(
                        selected.path.reference_frame)
                else:
                    text = ""
                if self.lab_reference_status.text() != text:
                    self.lab_reference_status.setText(text)

    ## ROS trajectory import ##
    def begin_ros_import(self):
        if self._closed or self._import_pending:
            return
        topic_text, accepted = QtWidgets.QInputDialog.getText(
            self.widget, "Import ROS Trajectory",
            "MultiDOFJointTrajectory topic:")
        if not accepted:
            return
        topic = topic_text.strip() if isinstance(topic_text, str) else ""
        if not topic:
            self.lab_import_status.setText(
                "Topic name must not be blank")
            return
        if not self.TOPIC_PATTERN.match(topic):
            self.lab_import_status.setText(
                "Invalid ROS topic '{}'".format(topic))
            return
        try:
            resolved = rospy.resolve_name(topic)
        except Exception as error:
            self.lab_import_status.setText(
                "Invalid ROS topic '{}': {}".format(topic, error))
            return
        if not resolved:
            self.lab_import_status.setText(
                "Invalid ROS topic '{}'".format(topic))
            return
        token = object()
        with self._import_lock:
            self._import_token = token
            self._import_topic = resolved
            self._import_pending = True
            self._import_claimed = False
        try:
            subscriber = rospy.Subscriber(
                resolved, MultiDOFJointTrajectory,
                lambda message: self._on_import_ros_message(
                    token, message),
                queue_size=1)
        except Exception as error:
            self._end_import(
                status="Import subscribe failed: {}".format(error))
            return
        self._import_subscriber = subscriber
        self.btn_import.setEnabled(False)
        self.btn_cancel_import.setVisible(True)
        self.btn_cancel_import.setEnabled(True)
        self.lab_import_status.setText(
            "Waiting for MultiDOFJointTrajectory on {}...".format(resolved))
        self._import_timeout_timer.start(self.IMPORT_TIMEOUT_MS)

    def _on_import_ros_message(self, token, message):
        with self._import_lock:
            if not self._import_pending or \
                    self._import_token is not token or \
                    self._import_claimed:
                return
            self._import_claimed = True
        self._import_message_received.emit(token, message)

    def _end_import(self, status=None):
        with self._import_lock:
            self._import_token = None
            self._import_pending = False
            self._import_claimed = False
            self._import_topic = None
        self._import_timeout_timer.stop()
        subscriber = self._import_subscriber
        self._import_subscriber = None
        if subscriber is not None:
            try:
                subscriber.unregister()
            except Exception:
                pass
        self.btn_import.setEnabled(True)
        self.btn_cancel_import.setEnabled(False)
        self.btn_cancel_import.setVisible(False)
        if status is not None:
            self.lab_import_status.setText(status)

    def cancel_ros_import(self, silent=False):
        if not self._import_pending and self._import_subscriber is None:
            if not silent:
                self.lab_import_status.setText("")
            return
        self._end_import(
            status=None if silent else "Import canceled.")

    def _on_import_timeout(self):
        if not self._import_pending:
            return
        topic = self._import_topic
        self._end_import(
            status="No MultiDOFJointTrajectory received on {}".format(
                topic))

    def _on_import_message(self, token, message):
        if not self._import_pending or self._import_token is not token:
            return
        topic = self._import_topic
        self._end_import()
        try:
            imported = cartesian_from_ros(message)
        except ValueError as error:
            self.lab_import_status.setText(
                "Import failed: {}".format(error))
            return
        name = self._unique_name(imported.name)
        path = CartesianPath(
            name, imported.reference_frame, imported.samples)
        route = self._new_route(path, checked=True)
        self._routes.append(route)
        self._selected_route_id = route.route_id
        self._selected_waypoint_row = None
        self._rebuild_route_list()
        self._load_selected_editor()
        self._update_file_label()
        self.refresh()
        self.lab_import_status.setText(
            "Imported '{}' ({} samples) from {}".format(
                name, len(path.samples), topic))

    ## Shutdown ##
    def shutdown(self):
        if self._closed or self._shutdown_started:
            return
        self._shutdown_started = True
        try:
            self._end_import()
            self._stop_preview(clear=True)
            if self.is_dirty():
                reply = QtWidgets.QMessageBox.warning(
                    self.widget, "paths editor",
                    "The paths file has been modified.\n"
                    "Do you want to save your changes before exiting?",
                    QtWidgets.QMessageBox.Save |
                    QtWidgets.QMessageBox.Discard,
                    QtWidgets.QMessageBox.Save)
                if reply == QtWidgets.QMessageBox.Save:
                    if not self.save():
                        self._write_recovery_copy()
        finally:
            try:
                try:
                    rviz = self._rviz
                    self._rviz = None
                    if rviz is not None:
                        rviz.close()
                finally:
                    publisher = self._send_publisher
                    self._send_publisher = None
                    if publisher is not None:
                        try:
                            publisher.unregister()
                        except Exception:
                            pass
            finally:
                self._closed = True
                self._shutdown_started = False

    def _write_recovery_copy(self):
        descriptor = None
        path = None
        try:
            descriptor, path = tempfile.mkstemp(
                prefix="frame-editor-paths-recovery-",
                suffix=".yaml")
            os.close(descriptor)
            descriptor = None
            write_paths(path, self._current_paths())
        except Exception as error:
            if descriptor is not None:
                try:
                    os.close(descriptor)
                except OSError:
                    pass
            QtWidgets.QMessageBox.warning(
                self.widget, "Recovery failed", str(error))
            return
        QtWidgets.QMessageBox.information(
            self.widget, "Paths recovery",
            "A recovery copy was written to {}".format(path))

# eof
