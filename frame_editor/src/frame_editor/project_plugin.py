#!/usr/bin/env python

from qt_gui.plugin import Plugin

from python_qt_binding import QtWidgets, QtCore, QtGui
import os
import rospy

class ProjectPlugin(Plugin):

    def __init__(self, context):
        super(ProjectPlugin, self).__init__(context)

        ## Editor
        self.editor = self.create_editor(context)
        self.editor.undo_stack.cleanChanged.connect(self.clean_changed)

        ## Main widget
        self.widget = self.create_main_widget()
        context.add_widget(self.widget)
        self.editor.file_path_changed.connect(self.update_current_filename)

        ## Menus
        self.create_menus()

        ## Settings
        self.settings = QtCore.QSettings('rqt_frame_editor', 'frame_editor')

        ## File
        self.load_file("") # loads empty.xml
        self.update_current_filename()

    def create_editor(self, context):
        raise NotImplementedError

    def create_main_widget(self):
        raise NotImplementedError

    def create_menus(self):

        ## ACTIONS ##
        ##
        newAction = QtWidgets.QAction("&New", self)
        newAction.setShortcuts(QtGui.QKeySequence.New)
        newAction.setStatusTip("Create a new file")
        newAction.setIcon(QtGui.QIcon.fromTheme("document-new"))
        newAction.triggered.connect(self.new_file)

        openAction = QtWidgets.QAction("&Open", self)
        openAction.setShortcuts(QtGui.QKeySequence.Open)
        openAction.setStatusTip("Open a file")
        openAction.setIcon(QtGui.QIcon.fromTheme("document-open"))
        openAction.triggered.connect(self.open)

        saveAction = QtWidgets.QAction("&Save", self)
        saveAction.setShortcuts(QtGui.QKeySequence.Save)
        saveAction.setStatusTip("Save file")
        saveAction.setIcon(QtGui.QIcon.fromTheme("document-save"))
        saveAction.triggered.connect(self.save)

        saveAsAction = QtWidgets.QAction("Save_&As", self)
        saveAsAction.setShortcuts(QtGui.QKeySequence.SaveAs)
        saveAsAction.setStatusTip("Save file as...")
        saveAsAction.setIcon(QtGui.QIcon.fromTheme("document-save-as"))
        saveAsAction.triggered.connect(self.save_as)

        undoAction = self.editor.undo_stack.createUndoAction(self, self.tr("&Undo"))
        undoAction.setShortcuts(QtGui.QKeySequence.Undo)
        undoAction.setIcon(QtGui.QIcon.fromTheme("edit-undo"))
        redoAction = self.editor.undo_stack.createRedoAction(self, self.tr("&Redo"))
        redoAction.setShortcuts(QtGui.QKeySequence.Redo)
        redoAction.setIcon(QtGui.QIcon.fromTheme("edit-redo"))


        ## Menu
        # file_menu = self.widget.menuBar.addMenu("&File")
        # file_menu.addAction(newAction)
        # file_menu.addAction(openAction)
        # file_menu.addAction(saveAction)
        # file_menu.addAction(saveAsAction)
        #
        # edit_menu = self.widget.menuBar.addMenu("&Edit")
        #
        # edit_menu.addAction(undoAction)
        # edit_menu.addAction(redoAction)

        ## Tool bar
        tool_bar = self.widget.mainToolBar

        undoButton = QtWidgets.QToolButton()
        undoButton.setDefaultAction(undoAction)
        redoButton = QtWidgets.QToolButton()
        redoButton.setDefaultAction(redoAction)

        tool_bar.addAction(newAction)
        tool_bar.addAction(openAction)
        tool_bar.addAction(saveAction)
        tool_bar.addAction(saveAsAction)
        tool_bar.addSeparator()
        tool_bar.addWidget(undoButton)
        tool_bar.addWidget(redoButton)
        #tool_bar.addSeparator()

        ## Keep frame document actions scoped to the Frames page
        frames_page = getattr(self.widget, 'frames_page', None)
        for action in (newAction, openAction, saveAction, saveAsAction,
                       undoAction, redoAction):
            action.setShortcutContext(
                QtCore.Qt.WidgetWithChildrenShortcut)
            if frames_page is not None:
                frames_page.addAction(action)


    def new_file(self):
        if self.ok_to_continue():
            self.load_file("")

    def open(self):
        if not self.ok_to_continue():
            return

        file_name, stuff = QtWidgets.QFileDialog.getOpenFileName(self.widget,
            "Select a file to open", self.settings.value('last_folder', ''), self.file_type)

        if file_name == "":
            return

        replace = False
        if self.editor.get_file_name() != "":
            # Already some file loaded
            # Ask to add or replace
            rospy.logwarn("current filename '{}'".format(self.editor.get_file_name()))
            choice = QtWidgets.QMessageBox.question(self.widget,
                                                   "Keep current frames?",
                                                   "Do you want to keep frames in your list, which are not in the currently loaded file?",
                                                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.Yes)
            replace = choice != QtWidgets.QMessageBox.Yes

        self.load_file(file_name, replace=replace)


    def load_file(self, file_name, replace=False):
        try:
            if not self.editor.load_file(file_name, replace=replace):
                rospy.logerr("ERROR LOADING FILE")
                return False
        except Exception as e:
            QtWidgets.QMessageBox.warning(self.widget, "Open failed", str(e))
            return False

        if file_name:
            self.settings.setValue('last_folder', os.path.dirname(file_name))
            self.settings.sync()
        return True

    def ok_to_continue(self):
        """If the file has been modified, the user is asked, whether he wants to save it first or not.
        Returns True when the file has been saved or was unmodified.
        Returns False when the user reconsiders or the save did not complete.
        """
        if self.widget.isWindowModified():
            reply = QtWidgets.QMessageBox.warning(self.widget, "frame editor",
                "The file has been modified.\nDo you want to save your changes?",
                QtWidgets.QMessageBox.Yes |
                QtWidgets.QMessageBox.No |
                QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.Yes)

            if reply == QtWidgets.QMessageBox.Yes:
                return self.save()
            elif reply == QtWidgets.QMessageBox.Cancel:
                return False

        return True

    def save(self):
        """Calls save_as or save_file
        """
        if self.editor.get_file_name() == "":
            return self.save_as()
        else:
            return self.save_file(self.editor.get_full_file_path())

    def save_as(self):
        #file_path = QtCore.QFileInfo(self.editor.get_file_name()).canonicalPath()
        #file_name, stuff = QtWidgets.QFileDialog.getSaveFileName(None, "Save File", file_path, self.file_type)
        file_name, stuff = QtWidgets.QFileDialog.getSaveFileName(None, "Save File", self.editor.get_full_file_path(), self.file_type)
        if file_name == "":
            return False
        else:
            if not file_name.endswith(".yaml"):
                file_name += ".yaml"
            return self.save_file(file_name)

    def save_file(self, file_name):
        try:
            saved = self.write_file(file_name)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self.widget, "Save failed", str(e))
            return False
        if not saved:
            QtWidgets.QMessageBox.warning(self.widget, "Save failed", "Could not write file")
            rospy.logwarn("Saving canceled")
            return False
        rospy.loginfo("File saved")
        return True

    def write_file(self, file_name):
        raise NotImplementedError

    def get_shown_name(self):
        file_name = self.editor.get_file_name()

        ## Window title
        shown_name = "Untitled"
        if not file_name == "":
            shown_name = file_name

        return shown_name

    def update_current_filename(self):
        if not hasattr(self, 'widget') or self.widget is None:
            return
        try:
            shown_name = self.get_shown_name()
            if self.widget.isWindowModified():
                shown_name += " *"
            self.widget.lab_file_name.setText(self.tr('{} - {}'.format(shown_name, "frame editor")))
        except RuntimeError:
            return

    def stripped_name(self, full_name):
        return QtCore.QFileInfo(full_name).fileName()

    def clean_changed(self, is_clean):
        if not hasattr(self, 'widget') or self.widget is None:
            return
        try:
            self.widget.setWindowModified(not is_clean)
        except RuntimeError:
            return
        self.update_current_filename()



    ## PLUGIN ##
    ##
    def shutdown_plugin(self):
        try:
            ## Ask for permission to close
            autosaved = False
            autosave_path = None
            if self.widget.isWindowModified():
                if self.editor.get_full_file_path() != "":
                    autosave_path = self.editor.get_full_file_path()+".autosave"
                    autosaved = self.save_file(autosave_path)
                reply = QtWidgets.QMessageBox.warning(self.widget, "frame editor",
                    "The file has been modified.\nDo you want to save your changes before exiting (Save As...)?",
                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                    QtWidgets.QMessageBox.No)

                if reply == QtWidgets.QMessageBox.Yes:
                    self.save_as()
                if autosaved and autosave_path and os.path.exists(autosave_path):
                    try:
                        os.remove(autosave_path)
                    except OSError:
                        pass
        finally:
            self.editor.shutdown()


    def save_settings(self, plugin_settings, instance_settings):
        # TODO save intrinsic configuration, usually using:
        # instance_settings.set_value(k, v)
        pass

    def restore_settings(self, plugin_settings, instance_settings):
        # TODO restore intrinsic configuration, usually using:
        # v = instance_settings.value(k)
        pass

    #def trigger_configuration(self):
        # Comment in to signal that the plugin has a way to configure
        # This will enable a setting button (gear icon) in each dock widget title bar
        # Usually used to open a modal configuration dialog

# eof
