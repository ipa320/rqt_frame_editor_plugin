#!/usr/bin/env python

from python_qt_binding.QtCore import QObject


class EditorClosed(Exception):
    pass


class Interface(QObject):

    def __init__(self, frame_editor=None):
        super(Interface, self).__init__()

    def update(self, editor, level, elements):
        pass

    def broadcast(self, editor):
        pass


# eof
