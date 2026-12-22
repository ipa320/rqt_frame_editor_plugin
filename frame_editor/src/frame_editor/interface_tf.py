#!/usr/bin/env python

import threading
import time

import rospy

from frame_editor.constructors_geometry import ToTransformStamped
from frame_editor.interface import Interface
from frame_editor.objects import Frame


class FrameEditor_TF(Interface):

    def __init__(self, frame_editor):
        self.editor = frame_editor
        self.editor.observers.append(self)

        self._lock = threading.Lock()
        self._snapshot = ()
        self._stop_event = threading.Event()
        self._thread = None

        self.update(frame_editor, 0, list(frame_editor.frames.values()))

    def update(self, editor, level, elements):
        snapshot = tuple(
            (frame.name, frame.parent,
             tuple(float(value) for value in frame.position),
             tuple(float(value) for value in frame.orientation))
            for frame in editor.frames.values())
        with self._lock:
            self._snapshot = snapshot

    def start(self, hz):
        if self._thread is not None:
            return
        if hz <= 0:
            raise ValueError("Rate must be positive")
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run, args=(1.0 / hz,),
            name="frame_editor_tf", daemon=True)
        self._thread.start()

    def _run(self, period):
        next_time = time.monotonic()
        last_stamp = None
        last_snapshot = None
        while not self._stop_event.is_set():
            delay = next_time - time.monotonic()
            if delay > 0:
                if self._stop_event.wait(delay):
                    break

            with self._lock:
                snapshot = self._snapshot

            changed = snapshot != last_snapshot
            if snapshot and (changed or not self.editor.static):
                now = rospy.Time.now()
                if changed or last_stamp is None or now != last_stamp:
                    transforms = [
                        ToTransformStamped(position, orientation, now, name, parent)
                        for name, parent, position, orientation in snapshot
                    ]
                    Frame.tf_broadcaster.sendTransform(transforms)
                    last_stamp = now
                    last_snapshot = snapshot

            if changed:
                last_snapshot = snapshot

            next_time = time.monotonic() + period

    def close(self):
        self._stop_event.set()
        thread = self._thread
        self._thread = None
        if thread is not None and thread is not threading.current_thread():
            thread.join()

# eof
