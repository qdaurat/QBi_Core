"""The child's end: how a program started by the server talks back to it.

Plain pipes. The server writes one JSON command per line to the child's
stdin, and the child writes events to stdout as lines starting with MARK,
mixed in with its normal printing. When the server dies stdin closes, which
reads as "quit", so an orphaned child sits the robot down.
"""

import json
import math
import sys
import threading
import time

from qbi import params

MARK = "@qbi "


def encode_event(event):
    return f"{MARK}{json.dumps(event)}\n"


def decode_line(line):
    """(event or None, text printed around it) for one stdout line."""
    text, mark, payload = line.partition(MARK)
    if not mark:
        return None, line.rstrip()
    try:
        event = json.loads(payload)
    except ValueError:
        return None, line.rstrip()
    return (event if isinstance(event, dict) else None), text.rstrip()


class ServerLink:
    """Reads commands from the server, writes events to it."""

    def __init__(self, stdin=None, stdout=None):
        self._in = stdin if stdin is not None else sys.stdin
        self._out = stdout if stdout is not None else sys.stdout
        self._lock = threading.Lock()
        self._handlers = {}
        self.closed = threading.Event()

    def on(self, command, handler):
        """Call `handler(message)` for each {"cmd": command} line. "quit" is
        also what the server going away looks like."""
        self._handlers[command] = handler
        return self

    def start(self):
        threading.Thread(target=self._read_loop, daemon=True).start()
        return self

    def send(self, **event):
        """One event. Never raises: nobody listening is not a reason to die."""
        try:
            with self._lock:
                self._out.write(encode_event(event))
                self._out.flush()
        except (OSError, ValueError):
            pass

    def report(self, describe):
        """Send `describe()` as the robot's state, now and on every change."""
        def loop():
            last = None
            while not self.closed.is_set():
                state = describe()
                if state != last:
                    self.send(state=state)
                    last = state
                time.sleep(params.APP_POLL_S)
        threading.Thread(target=loop, daemon=True).start()

    def _read_loop(self):
        try:
            for line in self._in:
                try:
                    message = json.loads(line)
                except ValueError:
                    continue
                if isinstance(message, dict):
                    self._dispatch(message)
        except (OSError, ValueError):
            pass
        self.closed.set()
        self._dispatch({"cmd": "quit"})

    def _dispatch(self, message):
        handler = self._handlers.get(message.get("cmd"))
        if handler is not None:
            handler(message)


class AppGamepad:
    """The app's thumbsticks, shaped like the pad RobotController reads
    (qbi.behavior.controller PAD_AXES / PAD_BUTTONS), so every stick-to-body
    sign stays in the controller."""

    AXES = ("left_x", "left_y", "right_x")

    # Always connected, even on a dead link: a controller without a pad
    # stops reading buttons, and "quit" arrives as one.
    connected = True

    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self._axes = {}
        self._pose = False
        self._edges = set()
        self._last = None

    def start(self):
        return True

    def stop(self):
        pass

    def drive(self, message):
        axes = {name: clean_axis(message.get(name, 0.0)) for name in self.AXES}
        with self._lock:
            self._axes = axes
            self._pose = message.get("pose") is True
            self._last = self._clock()

    def press(self, button):
        with self._lock:
            self._edges.add(button)

    def _fresh(self):
        return (self._last is not None
                and self._clock() - self._last <= params.APP_DRIVE_STALE_S)

    def axis(self, name):
        with self._lock:
            return self._axes.get(name, 0.0) if self._fresh() else 0.0

    def button(self, name):
        with self._lock:
            return name == "l2" and self._pose and self._fresh()

    def was_pressed(self, name):
        with self._lock:
            if name in self._edges:
                self._edges.discard(name)
                return True
            return False


def clean_axis(value):
    """A stick value in -1..1, or 0 for anything that is not a number."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return 0.0
    if not math.isfinite(value):
        return 0.0
    return max(-1.0, min(1.0, float(value)))


class ServerVoice:
    """Shaped like qbi.monitor.voice.Voice, but the server makes the sound:
    the speaker is an exclusive ALSA device, so a bark from the child and
    the app's microphone in the server would lock each other out."""

    available = True

    def __init__(self, link):
        self._link = link

    def bark(self, force=False):
        self._link.send(sound="bark")
        return True

    def say(self, name, force=False):
        self._link.send(sound=name)
        return True

    def say_and_wait(self, name, timeout=10.0):
        # The server outlives the child, so there is nothing to wait for.
        return self.say(name)

    def silence(self, timeout=0.2):
        pass


def controller_state(controller):
    """What the app is told about a RobotController. Plain attribute reads,
    so it is safe from the reporting thread while the loop runs."""
    monitor = controller.monitor
    return {
        "standing": bool(controller.gait.standing),
        "torque": not (controller.relaxed or controller.halted
                       or controller.runstopped),
        "fault": (monitor.last_reason or "stopped by the safety monitor")
        if monitor is not None and (controller.relaxed or controller.halted)
        else "",
    }
