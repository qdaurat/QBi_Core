"""Gestures: short one-off animations played on top of the current mood.

A gesture is a list of keyframes, (seconds, overrides), each meaning "get to
this pose over this many seconds". Repeat the same overrides to HOLD a pose;
end on {} to hand the eyes back to the mood (if you forget, the animator
does it anyway). Overrides use the same format as MOODS -- remember +gaze_x
is the ROBOT's left.

Adding a gesture is one entry here -- `--play <name>` and the socket
command appear automatically.
"""

_SHUT = {"open": 0.0}
_UP = {"gaze_x": 0.0, "gaze_y": 0.8}

GESTURES = {
    "blink": [(0.06, _SHUT), (0.09, {})],
    "double_blink": [(0.06, _SHUT), (0.08, {}), (0.06, _SHUT), (0.09, {})],
    "wink": [(0.08, {"right": _SHUT}), (0.35, {"right": _SHUT}), (0.12, {})],
    "look_left": [(0.08, {"gaze_x": 1.0}), (0.9, {"gaze_x": 1.0}), (0.12, {})],
    "look_right": [(0.08, {"gaze_x": -1.0}), (0.9, {"gaze_x": -1.0}), (0.12, {})],
    "look_around": [(0.10, {"gaze_x": 1.0}), (0.5, {"gaze_x": 1.0}),
                    (0.15, {"gaze_x": -1.0}), (0.5, {"gaze_x": -1.0}),
                    (0.10, _UP), (0.4, _UP), (0.12, {})],
}


def duration(name):
    """How long a gesture takes, seconds."""
    return sum(seconds for seconds, _ in GESTURES[name])
