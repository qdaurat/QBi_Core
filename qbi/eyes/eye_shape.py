"""The handful of numbers that describe one eye, and how to move between them.

Moods and gestures are both written as partial overrides of these fields,
so this file is the vocabulary for everything else in qbi.eyes.
"""

import math
from dataclasses import dataclass, fields, replace

SIDES = ("left", "right")     # the ROBOT's own left and right eye


@dataclass(frozen=True)
class EyeShape:
    open: float = 1.0         # height: 1 = open, 0 = shut (the squash blink)
    width: float = 1.0        # 1 = normal
    gaze_x: float = 0.0       # -1..1, + = the robot's LEFT (your right, facing it)
    gaze_y: float = 0.0       # -1..1, + = up
    pupil: float = 1.0        # pupil size, 1 = normal
    lid_top: float = 0.0      # 0..1, how far the top lid comes down
    lid_slant: float = 0.0    # + droops the OUTER corner (sad), - the inner (angry)
    lid_bottom: float = 0.0   # 0..1, a curved lower lid pushing up (happy)


FIELDS = tuple(f.name for f in fields(EyeShape))


def pair(shape=EyeShape()):
    """The same shape for both eyes."""
    return {side: shape for side in SIDES}


def apply(eyes, overrides):
    """New left/right shapes with `overrides` on top.

    Plain keys go to both eyes; a "left" or "right" sub-dict to one only:
        {"open": 0}                 both eyes shut
        {"right": {"open": 0}}      a wink
    """
    both = {k: v for k, v in overrides.items() if k not in SIDES}
    return {side: replace(eyes[side], **{**both, **overrides.get(side, {})})
            for side in SIDES}


def blend(a, b, t):
    """The shape a fraction t of the way from a to b."""
    return EyeShape(*(getattr(a, f) + (getattr(b, f) - getattr(a, f)) * t
                      for f in FIELDS))


def ease(t):
    """Smoothstep: starts and lands gently, so nothing ever jerks."""
    t = min(max(t, 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


def clamp(value, low=-1.0, high=1.0):
    return min(max(value, low), high)


def finite(*values):
    """False for NaN/inf -- one of those would crash the renderer."""
    return all(math.isfinite(v) for v in values)
