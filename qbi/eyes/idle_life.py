"""What the eyes do when nobody is telling them anything: blink and glance.

Pure scheduling -- this decides WHEN, and calls back into the animator to
do it. Every interval is random within a range so it never looks like a
metronome. Seed the rng to make it repeatable in tests.
"""

import random

from qbi.eyes.eye_shape import clamp

BLINK_EVERY_S = (2.0, 6.0)          # people blink every ~3-4 s to wet the eye
DOUBLE_BLINK_CHANCE = 0.15
GLANCE_EVERY_S = (1.5, 5.0)
GLANCE_SPREAD = (0.45, 0.25)        # std dev of a glance (x, y), in gaze units
CENTER_CHANCE = 0.35                # glances that come back to straight ahead
IDLE_GESTURE_EVERY_S = (20.0, 60.0)
IDLE_GESTURES = ("look_around", "double_blink", "look_left", "look_right")
HOLD_AFTER_LOOK_S = 3.0             # quiet time after someone else aims the eyes


class IdleLife:
    def __init__(self, now, rng=None):
        self.rng = rng or random.Random()
        self.next_blink = now + self._wait(BLINK_EVERY_S)
        self.next_glance = now + self._wait(GLANCE_EVERY_S)
        self.next_gesture = now + self._wait(IDLE_GESTURE_EVERY_S)

    @property
    def next_event(self):
        return min(self.next_blink, self.next_glance, self.next_gesture)

    def hold(self, now):
        """Someone else is aiming the eyes: stop wandering for a while.
        Blinking carries on -- that is the part that looks alive."""
        until = now + HOLD_AFTER_LOOK_S
        self.next_glance = max(self.next_glance, until)
        self.next_gesture = max(self.next_gesture, until)

    def tick(self, now, eyes):
        """Fire whatever is due -- at most one thing per call."""
        if now >= self.next_blink:
            double = self.rng.random() < DOUBLE_BLINK_CHANCE
            eyes.play("double_blink" if double else "blink")
            self.next_blink = now + self._wait(BLINK_EVERY_S)
        elif now >= self.next_gesture:
            eyes.play(self.rng.choice(IDLE_GESTURES))
            self.next_gesture = now + self._wait(IDLE_GESTURE_EVERY_S)
        elif now >= self.next_glance:
            eyes.glance(*self._glance_target())
            self.next_glance = now + self._wait(GLANCE_EVERY_S)

    def _glance_target(self):
        if self.rng.random() < CENTER_CHANCE:
            return 0.0, 0.0
        sx, sy = GLANCE_SPREAD
        return clamp(self.rng.gauss(0.0, sx)), clamp(self.rng.gauss(0.0, sy))

    def _wait(self, interval):
        return self.rng.uniform(*interval)
