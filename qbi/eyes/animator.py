"""EyeAnimator: turns moods, gestures and gaze into frames on 1-2 panels.

Every change is an eased, time-based tween from wherever the eyes are NOW to
the new target, so a slow I2C bus costs frames, never speed, and a new
command can interrupt anything without a jump. Resting eyes draw nothing:
step() returns how long the caller may sleep.

What the eyes show = the mood, plus a gaze offset (idle glances or `look`),
plus the current gesture keyframe on top.
"""

import time
from dataclasses import replace

from qbi.eyes.eye_shape import apply, blend, clamp, ease, finite
from qbi.eyes.gestures import GESTURES
from qbi.eyes.idle_life import IdleLife
from qbi.eyes.moods import MOODS, mood_eyes
from qbi.eyes.renderer import render

MOOD_S = 0.35       # time to change mood
GLANCE_S = 0.07     # an eye flick (a human saccade is ~50 ms)
SETTLE_S = 0.15     # back to the mood when a gesture forgot to end on {}
CLOSE_S = 0.25      # eyes shutting on shutdown()
MAX_SLEEP_S = 1.0


class EyeAnimator:
    def __init__(self, displays, fps=30.0, life=True, clock=time.monotonic,
                 rng=None):
        self.displays = displays          # {"left": panel, "right": panel}
        self.frame_s = 1.0 / fps
        self.clock = clock
        self.mood = "neutral"
        self._look = (0.0, 0.0)
        self._keys, self._overrides, self._key_end = [], {}, 0.0
        self._from = self._to = self._target()
        self._t0, self._dur = clock(), 0.0
        self._dirty = True                # draw the first frame
        self.life = IdleLife(clock(), rng) if life else None

    # -- what to show ------------------------------------------------------

    def set_mood(self, name):
        self.mood = name
        self._retarget(MOOD_S)

    def play(self, name):
        self._keys = list(GESTURES[name])
        self._next_key(self.clock())

    def look(self, x, y):
        """Aim both eyes, -1..1 (+x = robot's left, +y = up). Pauses the idle
        glances for a while, so a behavior's aim isn't wandered away from."""
        if self.life:
            self.life.hold(self.clock())
        self.glance(x, y)

    def glance(self, x, y):
        """Aim both eyes without pausing idle life (IdleLife's own glances)."""
        if finite(x, y):
            self._look = (clamp(x), clamp(y))
            self._retarget(GLANCE_S)

    def command(self, line):
        """A mood, a gesture, `look X Y` or `center`. Returns False (and
        changes nothing) for anything else -- junk never crashes the eyes."""
        words = line.strip().lower().split()
        if not words:
            return False
        name, args = words[0].replace("-", "_"), words[1:]
        if name in MOODS:
            self.set_mood(name)
        elif name in GESTURES:
            self.play(name)
        elif name == "center":
            self.look(0.0, 0.0)
        elif name == "look" and len(args) == 2:
            try:
                x, y = float(args[0]), float(args[1])
            except ValueError:
                return False
            if not finite(x, y):
                return False
            self.look(x, y)
        else:
            return False
        return True

    # -- the clock ---------------------------------------------------------

    def step(self):
        """Advance to now and draw if anything moved. Returns how long the
        caller may sleep before calling again."""
        now = self.clock()
        if now >= self._key_end:
            if self._keys:
                self._next_key(now)
            elif self._overrides:
                self._overrides = {}
                self._retarget(SETTLE_S)
            elif self.life:
                self.life.tick(now, self)

        moving = now < self._t0 + self._dur
        if moving or self._dirty:
            self._draw(self.current(now))
            self._dirty = moving
        if self._dirty:
            wake = now + self.frame_s
        elif now < self._key_end:
            wake = self._key_end
        else:
            wake = self.life.next_event if self.life else now + MAX_SLEEP_S
        return min(max(wake - self.clock(), 0.0), MAX_SLEEP_S)

    def current(self, now):
        """{"left": EyeShape, "right": EyeShape} as shown at time `now`."""
        u = (now - self._t0) / self._dur if self._dur > 0 else 1.0
        if u >= 1.0:
            return self._to
        e = ease(u)
        return {s: blend(self._from[s], self._to[s], e) for s in self._to}

    def run(self, wait, until=None):
        """The main loop. `wait(timeout)` sleeps and returns any command
        lines that arrived meanwhile."""
        while until is None or self.clock() < until:
            timeout = self.step()
            if until is not None:
                timeout = min(timeout, max(until - self.clock(), 0.0))
            for line in wait(timeout):
                if not self.command(line):
                    print(f"eyes: ignored {line!r}")

    def shutdown(self):
        """Close the eyes, then switch the panels off."""
        self._keys, self._overrides = [], {"open": 0.0}
        self._key_end = float("inf")      # nothing else may start now
        self._retarget(CLOSE_S)
        while True:
            pause = self.step()
            if not self._dirty:
                break
            time.sleep(pause)
        for panel in self.displays.values():
            panel.close()

    # -- internals ---------------------------------------------------------

    def _target(self):
        lx, ly = self._look
        eyes = {s: replace(e, gaze_x=clamp(e.gaze_x + lx),
                           gaze_y=clamp(e.gaze_y + ly))
                for s, e in mood_eyes(self.mood).items()}
        return apply(eyes, self._overrides)

    def _retarget(self, seconds):
        now = self.clock()
        self._from, self._to = self.current(now), self._target()
        self._t0 = now
        self._dur = seconds if self._to != self._from else 0.0
        self._dirty = True

    def _next_key(self, now):
        seconds, self._overrides = self._keys.pop(0)
        self._key_end = now + seconds
        self._retarget(seconds)

    def _draw(self, eyes):
        for side, panel in self.displays.items():
            panel.show(render(eyes[side], side))
