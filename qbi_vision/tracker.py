"""Single-target person tracker.

QBi follows one person, so this deliberately does NOT implement general
multi-object tracking. It picks a target and sticks with it:

  - Acquire the largest detection (nearest person).
  - On later frames, prefer whichever detection is closest to where the
    target was, so a second person walking through frame doesn't steal the
    lock just by being bigger.
  - Keep reporting the target for `patience` frames after it disappears, so
    a brief occlusion doesn't make the robot give up and start scanning.
"""

import math


class PersonTracker:
    """Locks onto one person and follows them across frames."""

    def __init__(self, patience=15, max_jump_frac=0.4, min_confidence=0.4):
        # Frames to keep believing in a target we can no longer see.
        self.patience = patience
        # How far (as a fraction of frame width) a target may move between
        # frames and still be considered the same person.
        self.max_jump_frac = max_jump_frac
        self.min_confidence = min_confidence

        self.target = None
        self.frames_lost = 0
        self.frames_held = 0
        self._last_center = None

    @property
    def has_target(self):
        return self.target is not None

    @property
    def is_coasting(self):
        """True when reporting a target we haven't actually seen this frame."""
        return self.target is not None and self.frames_lost > 0

    def reset(self):
        self.target = None
        self.frames_lost = 0
        self.frames_held = 0
        self._last_center = None

    def update(self, detections, frame_width):
        """Feed one frame's detections. Returns the current target or None."""
        candidates = [d for d in detections if d.confidence >= self.min_confidence]

        if not candidates:
            return self._coast()

        chosen = (self._closest_to_last(candidates, frame_width)
                  if self._last_center is not None else None)
        if chosen is None:
            # No lock yet, or the previous target is nowhere near anything we
            # can see -- (re)acquire on size, i.e. the nearest person.
            chosen = max(candidates, key=lambda d: d.area)

        self.target = chosen
        self._last_center = chosen.center
        self.frames_lost = 0
        self.frames_held += 1
        return self.target

    def _closest_to_last(self, candidates, frame_width):
        """Nearest candidate to the last known target position, if any is
        near enough to plausibly be the same person."""
        limit = frame_width * self.max_jump_frac
        lx, ly = self._last_center
        best, best_dist = None, limit
        for det in candidates:
            cx, cy = det.center
            dist = math.hypot(cx - lx, cy - ly)
            if dist < best_dist:
                best, best_dist = det, dist
        return best

    def _coast(self):
        """Nothing detected this frame."""
        if self.target is None:
            return None
        self.frames_lost += 1
        if self.frames_lost > self.patience:
            self.reset()
            return None
        return self.target
