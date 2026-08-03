"""Detect that the robot is commanding motion but not achieving it.

QBi has no obstacle avoidance, so it will walk into furniture and keep
trying. This notices.

Three independent signals, because none is reliable alone:

1. **Servo overload.** The servos run their own protection and raise an
   `overload` / `overcurrent` flag when they stall. This is the strongest
   evidence and needs no interpretation -- the hardware is telling us it's
   pushing against something. Free now that ServoState carries `status`.

2. **Commanded turn with no yaw rate.** If the gait is steering and the
   gyro's z-axis reads ~0, the robot isn't rotating.

3. **Commanded stride with a motionless body.** Walking makes the body
   oscillate at the gait frequency. A commanded trot with a dead-still IMU
   means the feet are slipping or the robot is wedged.

Signal 1 fires fast; 2 and 3 need time to accumulate, hence the separate
confirm windows.
"""

import time
from dataclasses import dataclass, field


@dataclass
class StuckReading:
    stuck: bool
    reason: str = ""
    # Which of the three signals currently agree, for diagnostics.
    signals: list = field(default_factory=list)
    seconds_stuck: float = 0.0
    changed: bool = False


class StuckDetector:
    """Fuses servo-load and IMU evidence that the robot is going nowhere."""

    def __init__(self,
                 confirm_s=1.5,
                 overload_confirm_s=0.5,
                 min_commanded_speed=0.15,
                 yaw_rate_threshold=0.10,
                 body_motion_threshold=0.35,
                 load_threshold=700,
                 overloaded_servos=2):
        # How long the IMU-based disagreement must persist.
        self.confirm_s = confirm_s
        # Servo overload is authoritative, so it needs far less confirmation.
        self.overload_confirm_s = overload_confirm_s
        # Below this normalized command we aren't really asking for motion,
        # so "not moving" isn't evidence of anything.
        self.min_commanded_speed = min_commanded_speed
        self.yaw_rate_threshold = yaw_rate_threshold
        self.body_motion_threshold = body_motion_threshold
        # Raw Present_Load units; sustained values this high mean straining.
        self.load_threshold = load_threshold
        # One hot servo can be a bad joint; several at once means the whole
        # robot is pushing on something.
        self.overloaded_servos = overloaded_servos

        self.stuck = False
        self._trouble_since = None
        self._reason = ""
        # Per-servo latest load/fault, filled in by the round-robin poll.
        self._loads = {}
        self._faulted = set()

    def reset(self):
        self.stuck = False
        self._trouble_since = None
        self._loads.clear()
        self._faulted.clear()

    def note_servo(self, index, state):
        """Record one servo's telemetry from the controller's round-robin
        poll. Cheap enough to call every tick."""
        if state is None:
            return
        self._loads[index] = abs(state.load)
        if any(f in ("overload", "overcurrent") for f in state.faults):
            self._faulted.add(index)
        else:
            self._faulted.discard(index)

    def update(self, commanded_stride, commanded_turn,
               yaw_rate=None, body_motion=None, now=None):
        """One tick. Speeds are the normalized -1..1 gait commands.

        yaw_rate is gyro z in rad/s; body_motion is how much the body is
        oscillating (m/s^2 of accel deviation from rest).
        """
        now = now if now is not None else time.monotonic()
        signals = []

        straining = self._straining()
        if straining:
            signals.append(straining)

        commanding_turn = abs(commanded_turn) >= self.min_commanded_speed
        commanding_stride = abs(commanded_stride) >= self.min_commanded_speed

        if (commanding_turn and yaw_rate is not None
                and abs(yaw_rate) < self.yaw_rate_threshold):
            signals.append("commanded turn but not rotating")

        if (commanding_stride and body_motion is not None
                and body_motion < self.body_motion_threshold):
            signals.append("commanded stride but body is still")

        # Not asking for motion => can't be stuck.
        if not (commanding_turn or commanding_stride):
            return self._clear(now)

        if not signals:
            return self._clear(now)

        if self._trouble_since is None:
            self._trouble_since = now
        elapsed = now - self._trouble_since

        # Servo overload short-circuits the longer IMU confirm window.
        window = (self.overload_confirm_s if straining else self.confirm_s)

        was_stuck = self.stuck
        self.stuck = elapsed >= window
        self._reason = "; ".join(signals)

        return StuckReading(stuck=self.stuck, reason=self._reason,
                            signals=signals, seconds_stuck=elapsed,
                            changed=self.stuck and not was_stuck)

    def _straining(self):
        """Servo-side evidence, or '' if the servos look happy."""
        if len(self._faulted) >= 1:
            return f"{len(self._faulted)} servo(s) reporting overload"
        heavy = [i for i, load in self._loads.items() if load >= self.load_threshold]
        if len(heavy) >= self.overloaded_servos:
            return f"{len(heavy)} servo(s) under sustained high load"
        return ""

    def _clear(self, now):
        was_stuck = self.stuck
        self.stuck = False
        self._trouble_since = None
        self._reason = ""
        return StuckReading(stuck=False, changed=False) if not was_stuck else \
            StuckReading(stuck=False, reason="recovered", changed=False)
