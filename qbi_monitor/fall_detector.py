"""Detect that the robot has fallen, been picked up, or hit something.

All from the IMU. Pure logic: feed it roll/pitch/accel and it returns a
state, so it can be tested with synthetic samples instead of by actually
throwing the robot on the floor.

Two ideas do the work:

**Total tilt from vertical.** Roll and pitch individually are misleading --
45 degrees of roll AND 45 of pitch is a robot nearly on its corner, but
neither number alone looks alarming. The combined angle between the body's
up-axis and gravity is the honest measure:
    cos(tilt) = cos(roll) * cos(pitch)

**Debouncing.** A bound gait throws the body around; a single sample past
threshold means nothing. Every transition must persist for a hold time
before it's believed. Getting this wrong gives you a robot that relaxes
mid-stride, which is worse than no detector at all.
"""

import math
import time
from dataclasses import dataclass
from enum import Enum

# Earth gravity, for judging whether the accelerometer is seeing a normal
# 1g rest, free fall, or an impact.
G = 9.81


class FallState(Enum):
    UPRIGHT = "upright"
    TILTED = "tilted"
    FALLEN = "fallen"
    AIRBORNE = "airborne"


@dataclass
class FallReading:
    state: FallState
    tilt_deg: float
    accel_magnitude: float
    impact: bool = False
    # True the tick a state is first confirmed, so callers can act once
    # rather than every tick the condition persists.
    changed: bool = False

    @property
    def is_emergency(self):
        return self.state in (FallState.FALLEN, FallState.AIRBORNE)


def total_tilt_deg(roll_deg, pitch_deg):
    """Angle between the body's up-axis and gravity, in degrees."""
    cos_tilt = (math.cos(math.radians(roll_deg))
                * math.cos(math.radians(pitch_deg)))
    return math.degrees(math.acos(max(-1.0, min(1.0, cos_tilt))))


class FallDetector:
    """Classifies body attitude into upright / tilted / fallen / airborne.

    Thresholds are starting points measured against nothing -- run
    `--calibrate` on the real robot to see what your gaits actually produce
    and tighten them from data.
    """

    def __init__(self,
                 tilt_warn_deg=25.0,
                 tilt_fallen_deg=60.0,
                 hold_s=0.3,
                 freefall_accel=3.0,
                 freefall_hold_s=0.1,
                 impact_accel=25.0,
                 recover_margin_deg=5.0):
        self.tilt_warn_deg = tilt_warn_deg
        self.tilt_fallen_deg = tilt_fallen_deg
        self.hold_s = hold_s
        self.freefall_accel = freefall_accel
        self.freefall_hold_s = freefall_hold_s
        self.impact_accel = impact_accel
        # Recovering to a lower state requires dropping this far below the
        # threshold, so a robot hovering exactly at 60 degrees doesn't
        # oscillate between FALLEN and TILTED every sample.
        self.recover_margin_deg = recover_margin_deg

        self.state = FallState.UPRIGHT
        self.tilt_deg = 0.0
        self.peak_tilt_deg = 0.0
        self.last_impact_time = None

        self._candidate = None
        self._candidate_since = None

    def reset(self):
        self.state = FallState.UPRIGHT
        self._candidate = None
        self._candidate_since = None

    def update(self, roll_deg, pitch_deg, accel=None, now=None):
        """Feed one IMU sample. Returns a FallReading."""
        now = now if now is not None else time.monotonic()

        self.tilt_deg = total_tilt_deg(roll_deg, pitch_deg)
        self.peak_tilt_deg = max(self.peak_tilt_deg, self.tilt_deg)

        magnitude = _magnitude(accel) if accel is not None else G
        impact = magnitude > self.impact_accel
        if impact:
            self.last_impact_time = now

        target = self._classify(magnitude)
        changed = self._debounce(target, now)

        return FallReading(state=self.state, tilt_deg=self.tilt_deg,
                           accel_magnitude=magnitude, impact=impact,
                           changed=changed)

    def _classify(self, magnitude):
        """Instantaneous classification, before debouncing."""
        # Free fall dominates: near-zero proper acceleration means nothing is
        # holding the robot up, whatever the tilt says.
        if magnitude < self.freefall_accel:
            return FallState.AIRBORNE

        # Asymmetric thresholds: entering a worse state uses the plain
        # threshold, leaving it requires clearing the margin too.
        fallen_threshold = self.tilt_fallen_deg
        warn_threshold = self.tilt_warn_deg
        if self.state is FallState.FALLEN:
            fallen_threshold -= self.recover_margin_deg
        if self.state in (FallState.TILTED, FallState.FALLEN):
            warn_threshold -= self.recover_margin_deg

        if self.tilt_deg >= fallen_threshold:
            return FallState.FALLEN
        if self.tilt_deg >= warn_threshold:
            return FallState.TILTED
        return FallState.UPRIGHT

    def _debounce(self, target, now):
        """Commit to `target` only once it has persisted. Returns True on a
        confirmed transition."""
        if target is self.state:
            self._candidate = None
            self._candidate_since = None
            return False

        if target is not self._candidate:
            self._candidate = target
            self._candidate_since = now
            return False

        hold = (self.freefall_hold_s if target is FallState.AIRBORNE
                else self.hold_s)
        if now - self._candidate_since < hold:
            return False

        self.state = target
        self._candidate = None
        self._candidate_since = None
        return True

    # -- queries used by the recovery guards -------------------------------

    def is_upright(self, margin_deg=0.0):
        """True when the body is level enough to safely re-enable torque."""
        return self.tilt_deg <= (self.tilt_warn_deg - margin_deg)


class StillnessDetector:
    """Tracks whether the robot is being handled.

    Used as a recovery guard: re-enabling torque while somebody is holding
    the robot risks pinching them, and a carried robot reads as 'upright'
    often enough that tilt alone isn't sufficient.
    """

    def __init__(self, gyro_threshold=0.15, accel_threshold=1.5, quiet_s=2.0):
        # rad/s and m/s^2 of deviation from rest tolerated as "still".
        self.gyro_threshold = gyro_threshold
        self.accel_threshold = accel_threshold
        self.quiet_s = quiet_s
        self._quiet_since = None
        self.last_motion = 0.0

    def update(self, gyro=None, accel=None, now=None):
        """Returns True once the robot has been still for quiet_s."""
        now = now if now is not None else time.monotonic()

        gyro_motion = _magnitude(gyro) if gyro else 0.0
        accel_motion = abs(_magnitude(accel) - G) if accel else 0.0
        self.last_motion = max(gyro_motion, accel_motion)

        moving = (gyro_motion > self.gyro_threshold
                  or accel_motion > self.accel_threshold)
        if moving:
            self._quiet_since = None
            return False

        if self._quiet_since is None:
            self._quiet_since = now
        return (now - self._quiet_since) >= self.quiet_s

    def reset(self):
        self._quiet_since = None


def _magnitude(vector):
    return math.sqrt(sum(component * component for component in vector))
