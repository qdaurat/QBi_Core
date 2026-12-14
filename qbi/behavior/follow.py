"""FollowingPerson: turn toward a person, walk up, stop at a set distance.

Steering is proportional on the vision bearing; approach speed is
proportional to how far the target's `closeness` (bbox height / frame
height) is from the setpoint. A lost person makes the robot hold still for
a grace period rather than charge toward where they were. Barks on
acquiring someone and again on arriving. Driven by `qbi.demos.bark`.
"""

import time

from qbi.params import CONTROL_DT

# A bearing older than this is a stalled detector, not a person standing still.
MAX_BEARING_AGE_S = 1.0


class FollowingPerson:
    """Proportional turn-and-approach controller driven by vision bearing."""

    def __init__(self, controller, vision, target_closeness=0.55,
                 turn_gain=1.6, stride_gain=5.0, max_stride=1.0,
                 lost_grace_s=2.0, bark=False, voice=None, stop=None,
                 verbose=True):
        self.controller = controller
        self.vision = vision
        self.voice = voice            # qbi.monitor.voice.Voice, or None
        # A threading.Event, or None: setting it (from any thread) ends run()
        # after the current tick.
        self.stop = stop

        # Stop when the person's bbox height reaches this fraction of the
        # frame. Higher = the robot comes closer before stopping.
        self.target_closeness = target_closeness
        self.turn_gain = turn_gain
        self.stride_gain = stride_gain
        self.max_stride = max_stride
        # Deadband on closeness, so the robot doesn't creep back and forth
        # hunting for an exact distance.
        self.closeness_tolerance = 0.08
        self.lost_grace_s = lost_grace_s
        self.bark = bark
        self.verbose = verbose

        self.state = "searching"
        self._lost_since = None
        self._last_report = 0.0
        self._last_bark = 0.0
        self.bark_cooldown_s = 6.0
        # Target seen last tick, so acquiring one is an edge, not a level.
        self._had_target = False

    def run(self, duration=None):
        """Stand and run step() at 50 Hz until Ctrl+C, `stop`, a halting
        fault or `duration` seconds."""
        if self._stopped():
            return
        gait = self.controller.gait
        gait.set_stand(True)

        self._banner()
        # Servos run at unlimited speed: ease from where the legs really are
        # to the gait's first pose before the first command (no-op dry).
        # While the runstop is engaged, step() ramps once torque is allowed.
        if not getattr(self.controller.driver, "runstopped", False):
            self.controller.ramp_from_measured()

        started = time.monotonic()
        next_tick = started

        try:
            while not (self.controller.halted or self._stopped()):
                now = time.monotonic()
                if duration is not None and now - started >= duration:
                    break

                self.step(now)

                next_tick += CONTROL_DT
                sleep_for = next_tick - time.monotonic()
                if sleep_for > 0:
                    time.sleep(sleep_for)
                else:
                    next_tick = time.monotonic()
        except KeyboardInterrupt:
            print("\ninterrupted")

    def _stopped(self):
        return self.stop is not None and self.stop.is_set()

    def step(self, now=None):
        """One 50Hz control tick."""
        now = now if now is not None else time.monotonic()
        bearing, age, count = self.vision.latest()
        fresh = bearing is not None and age <= MAX_BEARING_AGE_S

        if fresh:
            # Bark on ACQUIRING someone, not only on arrival: arrival is a
            # narrow distance band the robot may never settle in.
            if not self._had_target:
                self._maybe_bark()
            self._had_target = True
            self._lost_since = None
            stride, turn = self._pursue(bearing)
        else:
            self._had_target = False
            stride, turn = self._handle_lost(now)

        self.controller.manual_stride = stride
        self.controller.manual_turn = turn
        self.controller.step()

        if self.verbose:
            self._maybe_report(bearing if fresh else None, count)

    def _pursue(self, bearing):
        """Turn toward the person and close the distance."""
        # Proportional steering on the normalized horizontal offset, which
        # is already lens-independent.
        turn = _clamp(bearing.offset_frac * self.turn_gain, -1.0, 1.0)

        error = self.target_closeness - bearing.closeness
        if abs(error) <= self.closeness_tolerance:
            stride = 0.0
            self._set_state("arrived")
            self._maybe_bark()
        elif error > 0:
            # Too far away -- approach, but slow down while turning hard so
            # the robot pivots to face the person before charging at them.
            stride = _clamp(error * self.stride_gain, 0.0, self.max_stride)
            stride *= max(0.25, 1.0 - abs(turn))
            self._set_state("approaching")
        else:
            # Too close -- back off gently.
            stride = _clamp(error * self.stride_gain, -0.4, 0.0)
            self._set_state("backing off")

        return stride, turn

    def _handle_lost(self, now):
        """Person not visible: hold position, then give up steering."""
        if self._lost_since is None:
            self._lost_since = now
            self._set_state("lost")
        if now - self._lost_since > self.lost_grace_s:
            self._set_state("searching")
        return 0.0, 0.0

    def _maybe_bark(self):
        """Bark, unless we just did. Called on acquiring a target and again
        on arriving at one; the cooldown keeps that from becoming a stutter
        when both happen close together."""
        if not self.bark or self.voice is None:
            return False
        now = time.monotonic()
        if now - self._last_bark < self.bark_cooldown_s:
            return False
        self._last_bark = now
        if self.voice.bark():
            print("  -> woof")
            return True
        return False

    def _set_state(self, state):
        if state != self.state:
            self.state = state
            if self.verbose:
                print(f"  -> {state}")

    def _banner(self):
        print(f"\nFollowing. Stopping at closeness {self.target_closeness:.2f}"
              + (" | barking enabled" if self.bark else ""))
        print("Ctrl+C to stop.\n")

    def _maybe_report(self, bearing, count):
        now = time.monotonic()
        if now - self._last_report < 0.5:
            return
        self._last_report = now

        if bearing is None:
            print(f"  {self.state:<12s} | no target ({count} detected)")
            return
        print(f"  {self.state:<12s} | bearing {bearing.bearing_deg:+6.1f}deg | "
              f"closeness {bearing.closeness:.2f} -> {self.target_closeness:.2f} | "
              f"stride {self.controller.manual_stride:+.2f} "
              f"turn {self.controller.manual_turn:+.2f}")


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))
