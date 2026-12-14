#!/usr/bin/env python3
"""Follow a person: turn toward them, walk up, stop at a polite distance.

    python3 -m qbi_behavior.qbi_following_person              # dry run
    python3 -m qbi_behavior.qbi_following_person --hardware   # really move
    python3 -m qbi_behavior.qbi_following_person --stream --bark

Steering is proportional control on the vision bearing; approach speed is
proportional to how far the target's `closeness` is from the setpoint. When
the person is lost the robot holds still for a grace period rather than
charging off toward where they used to be.

Ctrl+C to stop.
"""

import argparse
import sys
import time

from qbi_behavior.qbi_controller_teleop import RobotController, CONTROL_DT
from qbi_monitor.voice import Voice
from qbi_vision.camera import CameraError
from .vision_source import VisionSource

MAX_BEARING_AGE_S = 1.0


class FollowingPerson:
    """Proportional turn-and-approach controller driven by vision bearing."""

    def __init__(self, controller, vision, target_closeness=0.55,
                 turn_gain=1.6, stride_gain=2.5, max_stride=0.7,
                 lost_grace_s=2.0, bark=False, voice=None, verbose=True):
        self.controller = controller
        self.vision = vision
        # Shared with the safety monitor so the bark reaches the USB speaker
        # rather than HDMI, which is where ALSA's default sends it.
        self.voice = voice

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
        # Whether we had a usable target on the previous tick, so acquiring
        # one can be detected as an edge rather than a level.
        self._had_target = False

    def run(self, duration=None):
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
            while not self.controller.halted:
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

    def step(self, now=None):
        """One 50Hz control tick."""
        now = now if now is not None else time.monotonic()
        bearing, age, count = self.vision.latest()
        fresh = bearing is not None and age <= MAX_BEARING_AGE_S

        if fresh:
            # Bark on ACQUIRING someone, not only on reaching them. The
            # mission is "detect human -> follow -> bark", and arrival is a
            # narrow distance band the robot may never sit in -- stand a bit
            # too close or too far and it would approach or back off forever
            # without ever making a sound.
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


def build_parser():
    p = argparse.ArgumentParser(
        description="Follow a detected person.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--hardware", action="store_true",
                   help="drive the real servos (default is a dry run)")
    p.add_argument("--closeness", type=float, default=0.55, metavar="X",
                   help="stop when the person fills this much of frame height "
                        "(0..1, default 0.55)")
    p.add_argument("--turn-gain", type=float, default=1.6)
    p.add_argument("--stride-gain", type=float, default=2.5)
    p.add_argument("--max-stride", type=float, default=0.7, metavar="X",
                   help="cap on forward speed 0..1 (default 0.7)")
    p.add_argument("--search-first", action="store_true",
                   help="run the looking-for-person search before following")
    p.add_argument("--bark", action="store_true",
                   help="bark when a person is found, and again on arrival")
    p.add_argument("--no-safety", action="store_true",
                   help="disable the safety monitor (not recommended)")
    p.add_argument("--rate", type=float, default=8.0, metavar="HZ",
                   help="detection rate (default 8)")
    p.add_argument("--duration", type=float, default=None, metavar="SEC")
    p.add_argument("--stream", action="store_true",
                   help="serve the annotated feed at :8080")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--quiet", action="store_true")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)

    vision = VisionSource(rate_hz=args.rate, annotate=args.stream,
                          verbose=not args.quiet)
    if not vision.available:
        print("Person detection unavailable -- install ultralytics first.")
        return 1

    try:
        vision.start()
    except CameraError as exc:
        print(exc, file=sys.stderr)
        return 1

    server = None
    if args.stream:
        from qbi_vision.webstream import MJPEGServer
        server = MJPEGServer(port=args.port, title="QBi following person")
        server.start()
        print(f"watch at http://0.0.0.0:{args.port}/")

    voice = Voice(verbose=not args.quiet)

    driver = imu = monitor = None
    if args.hardware:
        from qbi_hardware.servo_driver import ServoDriver
        from qbi_hardware.imu.bno085 import BNO085
        from qbi_monitor.safety import SafetyMonitor

        driver = ServoDriver(verbose=not args.quiet)
        try:
            driver.open()
        except Exception as exc:
            print(f"Could not open the servo bus: {exc}")
            vision.stop()
            return 1

        # Same rule as qbi_controller_teleop: real servos means the IMU and the
        # safety monitor come up with them.
        imu = BNO085(verbose=not args.quiet)
        if imu.available:
            imu.start()
        else:
            print("IMU unavailable -- continuing without attitude telemetry")
            imu = None

        if not args.no_safety:
            monitor = SafetyMonitor(driver=driver, voice=voice,
                                    verbose=not args.quiet)
            if not monitor.start():
                print("Refusing to start -- see the fault above.")
                vision.stop()
                driver.close()
                return 2

    controller = RobotController(driver=driver, joystick=None, imu=imu,
                                 monitor=monitor, verbose=False)

    behavior = FollowingPerson(controller, vision,
                               target_closeness=args.closeness,
                               turn_gain=args.turn_gain,
                               stride_gain=args.stride_gain,
                               max_stride=args.max_stride,
                               bark=args.bark, voice=voice,
                               verbose=not args.quiet)
    try:
        if args.search_first:
            from .qbi_looking_for_person import LookingForPerson
            search = LookingForPerson(controller, vision,
                                      verbose=not args.quiet)
            if not search.run(timeout=60.0):
                print("\nNever found anyone to follow.")
                return 2

        if server:
            _pump_stream(behavior, server, args.duration)
        else:
            behavior.run(duration=args.duration)
    finally:
        controller.sit_and_stop()
        vision.stop()
        if server:
            server.stop()
        if imu:
            imu.stop()
        if driver:
            driver.close(relax=not controller.relaxed)
    return 2 if controller.halted else 0


def _pump_stream(behavior, server, duration):
    import threading
    done = threading.Event()

    def follow():
        try:
            behavior.run(duration=duration)
        finally:
            done.set()

    thread = threading.Thread(target=follow, daemon=True)
    thread.start()
    while not done.wait(0.05):
        frame = behavior.vision.annotated_frame()
        if frame is not None:
            server.publish(frame)
    thread.join(timeout=2.0)


if __name__ == "__main__":
    sys.exit(main())
