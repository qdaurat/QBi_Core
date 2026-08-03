#!/usr/bin/env python3
"""Look for a person: stand up, turn slowly, stop when someone is found.

    python3 -m qbi_behavior.qbi_looking_for_person              # dry run
    python3 -m qbi_behavior.qbi_looking_for_person --hardware   # really move
    python3 -m qbi_behavior.qbi_looking_for_person --stream     # watch at :8080

The robot sweeps in one direction, reverses after `--sweep` seconds so it
doesn't just spin forever in one place, and stops the moment vision reports
a person. On finding someone it exits 0, which makes it composable:

    python3 -m qbi_behavior.qbi_looking_for_person --hardware && \\
    python3 -m qbi_behavior.qbi_following_person --hardware

Ctrl+C to stop.
"""

import argparse
import sys
import time

from qbi_controller.run_controller import RobotController, CONTROL_DT
from qbi_vision.camera import CameraError
from .vision_source import VisionSource

# How long a sighting stays actionable. Vision runs at ~8Hz, so anything
# older than this means detection has stalled, not that the person moved.
MAX_BEARING_AGE_S = 1.0


class LookingForPerson:
    """Sweep-and-scan search behavior."""

    def __init__(self, controller, vision, turn_rate=0.35, sweep_seconds=6.0,
                 settle_frames=3, verbose=True):
        self.controller = controller
        self.vision = vision
        self.turn_rate = turn_rate
        self.sweep_seconds = sweep_seconds
        # Require the target to persist for a few detection cycles before
        # declaring success, so one false positive doesn't end the search.
        self.settle_frames = settle_frames
        self.verbose = verbose

        self.direction = 1.0
        self.found = False
        self._consecutive_sightings = 0
        self._last_sweep_flip = 0.0
        self._last_report = 0.0

    def run(self, timeout=None):
        """Search until a person is found, timeout elapses, or Ctrl+C.

        Returns True if a person was found.
        """
        gait = self.controller.gait
        gait.set_gait("walk")   # slow and stable; we're looking, not racing
        gait.set_stand(True)

        started = time.monotonic()
        self._last_sweep_flip = started
        next_tick = started

        self._banner()
        try:
            while True:
                now = time.monotonic()
                if timeout is not None and now - started >= timeout:
                    self._say("search timed out")
                    break

                if self._scan_step(now):
                    self.found = True
                    break

                next_tick += CONTROL_DT
                sleep_for = next_tick - time.monotonic()
                if sleep_for > 0:
                    time.sleep(sleep_for)
                else:
                    next_tick = time.monotonic()
        except KeyboardInterrupt:
            print("\ninterrupted")
        return self.found

    def _scan_step(self, now):
        """One 50Hz tick. Returns True when the search should end."""
        bearing, age, count = self.vision.latest()
        fresh = bearing is not None and age <= MAX_BEARING_AGE_S

        if fresh:
            self._consecutive_sightings += 1
        else:
            self._consecutive_sightings = 0

        if self._consecutive_sightings >= self.settle_frames:
            # Stop turning and let the gait settle before handing off.
            self.controller.gait.set_command(0.0, 0.0)
            for _ in range(10):
                self.controller.step()
                time.sleep(CONTROL_DT)
            self._say(f"person found at {bearing.bearing_deg:+.1f}deg "
                      f"(closeness {bearing.closeness:.2f})")
            return True

        # Reverse the sweep periodically so we cover the same arc rather
        # than continuously yawing in one direction.
        if now - self._last_sweep_flip >= self.sweep_seconds:
            self.direction *= -1.0
            self._last_sweep_flip = now
            self._say(f"sweeping {'right' if self.direction > 0 else 'left'}")

        self.controller.manual_turn = self.direction * self.turn_rate
        self.controller.manual_stride = 0.0
        self.controller.step()

        if self.verbose:
            self._maybe_report(count, age)
        return False

    def _banner(self):
        print(f"\nSearching for a person "
              f"(turn {self.turn_rate:.2f}, flip every {self.sweep_seconds:g}s)")
        print("Ctrl+C to stop.\n")

    def _maybe_report(self, count, age):
        now = time.monotonic()
        if now - self._last_report < 1.0:
            return
        self._last_report = now
        seen = f"{count} detected" if count else "nothing seen"
        stale = "" if age < MAX_BEARING_AGE_S else f" (vision {age:.1f}s stale)"
        print(f"  scanning {'right' if self.direction > 0 else 'left ':5s} | "
              f"{seen}{stale}")

    def _say(self, message):
        if self.verbose:
            print(f"  -> {message}")


def build_parser():
    p = argparse.ArgumentParser(
        description="Search for a person by turning in place.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--hardware", action="store_true",
                   help="drive the real servos (default is a dry run)")
    p.add_argument("--turn-rate", type=float, default=0.35, metavar="X",
                   help="turn speed 0..1 while scanning (default 0.35)")
    p.add_argument("--sweep", type=float, default=6.0, metavar="SEC",
                   help="seconds before reversing the sweep (default 6)")
    p.add_argument("--timeout", type=float, default=None, metavar="SEC",
                   help="give up after this long")
    p.add_argument("--rate", type=float, default=8.0, metavar="HZ",
                   help="detection rate (default 8)")
    p.add_argument("--stream", action="store_true",
                   help="serve the annotated feed at :8080")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--no-safety", action="store_true",
                   help="disable the safety monitor (not recommended)")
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
        server = MJPEGServer(port=args.port, title="QBi looking for person")
        server.start()
        print(f"watch at http://0.0.0.0:{args.port}/")

    driver = imu = monitor = None
    if args.hardware:
        from qbi_hardware.servo_driver import ServoDriver
        from qbi_imu.bno085 import BNO085
        from qbi_monitor.safety import SafetyMonitor

        driver = ServoDriver(verbose=not args.quiet)
        try:
            driver.open()
        except Exception as exc:
            print(f"Could not open the servo bus: {exc}")
            vision.stop()
            return 1

        # Real servos means the IMU and safety monitor come up too.
        imu = BNO085(verbose=not args.quiet)
        if imu.available:
            imu.start()
        else:
            print("IMU unavailable -- continuing WITHOUT fall detection")
            imu = None

        if not args.no_safety:
            monitor = SafetyMonitor(driver=driver, imu=imu,
                                    verbose=not args.quiet)
            if not monitor.start():
                print("Refusing to start -- see the fault above.")
                vision.stop()
                driver.close()
                return 2

    controller = RobotController(driver=driver, joystick=None, imu=imu,
                                 monitor=monitor, verbose=False)
    behavior = LookingForPerson(controller, vision,
                                turn_rate=args.turn_rate,
                                sweep_seconds=args.sweep,
                                verbose=not args.quiet)

    try:
        if server:
            _pump_stream(behavior, server, args.timeout)
        else:
            behavior.run(timeout=args.timeout)
    finally:
        controller.sit_and_stop()
        vision.stop()
        if server:
            server.stop()
        if imu:
            imu.stop()
        if driver:
            driver.close(relax=not controller.relaxed)

    if behavior.found:
        print("\nFound someone.")
        return 0
    print("\nNo one found.")
    return 2


def _pump_stream(behavior, server, timeout):
    """Run the search while forwarding annotated frames to the browser."""
    import threading
    done = threading.Event()

    def search():
        try:
            behavior.run(timeout=timeout)
        finally:
            done.set()

    thread = threading.Thread(target=search, daemon=True)
    thread.start()
    while not done.wait(0.05):
        frame = behavior.vision.annotated_frame()
        if frame is not None:
            server.publish(frame)
    thread.join(timeout=2.0)


if __name__ == "__main__":
    sys.exit(main())
