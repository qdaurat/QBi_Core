#!/usr/bin/env python3
"""The demo: find a person, look at them, walk up to them, bark.

    python3 -m qbi.apps.bark_demo                 # dry run: no servos
    python3 -m qbi.apps.bark_demo --stream        # + live video :8080
    python3 -m qbi.apps.bark_demo --hardware      # really walk

What it does, over and over:
  SEARCHING   nobody in view: turns in place in short bursts, pausing between
              them so YOLO gets sharp frames. The eyes look around.
  FOUND       someone appears: eyes `surprised`, BARK.
  FOLLOWING   turns toward them and walks up (FollowingPerson's control
              law), eyes `angry` and locked on the person's head.
  ARRIVED     close enough: stops, BARKS again (at most every 6 s).
  LOST        they left the frame: holds still, eyes `confused`; after
              --lost-grace seconds it goes back to SEARCHING.

The eyes start by themselves if they are not already running (and stop
again on exit); --no-eyes leaves them alone. The camera needs Raspberry Pi's
libcamera, which this script loads itself from ~/.local/libcamera (no
`source env.sh` needed). Ctrl+C sits the robot down and stops.
"""

import argparse
import os
import sys
import time
from pathlib import Path

from qbi.behavior.controller import RobotController
from qbi.behavior.follow import FollowingPerson, MAX_BEARING_AGE_S
from qbi.behavior.gait_options import add_gait_options, tune_gait
from qbi.hardware.gait import GaitEngine
from qbi import params

LIBCAMERA_ENV = Path.home() / ".local" / "libcamera" / "env.sh"

# Eye moods per state. A missing entry leaves the mood as it is.
STATE_MOODS = {
    "searching": "neutral",
    "found": "surprised",
    "approaching": "angry",
    "backing off": "angry",
    "arrived": "angry",
    "lost": "confused",
}
EYES_LOOK_EVERY_S = 0.2       # 5 Hz of `look` while someone is in view
EYES_LOOK_MIN_CHANGE = 0.05   # ...and only when the aim moved this much
FOUND_SHOW_S = 0.8            # how long `surprised` holds before `angry`


def eye_aim(bearing):
    """Eye gaze (x, y), -1..1, for a person at `bearing`.

    The eyes' +x is the ROBOT's left, while a bearing's offset is positive to
    the RIGHT of the image -- so x is the negated offset. y follows the
    person's head (head_frac: -1 top of frame, +1 bottom; eyes +y is up)."""
    x = max(-1.0, min(1.0, -bearing.offset_frac))
    y = max(-1.0, min(1.0, -getattr(bearing, "head_frac", 0.0)))
    return x, y


class FindFollowBark(FollowingPerson):
    """FollowingPerson plus a turning search and eyes that follow the target."""

    def __init__(self, controller, vision, eyes=None, search_turn=0.8,
                 search_burst_s=1.2, search_pause_s=0.8, **kwargs):
        kwargs.setdefault("bark", True)
        super().__init__(controller, vision, **kwargs)
        self.eyes = eyes
        self.search_turn = search_turn
        self.search_burst_s = search_burst_s
        self.search_pause_s = search_pause_s
        self._search_started = None
        self._last_look = 0.0
        self._last_aim = None
        self._found_at = None
        self._mood = None
        self._set_mood("neutral")

    # -- the tick ------------------------------------------------------------

    def step(self, now=None):
        now = now if now is not None else time.monotonic()
        bearing, age, _ = self.vision.latest()
        fresh = bearing is not None and age <= MAX_BEARING_AGE_S
        acquired = fresh and not self._had_target
        super().step(now)
        if acquired:
            self._found_at = now
            self._search_started = None
            self._set_mood(STATE_MOODS["found"])
            self._send("blink")
        if fresh:
            self._aim_eyes(bearing, now)
            if self._found_at is not None and now - self._found_at < FOUND_SHOW_S:
                return
            self._set_mood(STATE_MOODS.get(self.state))

    def _handle_lost(self, now):
        """Person not visible: hold still for the grace period, then turn
        in bursts looking for someone."""
        stride, turn = super()._handle_lost(now)
        self._set_mood(STATE_MOODS.get(self.state))
        if self.state != "searching":
            self._search_started = None
            return stride, turn
        if self._search_started is None:
            self._search_started = now
            self._last_aim = None
            self._send("look_around")
        cycle = self.search_burst_s + self.search_pause_s
        into = (now - self._search_started) % cycle
        return 0.0, (self.search_turn if into < self.search_burst_s else 0.0)

    # -- eyes ----------------------------------------------------------------

    def _aim_eyes(self, bearing, now):
        if now - self._last_look < EYES_LOOK_EVERY_S:
            return
        aim = eye_aim(bearing)
        if (self._last_aim is not None
                and max(abs(a - b) for a, b in zip(aim, self._last_aim)) < EYES_LOOK_MIN_CHANGE):
            return
        self._last_look, self._last_aim = now, aim
        self._send(f"look {aim[0]:.2f} {aim[1]:.2f}")

    def _set_mood(self, mood):
        if mood and mood != self._mood:
            self._mood = mood
            self._send(mood)

    def _send(self, line):
        if self.eyes is not None:
            self.eyes.send(line)

    def _banner(self):
        print("\nFind, follow, bark. "
              f"Stops at closeness {self.target_closeness:.2f}"
              + (" | barking" if self.bark else " | silent")
              + (" | eyes" if self.eyes is not None else " | no eyes"))
        print("Ctrl+C to stop.\n")


# -- setup -------------------------------------------------------------------

def with_libcamera(argv):
    """Re-run this process with Raspberry Pi's libcamera loaded, if it is
    installed and not loaded yet. LD_LIBRARY_PATH is only read at process
    start, so setting it from inside Python is too late -- hence the exec."""
    if not LIBCAMERA_ENV.exists() or os.environ.get("QBI_LIBCAMERA_LOADED"):
        return
    env = dict(os.environ, QBI_LIBCAMERA_LOADED="1")
    for line in LIBCAMERA_ENV.read_text().splitlines():
        line = line.strip()
        if not line.startswith("export ") or "=" not in line:
            continue
        name, value = line[len("export "):].split("=", 1)
        path = value.split("$", 1)[0].rstrip(":")
        old = env.get(name, "")
        env[name] = path + (":" + old if old else "")
    os.execve(sys.executable, [sys.executable, "-m", __spec__.name, *argv], env)


def build_parser():
    p = argparse.ArgumentParser(
        description="Find a person, look at them, walk up, bark.",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    p.add_argument("--hardware", action="store_true",
                   help="drive the real servos (default is a dry run)")
    p.add_argument("--stream", action="store_true",
                   help="serve the annotated camera feed (http://<robot>:PORT)")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--no-bark", action="store_true", help="stay silent")
    p.add_argument("--no-eyes", action="store_true",
                   help="do not start or drive the eyes")
    p.add_argument("--closeness", type=float, default=0.55, metavar="X",
                   help="stop when the person fills this much of the frame "
                        "height, 0..1 (default 0.55)")
    p.add_argument("--max-stride", type=float, default=1.0, metavar="X",
                   help="cap on forward speed 0..1 (default 1.0 = full stride)")
    p.add_argument("--turn-gain", type=float, default=1.6)
    p.add_argument("--search-turn", type=float, default=0.8, metavar="X",
                   help="turn speed while searching 0..1, + = right (default 0.8)")
    p.add_argument("--lost-grace", type=float, default=2.0, metavar="SEC",
                   help="hold still this long after losing someone (default 2)")
    p.add_argument("--rate", type=float, default=8.0, metavar="HZ",
                   help="detection rate (default 8)")
    p.add_argument("--duration", type=float, default=None, metavar="SEC")
    p.add_argument("--no-safety", action="store_true",
                   help="disable the safety monitor (not recommended)")
    p.add_argument("--stand-height", type=float, default=params.STAND_HEIGHT_MM,
                   metavar="MM", help=f"body height while walking "
                   f"(default {params.STAND_HEIGHT_MM:g})")
    add_gait_options(p)
    p.add_argument("--quiet", action="store_true")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:                                       # refuse bad gait settings up front
        tune_gait(GaitEngine(), args, check=False)
    except ValueError as exc:
        print(f"Bad gait setting: {exc}")
        return 2

    from qbi.vision.process import VisionProcess
    from qbi.eyes.command_link import EyesClient, start_eyes, stop_eyes
    from qbi.monitor.voice import Voice
    from qbi.vision.camera import CameraError

    verbose = not args.quiet
    # Vision runs in its own process: in this one it delays the servo bus's
    # turnaround and servos drop out (see qbi.vision.process).
    vision = VisionProcess(rate_hz=args.rate,
                           stream_port=args.port if args.stream else None,
                           title="QBi find, follow, bark", verbose=verbose)
    if not vision.available:
        print("Person detection unavailable -- install ultralytics first.")
        return 1
    try:
        vision.start()
    except CameraError as exc:
        print(exc, file=sys.stderr)
        return 1

    eyes_proc = eyes = None
    if not args.no_eyes:
        eyes_proc = start_eyes()
        eyes = EyesClient()

    if args.stream:
        print(f"watch at http://<robot>:{args.port}/")

    voice = Voice(verbose=verbose)
    driver = monitor = controller = None
    try:
        if args.hardware:
            from qbi.hardware.servo_driver import ServoDriver
            from qbi.monitor.safety import SafetyMonitor

            driver = ServoDriver(verbose=verbose)
            try:
                driver.open()
            except Exception as exc:
                print(f"Could not open the servo bus: {exc}")
                driver = None
                return 1
            if not args.no_safety:
                monitor = SafetyMonitor(driver=driver, voice=voice, verbose=verbose)
                if not monitor.start():
                    print("Refusing to start -- see the fault above.")
                    return 2

        controller = RobotController(driver=driver, monitor=monitor,
                                     stand_height=args.stand_height,
                                     verbose=False)
        tune_gait(controller.gait, args)
        behavior = FindFollowBark(controller, vision, eyes=eyes,
                                  search_turn=args.search_turn,
                                  target_closeness=args.closeness,
                                  turn_gain=args.turn_gain,
                                  max_stride=args.max_stride,
                                  lost_grace_s=args.lost_grace,
                                  bark=not args.no_bark, voice=voice,
                                  verbose=verbose)
        try:
            behavior.run(duration=args.duration)
        finally:
            controller.sit_and_stop()
        return 2 if controller.halted else 0
    finally:
        vision.stop()
        if eyes is not None:
            eyes.send("neutral")
        stop_eyes(eyes_proc)
        if driver:
            driver.close(relax=controller is None or not controller.relaxed)


if __name__ == "__main__":
    with_libcamera(sys.argv[1:])          # before anything opens the camera
    sys.exit(main())
