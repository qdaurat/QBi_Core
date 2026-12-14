#!/usr/bin/env python3
"""Walk QBi from the keyboard.

    python3 -m qbi.demos.walk_keyboard                 # dry run, no servos
    python3 -m qbi.demos.walk_keyboard --hardware      # really move
    python3 -m qbi.demos.walk_keyboard --hardware --servo-log run.csv
    python3 -m qbi.demos.walk_keyboard --stride 0.5    # open loop, stdin not a tty

Keys are momentary, like a stick: the robot moves while one is held and
coasts to a stop when it is let go. One movement key at a time; the newest
wins.

    w / s     walk forward / backward
    a / d     strafe left / right
    z / c     turn left / right

    i / k     tilt forward / backward      (the body poses, feet planted)
    j / l     tilt left / right
    u / o     rotate left / right

    SPACE     stop now
    t         stand / sit toggle
    b         bark
    q         relax and quit               (Ctrl-C works too)

KeyboardHandler looks like a gamepad to RobotController (see
qbi.behavior.controller): WASD is the left stick, z/c the right stick X, and
the gesture keys are the same sticks with l2 held, since a terminal cannot
report a held modifier.

A terminal has no key-up event. A held key is a stream of auto-repeated
characters and a released one is silence, so a key stays down while
characters keep arriving. After the first press it stays live for
--tap-grace (long enough to bridge the auto-repeat delay), then for
--key-timeout after each repeat. So a single tap moves the robot for up to
--tap-grace seconds; SPACE cuts it at once. Over SSH the repeat settings are
your local terminal's.

The robot stands still with nothing pressed; --march-in-place keeps the legs
stepping, for watching a foot lift. Dry run unless --hardware.
"""

import argparse
import select
import signal
import sys
import termios
import time
import tty

from qbi import params
from qbi.behavior.controller import RobotController
from qbi.behavior.gait_options import add_gait_options, tune_gait
from qbi.hardware.gait import GaitEngine

# Movement key -> (stick axis, value, implies l2). Values are STICK values
# (+1 up / right); RobotController owns every stick -> body-axis sign.
# GaitEngine's smoothing ramps them in, so a press acts like pushing a stick
# to its stop.
MOVEMENT_KEYS = {
    #      axis        value   pose?
    "w": ("left_y",    +1.0,   False),   # walk forward
    "s": ("left_y",    -1.0,   False),   # walk backward
    "a": ("left_x",    -1.0,   False),   # strafe left
    "d": ("left_x",    +1.0,   False),   # strafe right
    "z": ("right_x",   -1.0,   False),   # turn left
    "c": ("right_x",   +1.0,   False),   # turn right

    "i": ("left_y",    +1.0,   True),    # tilt forward
    "k": ("left_y",    -1.0,   True),    # tilt backward
    "j": ("left_x",    -1.0,   True),    # tilt left
    "l": ("left_x",    +1.0,   True),    # tilt right
    "u": ("right_x",   -1.0,   True),    # rotate left
    "o": ("right_x",   +1.0,   True),    # rotate right
}

# How long one press stays live before auto-repeat has started. Must exceed
# the terminal's repeat delay (X11 default 0.5s) or a held key stutters.
TAP_GRACE_S = 0.55

# How long after the last repeat a key counts as released, once repeats are
# confirmed (~30/s). This is the stop latency you feel.
REPEAT_TIMEOUT_S = 0.12

# Two characters closer together than this mean auto-repeat has started.
REPEAT_DETECT_S = 0.25

KEY_HELP = """
  WALK (hold)                GESTURES (hold)            SPACE  STOP now
    w / s  forward / back      i / k  tilt fwd / back    t      stand / sit
    a / d  strafe l / r        j / l  tilt left / right  b      bark
    z / c  turn   l / r        u / o  rotate left/right  q      relax and quit
"""


class KeyboardHandler:
    """Stdin, shaped like the pad RobotController reads: `connected`,
    `axis()`, `button("l2")`, `was_pressed()` for cross/circle/options, and
    start/stop."""

    def __init__(self, verbose=True, tap_grace=TAP_GRACE_S,
                 key_timeout=REPEAT_TIMEOUT_S):
        self.verbose = verbose
        self.tap_grace = tap_grace
        self.key_timeout = key_timeout

        self._held = None          # movement key currently considered down
        self._last_char_t = 0.0    # when that key last arrived
        self._repeating = False    # has auto-repeat been confirmed?
        self._edges = set()
        self._fd = None
        self._saved = None

    # -- the pad surface ---------------------------------------------------

    @property
    def connected(self):
        return self._fd is not None

    def start(self):
        """Put the terminal in cbreak so keys arrive without Enter.

        cbreak, not raw: raw would swallow Ctrl-C and the newline
        translation the status line needs. setcbreak flushes pending input,
        so keys typed while the bus was opening are discarded on purpose.
        """
        if not sys.stdin.isatty():
            print("!! stdin is not a terminal -- no keyboard control.\n"
                  "   Run this in a real terminal (not a pipe), or use "
                  "--stride/--turn/--strafe for open loop.")
            return False
        self._fd = sys.stdin.fileno()
        self._saved = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)
        if self.verbose:
            print("keyboard ready." + KEY_HELP)
        return True

    def stop(self):
        """Restore the terminal. Safe to call more than once."""
        if self._saved is not None and self._fd is not None:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._saved)
        self._saved = None
        self._fd = None

    def axis(self, name):
        self._pump()
        axis, value, _pose = MOVEMENT_KEYS.get(self._held, (None, 0.0, False))
        return value if axis == name else 0.0

    def button(self, name):
        """Only l2 exists here, implied by the gesture keys."""
        self._pump()
        if name != "l2" or self._held is None:
            return False
        return MOVEMENT_KEYS[self._held][2]

    def was_pressed(self, name):
        """True if that button went down since the last call. Consumes it."""
        self._pump()
        if name in self._edges:
            self._edges.discard(name)
            return True
        return False

    # -- internals ---------------------------------------------------------

    def _pump(self):
        """Drain stdin (non-blocking), then expire the held key if the
        repeats stopped.

        Only the LAST movement character counts, so a ~30/s repeat stream
        never builds a backlog of stale commands. Discrete keys are handled
        one by one.
        """
        now = time.monotonic()
        seen = None
        if self._fd is not None:
            while select.select([sys.stdin], [], [], 0)[0]:
                ch = sys.stdin.read(1)
                if not ch:
                    break
                key = ch.lower()
                if key in MOVEMENT_KEYS:
                    seen = key            # newest movement key wins
                else:
                    self._discrete(key)

        if seen is not None:
            self._note_key(seen, now)
            return

        if self._held is not None:
            timeout = self.key_timeout if self._repeating else self.tap_grace
            if now - self._last_char_t > timeout:
                self._release()

    def _note_key(self, key, now):
        """Record a movement character as the held key. Only the same key
        arriving again soon counts as a repeat; a different key restarts the
        grace period instead of inheriting the short repeat timeout."""
        self._repeating = (key == self._held
                           and (now - self._last_char_t) <= REPEAT_DETECT_S)
        self._held = key
        self._last_char_t = now

    def _release(self):
        self._held = None
        self._repeating = False

    def _discrete(self, key):
        if key == " ":
            self._release()              # stop now, don't wait for expiry
        elif key == "t":
            self._edges.add("cross")     # stand / sit
        elif key == "b":
            self._edges.add("circle")    # bark
        elif key == "q":
            self._edges.add("options")   # quit


def build_parser():
    p = argparse.ArgumentParser(
        description="Walk QBi from the keyboard (50 Hz gait loop).",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--hardware", action="store_true",
                   help="drive the real servos (default is a dry run)")
    p.add_argument("--no-safety", action="store_true",
                   help="disable the safety monitor entirely (not recommended)")
    p.add_argument("--no-runstop", action="store_true",
                   help="drive the servos WITHOUT the button runstop daemon "
                        "(bench only; same as QBI_NO_RUNSTOP=1)")
    p.add_argument("--retry-after", type=float, default=60.0, metavar="SEC",
                   help="seconds to stay relaxed after a fault (default 60)")
    p.add_argument("--max-retries", type=int, default=3,
                   help="give up after this many faults (default 3)")
    p.add_argument("--stride", type=float, default=0.0, metavar="X",
                   help="open-loop forward speed -1..1, used when stdin is "
                        "not a terminal")
    p.add_argument("--turn", type=float, default=0.0, metavar="X",
                   help=f"open-loop turn rate -1..1, + is RIGHT; full is "
                        f"{params.MAX_TURN_DEG:g}deg of body yaw per step "
                        f"cycle")
    p.add_argument("--strafe", type=float, default=0.0, metavar="X",
                   help="open-loop sideways speed -1..1, + is LEFT")
    p.add_argument("--no-voice", action="store_true",
                   help="skip the speaker entirely -- a bark then just prints")
    p.add_argument("--stand", action="store_true",
                   help="start standing instead of sitting")
    p.add_argument("--stand-height", type=float,
                   default=params.STAND_HEIGHT_MM, metavar="MM",
                   help=f"body height when standing "
                        f"(default {params.STAND_HEIGHT_MM:.0f}mm)")
    p.add_argument("--body-shift-y-mm", type=float,
                   default=params.BODY_SHIFT_Y_MM, metavar="MM",
                   help=f"how far the body leans sideways, away from the "
                        f"lifting foot; a centred CoM sits exactly on every "
                        f"support-triangle edge. 0 disables it "
                        f"(default {params.BODY_SHIFT_Y_MM:.0f}mm)")
    p.add_argument("--stance-x-offset-mm", type=float,
                   default=params.STANCE_X_OFFSET_MM, metavar="MM",
                   help=f"where each foot plants relative to its hip_aa axis "
                        f"(+forward) "
                        f"(default {params.STANCE_X_OFFSET_MM:+.0f}mm)")
    p.add_argument("--gait", default=params.GAIT, choices=("walk", "trot"),
                   help=f"walk = 4-beat crawl, three feet always down. "
                        f"trot = diagonal pairs, only two feet down, so it "
                        f"rocks. Default {params.GAIT}")
    add_gait_options(p)
    p.add_argument("--march-in-place", dest="march_in_place",
                   action="store_true", default=params.MARCH_IN_PLACE,
                   help="keep the legs cycling with nothing commanded (a "
                        "tuning aid: a repeatable foot lift to watch). "
                        f"Default {params.MARCH_IN_PLACE}")
    p.add_argument("--no-march-in-place", dest="march_in_place",
                   action="store_false",
                   help="stand still when nothing is commanded")
    p.add_argument("--no-sync", action="store_true",
                   help="disable coordinated motion (each joint's own "
                        "Goal_Velocity so all finish together); without it "
                        "the foot bows off its path mid-swing")
    p.add_argument("--speed", type=int, default=None, metavar="N",
                   help="servo Goal_Velocity; 0 = unlimited (the default). "
                        "A positive value SLOWS the joints and will make a "
                        "trot stutter")
    p.add_argument("--ramp", type=float, default=1.5, metavar="SEC",
                   help="ease from the servos' measured pose into the gait "
                        "over this long at startup (default 1.5, 0 = off)")
    p.add_argument("--duration", type=float, default=None, metavar="SEC",
                   help="stop automatically after this long")
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--servo-log", metavar="PATH", default=None,
                   help="write every servo telemetry sample to this CSV "
                        "(commanded vs measured angle, load, temperature, "
                        "faults, failed reads); with --hardware only")
    p.add_argument("--tap-grace", type=float, default=TAP_GRACE_S,
                   metavar="SEC",
                   help=f"how long one key press stays live before "
                        f"auto-repeat starts (default {TAP_GRACE_S})")
    p.add_argument("--key-timeout", type=float, default=REPEAT_TIMEOUT_S,
                   metavar="SEC",
                   help=f"silence after a repeat that counts as release "
                        f"(default {REPEAT_TIMEOUT_S})")
    p.add_argument("--quiet", action="store_true")
    return p


def main(argv=None, pad=None, voice=None, on_controller=None):
    """Walk the robot. With no hooks this is the keyboard program.

    For qbi.app.teleop: `pad` replaces the keyboard with anything shaped like
    KeyboardHandler, `voice` the speaker with anything shaped like Voice, and
    `on_controller(controller)` is called once before the loop starts.
    """
    args = build_parser().parse_args(argv)
    try:                                       # refuse bad gait settings up front
        tune_gait(GaitEngine(gait=args.gait), args, check=False)
    except ValueError as exc:
        print(f"Bad gait setting: {exc}")
        return 2
    if pad is None:
        pad = KeyboardHandler(verbose=not args.quiet, tap_grace=args.tap_grace,
                              key_timeout=args.key_timeout)
    try:
        return _run(args, pad, voice, on_controller)
    finally:
        pad.stop()                 # never leave the terminal in cbreak


def _run(args, pad, voice=None, on_controller=None):
    pad.start()

    driver = None
    if args.hardware:
        from qbi.hardware.servo_driver import ServoDriver
        driver = ServoDriver(
            port=args.port,
            speed=params.SERVO_SPEED if args.speed is None else args.speed,
            verbose=not args.quiet,
            runstop=not args.no_runstop)
        try:
            driver.open()
        except Exception as exc:
            print(f"Could not open the servo bus on {args.port}: {exc}")
            print("Fix the connection, or drop --hardware for a dry run.")
            return 1

    # One Voice for the process, shared by the safety monitor and the
    # controller, so they do not race for the ALSA device. Built in a dry
    # run too: it only reads /proc/asound/cards.
    if voice is None and not args.no_voice:
        from qbi.monitor.voice import Voice
        voice = Voice(verbose=not args.quiet)

    monitor = None
    if args.hardware and not args.no_safety:
        from qbi.monitor.safety import SafetyMonitor
        monitor = SafetyMonitor(driver=driver,
                                voice=voice,
                                retry_after_s=args.retry_after,
                                max_retries=args.max_retries,
                                verbose=not args.quiet)
        if not monitor.start():
            print("Refusing to start -- see the fault above.")
            driver.close()
            return 2

    servo_log = None
    if args.servo_log:
        if driver is None:
            print("--servo-log needs --hardware (a dry run reads no servos); "
                  "ignoring it")
        else:
            from qbi.monitor.servo_log import ServoLog
            servo_log = ServoLog(args.servo_log, driver.joint_names,
                                 driver.servo_ids,
                                 to_degrees=driver.steps_to_degrees)
            print(f"Servo telemetry -> {args.servo_log}")

    controller = RobotController(driver=driver, pad=pad,
                                 monitor=monitor, servo_log=servo_log,
                                 stand_height=args.stand_height,
                                 body_shift_y_mm=args.body_shift_y_mm,
                                 stance_x_offset_mm=args.stance_x_offset_mm,
                                 ramp_seconds=args.ramp,
                                 sync_moves=not args.no_sync,
                                 gait=args.gait,
                                 march_in_place=args.march_in_place,
                                 voice=voice,
                                 verbose=not args.quiet)
    tune_gait(controller.gait, args)        # validated before the bus opened
    controller.manual_stride = args.stride
    controller.manual_turn = args.turn
    controller.manual_strafe = args.strafe
    if args.stand or args.stride or args.turn or args.strafe:
        controller.gait.set_stand(True)
    if on_controller is not None:
        on_controller(controller)

    # SIGTERM lands the robot the same way Ctrl+C does.
    signal.signal(signal.SIGTERM, lambda *_: setattr(controller, "running", False))

    try:
        controller.run(duration=args.duration)
        controller.sit_and_stop()
    finally:
        if servo_log:
            servo_log.close()
            print(f"Servo telemetry: {servo_log.rows} rows in {servo_log.path}")
        if driver:
            # After a fault torque is already off; don't reopen the bus to
            # relax again.
            driver.close(relax=not controller.relaxed)

    return 2 if controller.halted else 0      # non-zero = ended in a fault


if __name__ == "__main__":
    sys.exit(main())
