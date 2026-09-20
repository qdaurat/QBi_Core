#!/usr/bin/env python3
"""Drive QBi from the keyboard -- no gamepad needed.

    python3 -m qbi_behavior.qbi_keyboard_teleop              # dry run
    python3 -m qbi_behavior.qbi_keyboard_teleop --hardware   # actually move

Keys are MOMENTARY, like a stick: the robot moves while you hold one, and
coasts to a stop when you let go. Only one movement key is active at a time
and the newest wins, so rolling from w to a strafes instead of doing both.

    w / s     walk forward / backward      hold to move
    a / d     strafe left / right          hold to move
    z / c     turn left / right            hold to move

    i / k     tilt forward / backward      hold  (= L2 + left stick Y)
    j / l     tilt left / right            hold  (= L2 + left stick X)
    u / o     rotate left / right          hold  (= L2 + right stick X)

    SPACE     STOP now (also just let go)
    t         stand / sit toggle
    b         bark (one press, one bark)
    q         relax and quit               (Ctrl-C works too)

The legs MARCH IN PLACE here -- they keep lifting and setting back down with
nothing commanded, which is what makes this the bench tool for tuning a foot
lift. qbi_controller_teleop stands still instead; pass --no-march-in-place to
match it.

The layout mirrors the gamepad rather than the other way round: WASD is
TRANSLATION (the pad's left stick) and z/c is rotation (its right stick X).
a/d used to be turn -- it is strafe now, which is the one piece of muscle
memory this change costs.

The six gesture keys imply the pad's L2, so holding one poses the body and
zeroes the walk exactly as the trigger does. That is why there is no
separate modifier key: a terminal has no way to report one being held.

HOW "HOLD" WORKS, because a terminal has no key-up event
--------------------------------------------------------
Holding a key makes the OS auto-repeat it, so a held key is a STREAM of
characters and a released key is silence. This reads that: the command
stays alive while characters keep arriving and expires when they stop.

The wrinkle is auto-repeat's initial delay -- press a key and you get one
character, then a ~0.5s gap, THEN the fast repeat train. A single short
expiry would stutter in that gap. So the expiry is adaptive: TAP_GRACE_S
after the first press (long enough to bridge the gap), dropping to
REPEAT_TIMEOUT_S once a repeat is actually seen, which is where a quick
release matters. Tune with --tap-grace / --key-timeout if your terminal's
repeat settings differ; over SSH they are your LOCAL terminal's.

One consequence worth knowing: a single tap still commands motion for up to
--tap-grace seconds, because at that moment a tap and a hold are
indistinguishable. Let go and it stops; hit SPACE to cut it immediately.

WHY THIS EXISTS, beyond convenience: it is the control experiment for the
gamepad. Every flag, and the entire gait -> IK -> servo bus path, is
qbi_controller_teleop's own -- this module contributes nothing but a
different source of two floats and two button edges. So if a motion looks
wrong here too, the gamepad and joystick_handler are ruled out and the
cause is downstream; if it only looks wrong with the pad, it is upstream.

KeyboardHandler duck-types JoystickHandler (connected / axis / was_pressed
/ start / stop), which is why no logic is duplicated: teleop's main() takes
it as `input_handler` and is otherwise unchanged.

SAFETY: dry run unless you pass --hardware.
"""

import argparse
import select
import sys
import termios
import time
import tty

from qbi_behavior.qbi_controller_teleop import main as teleop_main

# Movement keys -> (stick axis, value at FULL authority, is-a-gesture).
# GaitEngine's locomotion_smoothing ramps them in over ~10 ticks, so a
# keypress behaves like pushing a stick to its stop rather than a step change
# at the servos.
#
# The values here are STICK values, not robot directions: this handler's job
# is to look like a gamepad, and RobotController owns every sign conversion
# from a stick to a body axis. So "a" is left_x = -1 for the same reason a
# physical stick pushed left reads -1, and what that then MEANS (strafe left
# when walking, roll left when posing) is decided in exactly one place.
#
# The third field is the L2 modifier. A terminal cannot report a held
# modifier key, so the gesture keys carry it themselves: pressing one is
# indistinguishable, downstream, from holding L2 and pushing that stick.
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

# How long one press stays live before auto-repeat has proved itself. Must
# exceed the terminal's repeat DELAY (X11 default 0.5s) or a held key
# stutters at the start of every move.
TAP_GRACE_S = 0.55

# How long after the last repeat to declare the key released. Only used once
# repeats are confirmed, where the terminal is sending ~30/s, so this can be
# short -- it is the stop latency you actually feel.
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
    """Stdin, shaped like a gamepad.

    Deliberately exposes only what RobotController._read_input() actually
    touches: `connected`, `axis()` for left_x/left_y/right_x, `button()` for
    the L2 pose modifier, `was_pressed()` for cross/circle/options, plus
    start/stop. Anything richer would be inventing a contract the controller
    never asked for.
    """

    def __init__(self, verbose=True, tap_grace=TAP_GRACE_S,
                 key_timeout=REPEAT_TIMEOUT_S):
        self.verbose = verbose
        self.tap_grace = tap_grace
        self.key_timeout = key_timeout

        self._held = None          # movement key currently considered down
        self._last_char_t = 0.0    # when we last saw that key
        self._repeating = False    # has auto-repeat been confirmed?
        self._edges = set()
        self._fd = None
        self._saved = None

    # -- the JoystickHandler surface ---------------------------------------

    @property
    def connected(self):
        return self._fd is not None

    def start(self):
        """Put the terminal in cbreak so keys arrive without Enter.

        cbreak, NOT raw: raw would also swallow Ctrl-C and turn off the
        newline translation the status line depends on. cbreak drops line
        buffering and echo and leaves both alone.

        tty.setcbreak defaults to TCSAFLUSH, so anything typed BEFORE this
        point is discarded. That is wanted: keys mashed while the bus was
        opening should not become the robot's first command. Wait for
        "keyboard ready" before typing.
        """
        if not sys.stdin.isatty():
            print("!! stdin is not a terminal -- no keyboard control.\n"
                  "   Run this in a real terminal (not a pipe), or use "
                  "qbi_controller_teleop --stride/--turn for open loop.")
            return False
        self._fd = sys.stdin.fileno()
        self._saved = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)
        if self.verbose:
            print("keyboard ready." + KEY_HELP)
        return True

    def stop(self):
        """Always restore the terminal -- a half-raw shell is unusable."""
        if self._saved is not None and self._fd is not None:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._saved)
        self._saved = None
        self._fd = None

    def axis(self, name):
        self._pump()
        axis, value, _pose = MOVEMENT_KEYS.get(self._held, (None, 0.0, False))
        return value if axis == name else 0.0

    def button(self, name):
        """Only l2 is real here -- it is implied by the gesture keys."""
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
        """Drain stdin, then expire the held key if the repeats stopped.

        Draining keeps only the LAST movement character: a held key floods
        ~30/s and the control loop runs at 50Hz, so anything else would
        build a backlog and leave the robot acting on keys pressed seconds
        ago. Discrete keys (t, b, q, SPACE) are still handled individually --
        those are events, not a held state.

        Called from both axis() and was_pressed() rather than on a timer:
        it is a non-blocking select, so draining an already-empty stdin
        costs nothing and neither caller has to know who polls first.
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
        """Record a movement character as the currently-held key.

        A repeat only counts if it is the SAME key arriving again soon; a
        different key restarts the grace period, so switching direction
        never inherits the old key's short timeout and stutters before
        auto-repeat has got going.
        """
        self._repeating = (key == self._held
                           and (now - self._last_char_t) <= REPEAT_DETECT_S)
        self._held = key
        self._last_char_t = now

    def _release(self):
        self._held = None
        self._repeating = False

    def _discrete(self, key):
        if key == " ":
            self._release()              # panic stop, don't wait for expiry
        elif key == "t":
            self._edges.add("cross")     # what the pad calls stand/sit
        elif key == "b":
            self._edges.add("circle")    # what the pad calls bark
        elif key == "q":
            self._edges.add("options")   # what the pad calls relax-and-quit


def main(argv=None):
    """Hand a KeyboardHandler to the real controller and get out of the way."""
    # Keyboard-only flags are pulled out here; everything else is teleop's,
    # so its --help stays the single reference for the run options.
    kb = argparse.ArgumentParser(add_help=False)
    kb.add_argument("--tap-grace", type=float, default=TAP_GRACE_S,
                    metavar="SEC")
    kb.add_argument("--key-timeout", type=float, default=REPEAT_TIMEOUT_S,
                    metavar="SEC")
    kb_args, rest = kb.parse_known_args(argv)

    handler = KeyboardHandler(tap_grace=kb_args.tap_grace,
                              key_timeout=kb_args.key_timeout)
    try:
        # Marching in place is ON here and off in qbi_controller_teleop.
        # This is the bench tool: a repeatable foot lift with the robot
        # going nowhere is exactly what you want to watch while tuning, and
        # exactly what you do not want underfoot the rest of the time.
        # Passed as a DEFAULT rather than a literal argv entry, so
        # --no-march-in-place still works from here.
        return teleop_main(rest, input_handler=handler,
                           defaults={"march_in_place": True})
    finally:
        # teleop_main stops the handler itself, but only once it has got as
        # far as building one. An early bail (bad port, safety refusing to
        # start) would otherwise leave the terminal in cbreak.
        handler.stop()


if __name__ == "__main__":
    sys.exit(main())
