#!/usr/bin/env python3
"""Drive QBi from the keyboard -- no gamepad needed.

    python3 -m qbi_behavior.qbi_keyboard_teleop              # dry run
    python3 -m qbi_behavior.qbi_keyboard_teleop --hardware   # actually move

Keys are MOMENTARY, like a stick: the robot moves while you hold one, and
coasts to a stop when you let go. Only one movement key is active at a time
and the newest wins, so rolling from w to a turns instead of doing both.

    w / s     forward / backward      hold to move
    a / d     turn left / right       hold to move
    SPACE     STOP now (also just let go)
    t         stand / sit toggle
    q         relax and quit          (Ctrl-C works too)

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

# Movement keys -> (stride, turn) at FULL authority. GaitEngine's
# locomotion_smoothing ramps them in over ~10 ticks, so a keypress behaves
# like pushing a stick to its stop rather than a step change at the servos.
# turn is +right, matching GaitEngine.set_command.
MOVEMENT_KEYS = {
    "w": (+1.0, 0.0),
    "s": (-1.0, 0.0),
    "a": (0.0, -1.0),
    "d": (0.0, +1.0),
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
  w / s   forward / backward (hold)    SPACE  STOP now
  a / d   turn left / right  (hold)    t      stand / sit toggle
                                       q      relax and quit
"""


class KeyboardHandler:
    """Stdin, shaped like a gamepad.

    Deliberately exposes only what RobotController._read_input() actually
    touches: `connected`, `axis()` for left_y/right_x, `was_pressed()` for
    cross/options, plus start/stop. Anything richer would be inventing a
    contract the controller never asked for.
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
        stride, turn = MOVEMENT_KEYS.get(self._held, (0.0, 0.0))
        if name == "left_y":
            return stride
        if name == "right_x":
            return turn
        return 0.0

    def button(self, name):
        return False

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
        ago. Discrete keys (t, q, SPACE) are still handled individually --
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
            # A repeat only counts if it is the SAME key arriving again
            # soon; a different key restarts the grace period, so switching
            # direction never inherits the old key's short timeout.
            if seen == self._held and (now - self._last_char_t) <= REPEAT_DETECT_S:
                self._repeating = True
            else:
                self._repeating = False
            self._held = seen
            self._last_char_t = now
            return

        if self._held is not None:
            timeout = self.key_timeout if self._repeating else self.tap_grace
            if now - self._last_char_t > timeout:
                self._release()

    def _release(self):
        self._held = None
        self._repeating = False

    def _discrete(self, key):
        if key == " ":
            self._release()              # panic stop, don't wait for expiry
        elif key == "t":
            self._edges.add("cross")     # what the pad calls stand/sit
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
        return teleop_main(rest, input_handler=handler)
    finally:
        # teleop_main stops the handler itself, but only once it has got as
        # far as building one. An early bail (bad port, safety refusing to
        # start) would otherwise leave the terminal in cbreak.
        handler.stop()


if __name__ == "__main__":
    sys.exit(main())
