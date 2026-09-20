#!/usr/bin/env python3
"""KeyboardHandler checks. No terminal, no hardware.

    python3 qbi_dev_tests/test_keyboard_teleop.py

The handler's whole job is to be INDISTINGUISHABLE from a gamepad, because
that is what makes qbi_keyboard_teleop a control experiment: if a motion
looks wrong through the pad and wrong through the keyboard, the pad and
joystick_handler are ruled out. Anything that drifts between the two
mappings quietly destroys that property, so it is pinned here.

The parts that need a real tty (cbreak, select on stdin) are not exercised;
what is tested is the key -> stick translation and the hold/expire logic,
which is where the behaviour actually lives.
"""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_behavior.qbi_keyboard_teleop import (  # noqa: E402
    KeyboardHandler, MOVEMENT_KEYS)
from qbi_behavior.joystick_handler import AXES, BUTTONS  # noqa: E402


def held(key):
    """A handler with `key` already down and no stdin attached.

    _fd stays None so _pump() does no reading; the expiry clock is pushed
    forward so the key is not immediately treated as released.
    """
    handler = KeyboardHandler(verbose=False)
    handler._held = key
    handler._last_char_t = time.monotonic() + 3600.0
    return handler


# -- the mapping matches the gamepad --------------------------------------

def test_every_key_drives_a_real_gamepad_axis():
    """A typo like "left-y" would silently do nothing at all: axis() returns
    0.0 for names it does not know, and RobotController never complains."""
    for key, (axis, _value, _pose) in MOVEMENT_KEYS.items():
        assert axis in AXES, f"key {key!r} maps to unknown axis {axis!r}"


def test_walk_keys_mirror_the_left_and_right_sticks():
    """WASD is TRANSLATION (the pad's left stick) and z/c is rotation (its
    right stick X), so the two control paths command the same thing."""
    assert held("w").axis("left_y") == +1.0
    assert held("s").axis("left_y") == -1.0
    assert held("a").axis("left_x") == -1.0     # stick left
    assert held("d").axis("left_x") == +1.0
    assert held("z").axis("right_x") == -1.0
    assert held("c").axis("right_x") == +1.0


def test_only_the_pressed_axis_moves():
    """One held key is one stick axis. A key that leaked onto a second axis
    would make the robot walk diagonally when asked to go straight."""
    handler = held("w")
    assert handler.axis("left_x") == 0.0
    assert handler.axis("right_x") == 0.0


def test_no_key_held_is_a_centred_stick():
    handler = KeyboardHandler(verbose=False)
    for axis in AXES:
        assert handler.axis(axis) == 0.0
    assert handler.button("l2") is False


# -- the gesture keys carry their own L2 ----------------------------------

def test_gesture_keys_imply_the_pose_modifier():
    """A terminal cannot report a held modifier, so the gesture keys are the
    modifier. Without this the keyboard would WALK when asked to tilt."""
    for key in ("i", "k", "j", "l", "u", "o"):
        assert held(key).button("l2") is True, f"{key!r} did not imply L2"


def test_walk_keys_do_not_imply_the_pose_modifier():
    for key in ("w", "s", "a", "d", "z", "c"):
        assert held(key).button("l2") is False, f"{key!r} wrongly implied L2"


def test_gesture_keys_use_the_same_axes_as_the_walk_keys():
    """The pad reaches a gesture by holding L2 and pushing the SAME stick,
    so the keyboard's gesture keys must produce the same axis values -- the
    L2 flag is the only difference. Anything else and the two control paths
    stop being comparable."""
    for walk, gesture in (("w", "i"), ("s", "k"),
                          ("a", "j"), ("d", "l"),
                          ("z", "u"), ("c", "o")):
        w_axis, w_value, _ = MOVEMENT_KEYS[walk]
        g_axis, g_value, _ = MOVEMENT_KEYS[gesture]
        assert (w_axis, w_value) == (g_axis, g_value), (
            f"{gesture!r} gives {g_axis}={g_value} but its walking twin "
            f"{walk!r} gives {w_axis}={w_value}")


# -- discrete keys --------------------------------------------------------

def test_discrete_keys_map_to_pad_buttons():
    handler = KeyboardHandler(verbose=False)
    for key, button in (("t", "cross"), ("b", "circle"), ("q", "options")):
        handler._discrete(key)
        assert button in BUTTONS, f"{button!r} is not a real pad button"
        assert handler.was_pressed(button), f"{key!r} did not raise {button}"
        assert not handler.was_pressed(button), "edge was not consumed"


def test_space_releases_immediately():
    """The panic stop must not wait out the expiry timer."""
    handler = held("w")
    handler._discrete(" ")
    assert handler._held is None
    assert handler.axis("left_y") == 0.0


# -- hold and release -----------------------------------------------------

def test_a_key_expires_once_the_repeats_stop():
    """Holding a key is a stream of characters and releasing it is silence,
    so "released" can only mean "nothing arrived for a while"."""
    handler = KeyboardHandler(verbose=False, tap_grace=0.05)
    handler._held = "w"
    handler._last_char_t = time.monotonic() - 1.0
    assert handler.axis("left_y") == 0.0, "key never expired"


def test_a_fresh_press_does_not_inherit_the_repeat_timeout():
    """Switching direction restarts the grace period. Without this, rolling
    from w to a would hand the new key the OLD key's short timeout and make
    it stutter before auto-repeat had got going."""
    handler = KeyboardHandler(verbose=False)
    handler._held, handler._repeating = "w", True
    handler._last_char_t = time.monotonic() - 10.0    # long past any repeat
    handler._note_key("a", time.monotonic())
    assert handler._repeating is False
    assert handler._held == "a"


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    passed = 0
    for test in tests:
        try:
            test()
        except AssertionError as exc:
            print(f"  FAIL  {test.__name__}\n        {exc}")
        except Exception as exc:  # noqa: BLE001 - report, don't hide
            print(f"  ERROR {test.__name__}\n        {type(exc).__name__}: {exc}")
        else:
            print(f"  PASS  {test.__name__}")
            passed += 1
    print(f"\n{passed}/{len(tests)} passed.")
    return 0 if passed == len(tests) else 1


if __name__ == "__main__":
    sys.exit(main())
