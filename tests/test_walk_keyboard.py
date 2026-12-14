"""KeyboardHandler: the key -> stick mapping and the hold/expire logic.

The handler must look exactly like the pad RobotController reads, so the
mapping is pinned against the controller's own PAD_AXES / PAD_BUTTONS. The
parts that need a real tty (cbreak, select on stdin) are not exercised.
"""

import time

from qbi.demos.walk_keyboard import KeyboardHandler, MOVEMENT_KEYS
from qbi.behavior.controller import PAD_AXES, PAD_BUTTONS


def held(key):
    """A handler with `key` already down and no stdin attached.

    _fd stays None so _pump() does no reading; the expiry clock is pushed
    forward so the key is not immediately treated as released.
    """
    handler = KeyboardHandler(verbose=False)
    handler._held = key
    handler._last_char_t = time.monotonic() + 3600.0
    return handler


# -- the mapping matches the pad --------------------------------------

def test_every_key_drives_an_axis_the_controller_reads():
    """A typo like "left-y" would silently do nothing: axis() returns 0.0
    for names it does not know."""
    for key, (axis, _value, _pose) in MOVEMENT_KEYS.items():
        assert axis in PAD_AXES, f"key {key!r} maps to unknown axis {axis!r}"


def test_walk_keys_mirror_the_left_and_right_sticks():
    """WASD is translation (the left stick), z/c rotation (right stick X)."""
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
    for axis in PAD_AXES:
        assert handler.axis(axis) == 0.0
    assert handler.button("l2") is False


# -- the gesture keys carry their own l2 ----------------------------------

def test_gesture_keys_imply_the_pose_modifier():
    """A terminal cannot report a held modifier, so the gesture keys carry
    it. Without this the keyboard would WALK when asked to tilt."""
    for key in ("i", "k", "j", "l", "u", "o"):
        assert held(key).button("l2") is True, f"{key!r} did not imply L2"


def test_walk_keys_do_not_imply_the_pose_modifier():
    for key in ("w", "s", "a", "d", "z", "c"):
        assert held(key).button("l2") is False, f"{key!r} wrongly implied L2"


def test_gesture_keys_use_the_same_axes_as_the_walk_keys():
    """A gesture is l2 plus the SAME stick, so each gesture key gives its
    walking twin's axis value; the l2 flag is the only difference."""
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
        assert button in PAD_BUTTONS, f"{button!r} is not a pad button"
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
    """Switching key restarts the grace period instead of inheriting the old
    key's short repeat timeout (which would stutter)."""
    handler = KeyboardHandler(verbose=False)
    handler._held, handler._repeating = "w", True
    handler._last_char_t = time.monotonic() - 10.0    # long past any repeat
    handler._note_key("a", time.monotonic())
    assert handler._repeating is False
    assert handler._held == "a"


# -- gait tuning options ---------------------------------------------------------

def _tuning(*argv):
    from qbi.demos.walk_keyboard import build_parser
    return build_parser().parse_args(list(argv))


def test_tuning_options_reach_the_gait():
    from qbi.behavior.gait_options import tune_gait
    from qbi.hardware.gait import GaitEngine
    gait = GaitEngine(gait="trot")
    tune_gait(gait, _tuning("--stride-mm", "40", "--step-height-mm", "12",
                            "--freq", "1.2", "--duty", "0.55"), check=False)
    assert (gait.max_stride_mm, gait.max_step_height_mm) == (40, 12)
    assert (gait.frequency, gait.duty) == (1.2, 0.55)


def test_defaults_leave_the_gait_as_params_say():
    from qbi.behavior.gait_options import tune_gait
    from qbi.hardware.gait import GaitEngine
    gait = GaitEngine(gait="trot")
    before = (gait.max_stride_mm, gait.max_step_height_mm, gait.frequency, gait.duty)
    tune_gait(gait, _tuning(), check=False)
    assert (gait.max_stride_mm, gait.max_step_height_mm, gait.frequency, gait.duty) == before


def test_a_duty_that_lifts_too_many_feet_is_refused():
    import pytest
    from qbi.behavior.gait_options import tune_gait
    from qbi.hardware.gait import GaitEngine
    with pytest.raises(ValueError):
        tune_gait(GaitEngine(gait="trot"), _tuning("--duty", "0.3"), check=False)


def test_reach_check_flags_a_stride_past_the_joint_limits():
    from qbi.behavior.gait_options import reach_margin
    assert reach_margin(_tuning(), ticks=150)[0] > 0
    margin, where = reach_margin(_tuning("--stride-mm", "120"), ticks=150)
    assert margin < 0 and "hip_fe" in where
