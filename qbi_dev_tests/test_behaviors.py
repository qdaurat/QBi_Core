#!/usr/bin/env python3
"""Behavior control-law checks. No camera, no servos.

    python3 qbi_dev_tests/test_behaviors.py

Vision is stubbed out with synthetic bearings, so these test the decision
logic -- "which way do I turn, how fast do I walk, when do I stop" -- without
needing a person to stand in front of the robot. Detection quality is a
separate concern, checked by running qbi_vision.qbi_person_detect.
"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_behavior.qbi_controller_teleop import RobotController  # noqa: E402
from qbi_behavior.qbi_following_person import FollowingPerson  # noqa: E402
from qbi_behavior.qbi_looking_for_person import LookingForPerson  # noqa: E402
from qbi_vision.geometry import TargetBearing  # noqa: E402


class StubVision:
    """Stands in for VisionSource, returning whatever bearing we dictate."""

    def __init__(self):
        self.bearing = None
        self.age = 0.0

    def see(self, offset_frac, closeness, confidence=0.9):
        self.bearing = TargetBearing(
            bearing_rad=math.atan(offset_frac),
            bearing_deg=math.degrees(math.atan(offset_frac)),
            offset_frac=offset_frac,
            closeness=closeness,
            confidence=confidence)
        self.age = 0.0

    def see_nothing(self):
        self.bearing = None

    def go_stale(self, age=5.0):
        """Target still 'present' but the detection thread has stalled."""
        self.age = age

    def latest(self):
        return self.bearing, self.age, (1 if self.bearing else 0)

    def annotated_frame(self):
        return None


class StubVoice:
    """Counts barks, so the trigger can be asserted without a speaker."""

    def __init__(self):
        self.barks = 0

    def bark(self, force=False):
        self.barks += 1
        return True

    def say(self, name, force=False):
        return True


def follow_rig(**kwargs):
    vision = StubVision()
    controller = RobotController(verbose=False)
    controller.gait.set_stand(True)
    behavior = FollowingPerson(controller, vision, verbose=False, **kwargs)
    return vision, controller, behavior


def settle(behavior, ticks=60):
    for _ in range(ticks):
        behavior.step()


# -- following ------------------------------------------------------------

def test_far_and_centred_walks_straight():
    vision, controller, behavior = follow_rig()
    vision.see(offset_frac=0.0, closeness=0.10)
    settle(behavior)
    assert controller.manual_stride > 0.5, controller.manual_stride
    assert abs(controller.manual_turn) < 1e-9
    assert behavior.state == "approaching"


def test_target_right_turns_right():
    vision, controller, behavior = follow_rig()
    vision.see(offset_frac=0.8, closeness=0.10)
    settle(behavior)
    assert controller.manual_turn > 0.5, "should turn right toward the target"


def test_target_left_turns_left():
    vision, controller, behavior = follow_rig()
    vision.see(offset_frac=-0.8, closeness=0.10)
    settle(behavior)
    assert controller.manual_turn < -0.5, "should turn left toward the target"


def test_steering_is_mirror_symmetric():
    _, right_ctrl, right = follow_rig()
    right.vision.see(offset_frac=0.6, closeness=0.2)
    settle(right)

    _, left_ctrl, left = follow_rig()
    left.vision.see(offset_frac=-0.6, closeness=0.2)
    settle(left)

    assert abs(right_ctrl.manual_turn + left_ctrl.manual_turn) < 1e-9
    assert abs(right_ctrl.manual_stride - left_ctrl.manual_stride) < 1e-9


def test_pivots_before_charging():
    """A target far off-axis should slow the approach, so the robot turns to
    face them rather than driving a wide arc past them."""
    _, centred_ctrl, centred = follow_rig()
    centred.vision.see(offset_frac=0.0, closeness=0.10)
    settle(centred)

    _, offset_ctrl, offset = follow_rig()
    offset.vision.see(offset_frac=0.9, closeness=0.10)
    settle(offset)

    assert offset_ctrl.manual_stride < centred_ctrl.manual_stride * 0.5, (
        f"off-axis stride {offset_ctrl.manual_stride:.3f} should be well under "
        f"centred stride {centred_ctrl.manual_stride:.3f}")


def test_stops_at_the_setpoint():
    vision, controller, behavior = follow_rig(target_closeness=0.55)
    vision.see(offset_frac=0.0, closeness=0.55)
    settle(behavior)
    assert abs(controller.manual_stride) < 1e-9
    assert behavior.state == "arrived"


def test_backs_off_when_too_close():
    vision, controller, behavior = follow_rig(target_closeness=0.55)
    vision.see(offset_frac=0.0, closeness=0.95)
    settle(behavior)
    assert controller.manual_stride < 0, "should reverse when crowded"
    assert behavior.state == "backing off"


def test_deadband_prevents_hunting():
    """Just inside tolerance counts as arrived, so the robot doesn't creep
    back and forth chasing an exact distance."""
    vision, controller, behavior = follow_rig(target_closeness=0.55)
    vision.see(offset_frac=0.0, closeness=0.55 + behavior.closeness_tolerance * 0.9)
    settle(behavior)
    assert behavior.state == "arrived"
    assert abs(controller.manual_stride) < 1e-9


def test_stride_never_exceeds_cap():
    vision, controller, behavior = follow_rig(max_stride=0.4)
    vision.see(offset_frac=0.0, closeness=0.01)
    settle(behavior)
    assert controller.manual_stride <= 0.4 + 1e-9, controller.manual_stride


def test_losing_target_halts():
    vision, controller, behavior = follow_rig()
    vision.see(offset_frac=0.5, closeness=0.2)
    settle(behavior)
    vision.see_nothing()
    settle(behavior, ticks=10)
    assert abs(controller.manual_stride) < 1e-9
    assert abs(controller.manual_turn) < 1e-9


def test_stale_vision_is_treated_as_lost():
    """A target that hasn't been refreshed is a stalled detector, not a
    person standing still -- the robot must not keep driving on it."""
    vision, controller, behavior = follow_rig()
    vision.see(offset_frac=0.0, closeness=0.1)
    settle(behavior)
    assert controller.manual_stride > 0

    vision.go_stale(age=5.0)
    settle(behavior, ticks=10)
    assert abs(controller.manual_stride) < 1e-9, "stale bearing kept driving"


def test_low_confidence_still_steers_but_tracker_gates_it():
    """FollowingPerson trusts whatever VisionSource hands it; confidence
    filtering is the tracker's job. This pins that division of labour."""
    vision, controller, behavior = follow_rig()
    vision.see(offset_frac=0.5, closeness=0.2, confidence=0.05)
    settle(behavior)
    assert controller.manual_turn > 0


# -- searching ------------------------------------------------------------

def search_rig(**kwargs):
    vision = StubVision()
    controller = RobotController(verbose=False)
    behavior = LookingForPerson(controller, vision, verbose=False, **kwargs)
    return vision, controller, behavior


def test_search_turns_when_nothing_is_seen():
    vision, controller, behavior = search_rig(turn_rate=0.4)
    behavior.controller.gait.set_stand(True)
    vision.see_nothing()
    for _ in range(20):
        behavior._scan_step(0.0)
    assert abs(controller.manual_turn) > 0.3, "should be sweeping"
    assert abs(controller.manual_stride) < 1e-9, "should turn in place"


def test_search_reverses_direction_after_the_sweep_window():
    vision, controller, behavior = search_rig(sweep_seconds=2.0)
    vision.see_nothing()
    behavior._last_sweep_flip = 0.0
    first = behavior.direction
    behavior._scan_step(0.5)
    assert behavior.direction == first, "flipped too early"
    behavior._scan_step(2.5)
    assert behavior.direction == -first, "should have reversed the sweep"


def test_search_needs_repeat_sightings_before_declaring_success():
    """One frame of a false positive must not end the search."""
    vision, controller, behavior = search_rig(settle_frames=3)
    vision.see(offset_frac=0.0, closeness=0.2)
    assert behavior._scan_step(0.0) is False, "ended on the first sighting"
    assert behavior._scan_step(0.0) is False, "ended on the second sighting"
    assert behavior._scan_step(0.0) is True, "should end on the third"


def test_search_resets_on_a_flickering_detection():
    vision, controller, behavior = search_rig(settle_frames=3)
    vision.see(offset_frac=0.0, closeness=0.2)
    behavior._scan_step(0.0)
    behavior._scan_step(0.0)
    vision.see_nothing()
    behavior._scan_step(0.0)
    assert behavior._consecutive_sightings == 0, "streak should have reset"
    vision.see(offset_frac=0.0, closeness=0.2)
    assert behavior._scan_step(0.0) is False, "streak must restart from zero"


# -- barking --------------------------------------------------------------

def test_barks_on_finding_a_person():
    """The mission is detect -> follow -> bark. Acquiring the target is the
    trigger; waiting for arrival means a person standing slightly too close
    or too far is never barked at."""
    voice = StubVoice()
    vision, controller, behavior = follow_rig(bark=True, voice=voice)

    vision.see(offset_frac=0.0, closeness=0.20)   # spotted, but far away
    behavior.step()
    assert voice.barks == 1, "no bark on acquiring a target"


def test_does_not_bark_every_tick():
    voice = StubVoice()
    vision, controller, behavior = follow_rig(bark=True, voice=voice)
    vision.see(offset_frac=0.0, closeness=0.20)
    settle(behavior, ticks=50)
    assert voice.barks == 1, f"barked {voice.barks} times -- cooldown broken"


def test_barks_again_after_losing_and_refinding():
    voice = StubVoice()
    vision, controller, behavior = follow_rig(bark=True, voice=voice)
    behavior.bark_cooldown_s = 0.0        # isolate the edge from the timer

    vision.see(offset_frac=0.0, closeness=0.20)
    behavior.step()
    vision.see_nothing()
    settle(behavior, ticks=5)
    vision.see(offset_frac=0.0, closeness=0.20)
    behavior.step()
    assert voice.barks == 2, "a re-acquired target should get its own bark"


def test_silent_without_the_bark_flag():
    voice = StubVoice()
    vision, controller, behavior = follow_rig(bark=False, voice=voice)
    vision.see(offset_frac=0.0, closeness=0.20)
    settle(behavior, ticks=20)
    assert voice.barks == 0


def test_bark_survives_a_missing_voice():
    """--bark with no speaker must not crash the follow behaviour."""
    vision, controller, behavior = follow_rig(bark=True, voice=None)
    vision.see(offset_frac=0.0, closeness=0.20)
    settle(behavior, ticks=10)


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
