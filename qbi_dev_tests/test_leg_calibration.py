#!/usr/bin/env python3
"""qbi_leg_calibration's math, against simulated joints. No bus, no servo.

    python3 qbi_dev_tests/test_leg_calibration.py

What is pinned: motion is tracked across the servo's 0/4095 seam and past
180 deg (the knee fold the two-pose homing cannot tell from its mirror);
a flipped servo comes out with the opposite MOTOR_DIR; hip_aa's ends flip
sign on the right legs; the offset/dir it solves put ServoDriver's own
steps_to_degrees at 0 in the middle and at the true angle at each end;
both ends on one side of the middle is refused; writing legs one after
another keeps the earlier ones; and a safe range wider
than the measured stops, or a range across the seam, is flagged.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import qbi_hq.qbi_leg_calibration as cal  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

STEPS_PER_DEG = 4096.0 / 360.0
FL, FR = 0, 1


def steps_of(raw):
    """Raw degrees (any value) -> the 0..4095 the servo would report."""
    return int(round(2048 + raw * STEPS_PER_DEG)) % 4096


def track(path_raw_deg, step=3.0):
    """Simulate moving a joint through raw angles, reading every `step` deg.
    Returns the Unwrapper total at each waypoint (relative to the first)."""
    tracker = cal.Unwrapper(steps_of(path_raw_deg[0]))
    totals = [0.0]
    for a, b in zip(path_raw_deg, path_raw_deg[1:]):
        n = max(1, int(abs(b - a) / step))
        for k in range(1, n + 1):
            tracker.update(steps_of(a + (b - a) * k / n))
        totals.append(tracker.total)
    return totals


def simulate(joint_type, leg, zero_raw, motor_dir, end_1, end_2):
    """A joint whose logical angle L sits at raw = zero_raw + L*motor_dir.
    Moves first end -> middle -> second end; returns solve_joint's result."""
    raws = [zero_raw + end_1 * motor_dir, zero_raw, zero_raw + end_2 * motor_dir]
    at_1, at_zero, at_2 = track(raws)
    return cal.solve_joint(joint_type, leg, steps_of(zero_raw),
                           at_1 - at_zero, at_2 - at_zero)


def steps_to_degrees(raw_steps, offset, motor_dir):
    """ServoDriver.steps_to_degrees, inlined (no bus needed)."""
    return ((raw_steps - 2048) / STEPS_PER_DEG - offset) * motor_dir


def test_unwrapper_follows_across_the_seam():
    totals = track([170.0, 200.0, 150.0])     # raw 200 reads as -160
    assert abs(totals[1] - 30.0) < 0.2, totals
    assert abs(totals[2] + 20.0) < 0.2, totals


def test_knee_fold_past_180_keeps_its_direction():
    for motor_dir in (+1, -1):
        r = simulate("knee", FL, zero_raw=10.0, motor_dir=motor_dir,
                     end_1=-185.0, end_2=+3.0)
        assert not r["errors"], r
        assert r["dir"] == motor_dir, r
        assert abs(r["end_1_deg"] + 185.0) < 0.3, r


def test_flipped_servo_gives_opposite_dir():
    a = simulate("hip_fe", FL, 20.0, +1, end_1=95.0, end_2=-40.0)
    b = simulate("hip_fe", FL, 20.0, -1, end_1=95.0, end_2=-40.0)
    assert a["dir"] == +1 and b["dir"] == -1, (a, b)
    assert abs(a["end_1_deg"] - 95.0) < 0.3 and abs(b["end_1_deg"] - 95.0) < 0.3


def test_hip_aa_outward_end_is_negative_on_right_legs():
    # Right leg: outward (asked first) is logical NEGATIVE.
    r = simulate("hip_aa", FR, -5.0, +1, end_1=-30.0, end_2=+60.0)
    assert not r["errors"] and r["dir"] == +1, r
    # Same raw motion read as a LEFT leg would need the other dir.
    left = cal.solve_joint("hip_aa", FL, steps_of(-5.0),
                           r["raw_travel_1"], r["raw_travel_2"])
    assert left["dir"] == -1, left


def test_solution_matches_servo_driver_conversion():
    zero_raw, motor_dir = -60.0, -1
    r = simulate("hip_fe", FL, zero_raw, motor_dir, end_1=95.0, end_2=-35.0)
    assert not r["warnings"], r
    for logical in (0.0, 95.0, -35.0):
        raw = steps_of(zero_raw + logical * motor_dir)
        got = steps_to_degrees(raw, r["offset"], r["dir"])
        assert abs(got - logical) < 0.3, (logical, got)


def test_both_ends_on_one_side_is_refused():
    r = cal.solve_joint("hip_fe", FL, steps_of(0.0), 80.0, 30.0)
    assert r["dir"] is None and r["errors"], r


def test_no_motion_is_refused():
    r = cal.solve_joint("hip_fe", FL, steps_of(0.0), 2.0, -3.0)
    assert r["dir"] is None and r["errors"], r


def test_knee_open_end_may_sit_at_zero():
    r = simulate("knee", FL, 0.0, +1, end_1=-170.0, end_2=0.5)
    assert not r["errors"] and r["dir"] == +1, r


def test_safe_range_past_the_stop_is_flagged():
    lo, hi = params.SAFE_RANGE_DEG_BY_JOINT_TYPE["hip_fe"]
    r = simulate("hip_fe", FL, 0.0, +1, end_1=hi - 20.0, end_2=-30.0)
    assert any("reaches past" in w for w in r["warnings"]), r
    ok = simulate("hip_fe", FL, 0.0, +1, end_1=hi + 5.0, end_2=lo - 5.0)
    assert not any("reaches past" in w for w in ok["warnings"]), ok


def test_range_across_the_seam_is_flagged():
    r = simulate("hip_fe", FL, 150.0, +1, end_1=90.0, end_2=-20.0)
    assert any("seam" in w for w in r["warnings"]), r


def test_writing_legs_in_turn_keeps_the_earlier_ones():
    import shutil
    import tempfile
    real_root = cal.REPO_ROOT
    saved = (list(params.CALIB_OFFSETS), list(params.MOTOR_DIRS))
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copy(real_root / "qbi_robot_parameters.py", tmp)
        cal.REPO_ROOT = Path(tmp)
        try:
            cal.write_params(0, [{"offset": 1.0, "dir": 1}] * 3)
            cal.write_params(3, [{"offset": 4.0, "dir": -1}] * 3)
            text = (Path(tmp) / "qbi_robot_parameters.py").read_text()
        finally:
            cal.REPO_ROOT = real_root
            params.CALIB_OFFSETS[:], params.MOTOR_DIRS[:] = saved
    offsets = eval(text.split("CALIB_OFFSETS = ", 1)[1].split("\n", 1)[0])
    dirs = eval(text.split("MOTOR_DIRS = ", 1)[1].split("\n", 1)[0])
    assert offsets[0:3] == [1.0] * 3 and offsets[9:12] == [4.0] * 3, offsets
    assert offsets[3:9] == saved[0][3:9], offsets
    assert dirs[0:3] == [1] * 3 and dirs[9:12] == [-1] * 3, dirs
    assert dirs[3:9] == saved[1][3:9], dirs


def test_straight_leg_middle_reads_knee_straight_deg():
    """The MIDDLE is the straight leg: hip_aa and hip_fe 0, the knee
    params.KNEE_STRAIGHT_DEG -- what the IK calls straight is that far
    from the shin looking straight."""
    assert cal.middle_angles(0) == [0.0, 0.0, float(params.KNEE_STRAIGHT_DEG)]


def test_a_middle_away_from_zero_reads_its_own_angle():
    """Knee held at the stand pose (-55), folded end 125 further, open end
    55 the other way: the middle reads -55, the ends -180 and 0, and the
    straight leg's stop now counts toward direction (it is 55 away)."""
    from qbi_hq.qbi_jog_joint import to_logical
    i = 2                                         # fl_knee
    zero_steps = 2048 + 300                       # raw +26.4 deg
    for d in (+1, -1):                            # either servo polarity
        r = cal.solve_joint("knee", 0, zero_steps, -125.0 * d, 55.0 * d, middle_deg=-55.0,
                            zero_shift=params.KNEE_STRAIGHT_DEG)
        assert r["dir"] == d and not r["errors"], r
        assert abs(r["end_1_deg"] + 180.0) < 1e-6 and abs(r["end_2_deg"]) < 1e-6, r
        saved = (params.CALIB_OFFSETS[i], params.MOTOR_DIRS[i])
        params.CALIB_OFFSETS[i], params.MOTOR_DIRS[i] = r["offset"], r["dir"]
        try:
            assert abs(to_logical(i, zero_steps) + 55.0) < 0.01
        finally:
            params.CALIB_OFFSETS[i], params.MOTOR_DIRS[i] = saved


def test_drawings_exist_for_every_stage_and_mirror_on_the_right():
    for jt in params.JOINT_TYPES:
        for stage in (0, "mid", 1):
            for leg in range(4):
                lines = cal.drawing(jt, stage, leg)
                assert len(lines) >= 3 and any("o" in ln for ln in lines), (jt, stage, leg)
    left, right = cal.drawing("hip_aa", 0, 0), cal.drawing("hip_aa", 0, 1)
    assert left[1].index("body") > left[1].index("A")       # body to the leg's right
    assert right[1].index("body") < right[1].index("A")     # mirrored on a right leg
    assert "STRAIGHT" in "\n".join(cal.drawing("knee", "mid", 0))


def main():
    tests = [v for k, v in sorted(globals().items())
             if k.startswith("test_") and callable(v)]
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
