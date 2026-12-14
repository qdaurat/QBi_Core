#!/usr/bin/env python3
"""qbi_zero_from_pose's math. No bus, no servo.

    python3 qbi_dev_tests/test_zero_from_pose.py

What is pinned: after the new offset, the reference pose reads exactly the
reference angle (through the same conversion the drivers use), for both
motor directions and across the servo's 0/4095 seam; a reading 360 off
(seen across the seam) is unwrapped against the recorded stops; the stops
move by the same shift, so the range and direction are kept; a pose far from
the expected stop, or another stop nowhere near 0, is warned about; and the
2026-12-11 crouch readings put every knee's other stop within 2 deg of 0.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import qbi_robot_parameters as params  # noqa: E402
from qbi_hq import qbi_zero_from_pose as z  # noqa: E402

STEPS_PER_DEG = 4096.0 / 360.0


def steps_for(raw):
    return int(round(2048 + z.wrap180(raw) * STEPS_PER_DEG)) % 4096


def reads(index, steps, offset):
    """Logical angle of `steps` with `offset` (ServoDriver.steps_to_degrees)."""
    return ((steps - 2048) / STEPS_PER_DEG - offset) * params.MOTOR_DIRS[index]


def record_for(index, end_1, end_2):
    return {"offset": params.CALIB_OFFSETS[index], "dir": params.MOTOR_DIRS[index],
            "end_1_deg": end_1, "end_2_deg": end_2}


def joint(name):
    return params.JOINT_NAMES.index(name)


def test_reference_pose_reads_the_reference_after_the_new_offset():
    for name, ref in (("fl_hip_fe", 90.0), ("fr_hip_fe", 90.0), ("fl_knee", -180.0), ("fr_knee", -180.0)):
        i = joint(name)
        for raw in (-170.0, -20.0, 0.0, 95.0, 175.0):
            steps = steps_for(raw)
            r = z.solve(i, steps, None, ref)
            got = z.wrap180(reads(i, steps, r["new_offset"]) - ref)
            assert abs(got) < 0.1, (name, raw, got)


def test_seam_reading_is_unwrapped_against_the_record():
    i = joint("fl_knee")
    off, d = params.CALIB_OFFSETS[i], params.MOTOR_DIRS[i]
    true_now = -98.0                          # on the folded stop
    steps = steps_for(off + true_now * d)
    rec = record_for(i, -98.0, 82.0)
    r = z.solve(i, steps, rec, -180.0)
    assert abs(r["now"] - true_now) < 0.2, r
    assert abs(r["shift"] - (-82.0)) < 0.2, r


def test_stops_move_by_the_shift_keeping_the_range():
    i = joint("fl_hip_fe")
    off, d = params.CALIB_OFFSETS[i], params.MOTOR_DIRS[i]
    steps = steps_for(off + 43.0 * d)
    r = z.solve(i, steps, record_for(i, 48.0, -44.0), 90.0)
    assert abs((r["end_1_deg"] - r["end_2_deg"]) - 92.0) < 0.01, r
    assert abs(r["end_1_deg"] - 95.0) < 0.2 and abs(r["end_2_deg"] - 3.0) < 0.2, r
    assert not r["warnings"], r


def test_wrong_pose_is_warned():
    i = joint("fl_knee")
    off, d = params.CALIB_OFFSETS[i], params.MOTOR_DIRS[i]
    steps = steps_for(off + 0.0 * d)           # knee at mid-travel, not folded
    r = z.solve(i, steps, record_for(i, -98.0, 82.0), -180.0)
    assert r["warnings"], r


def test_the_2026_12_11_crouch_puts_every_straight_knee_at_zero():
    # Records and readings as they were on the robot (offsets/dirs then).
    robot = {  # name: (offset, dir, end_1, end_2, raw steps in the crouch)
        "fl_knee": (88.33, -1, -98.17, 82.71, 73),
        "fr_knee": (-94.04, 1, -76.99, 103.01, 103),
        "rl_knee": (140.19, -1, -52.29, 126.56, 142),
        "rr_knee": (-122.43, 1, -52.47, 127.62, 57),
    }
    saved = (list(params.CALIB_OFFSETS), list(params.MOTOR_DIRS))
    try:
        for name, (off, d, e1, e2, steps) in robot.items():
            i = joint(name)
            params.CALIB_OFFSETS[i], params.MOTOR_DIRS[i] = off, d
            r = z.solve(i, steps, {"end_1_deg": e1, "end_2_deg": e2}, -180.0)
            straight = max(r["end_1_deg"], r["end_2_deg"])
            assert abs(straight) < 2.0, (name, r)
            assert not r["warnings"], (name, r)
    finally:
        params.CALIB_OFFSETS[:], params.MOTOR_DIRS[:] = saved


def _no_knee_correction(fn):
    def run():
        saved = params.KNEE_STRAIGHT_DEG
        params.KNEE_STRAIGHT_DEG = 0.0    # these numbers predate the knee correction
        try:
            fn()
        finally:
            params.KNEE_STRAIGHT_DEG = saved
    run.__name__ = fn.__name__
    return run


for _name in [n for n in list(globals()) if n.startswith("test_")]:
    globals()[_name] = _no_knee_correction(globals()[_name])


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
