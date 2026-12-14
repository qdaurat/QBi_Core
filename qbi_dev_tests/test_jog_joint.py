#!/usr/bin/env python3
"""qbi_jog_joint's session logic against a fake driver. No bus, no servo.

    python3 qbi_dev_tests/test_jog_joint.py

What is pinned: only joints that answered AND are in --legs are ever
written (a position write turns torque on); a typed angle outside the range
is refused with nothing written; an arrow stops AT the limit and a further
press does not move; limits sit --margin inside the measured stops and never
cross the servo's 0/4095 seam; a stale record falls back to the safe range;
nothing moves while the runstop is on, and resume re-energises where the
joints lie; a reading past the servo rollover is shown on the measured side
(-180, not +180) and that joint cannot be moved except by hand; a joint
resting on its stop moves only toward the middle.
"""

import json
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import qbi_hq.qbi_jog_joint as jog  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

FL_HIP_FE, FL_KNEE = 1, 2


class FakeBus:
    def __init__(self, positions, silent=()):
        self.pos = dict(zip(params.SERVO_IDS, positions))
        self.silent = set(silent)
        self.written = set()
        self.writes = 0

    def read_states(self, ids):
        return [None if sid in self.silent else SimpleNamespace(position=self.pos[sid])
                for sid in ids]

    def sync_write_positions(self, ids, steps, speed=0):
        self.writes += 1
        for sid, s in zip(ids, steps):
            self.written.add(sid)
            self.pos[sid] = s


class FakeDriver:
    def __init__(self, bus):
        self.bus = bus
        self.runstopped = False
        self.runstop_clear = True

    def resume_after_runstop(self, measured_first=True):
        self.runstopped = False
        return True

    def latch_runstop(self, why):
        self.runstopped = True


def record(tmp, leg, joints):
    """joints: {name: (end_1, end_2)} at the CURRENT params calibration."""
    out = {}
    for name, (e1, e2) in joints.items():
        i = params.JOINT_NAMES.index(name)
        out[name] = {"offset": params.CALIB_OFFSETS[i], "dir": params.MOTOR_DIRS[i],
                     "end_1_deg": e1, "end_2_deg": e2, "errors": [], "warnings": []}
    (Path(tmp) / f"{leg}.json").write_text(json.dumps({"leg": leg, "joints": out}))


def session(legs=("FL",), silent=(), at=0.0, margin=5.0, joints=None):
    tmp = tempfile.mkdtemp()
    record(tmp, "FL", joints or {"fl_hip_fe": (-40.0, 50.0), "fl_knee": (-90.0, 80.0)})
    limits = jog.load_limits(margin, records_dir=tmp)
    bus = FakeBus([jog.to_steps(i, at) for i in range(12)], silent=silent)
    s = jog.JogSession(FakeDriver(bus), limits, list(legs), sleep=lambda t: None)
    return s, bus


def test_only_answering_joints_in_legs_are_written():
    s, bus = session(legs=("FL", "RR"), silent=(41, 42, 43))
    s.write()
    assert s.active == [0, 1, 2], s.active
    assert bus.written == {11, 12, 13}, bus.written
    assert s.status(9) == "no reply" and s.status(3) == "not in --legs"


def test_typed_angle_outside_range_is_refused_and_nothing_written():
    s, bus = session()
    s.selected = FL_HIP_FE
    assert not s.go_to(60.0)
    assert "REFUSED" in s.message and bus.writes == 0


def test_typed_angle_inside_range_arrives():
    s, bus = session()
    s.selected = FL_HIP_FE
    assert s.go_to(30.0)
    assert abs(jog.to_logical(FL_HIP_FE, bus.pos[12]) - 30.0) < 0.1


def test_arrow_stops_at_the_limit_then_refuses():
    s, bus = session()
    s.selected = FL_HIP_FE
    s.set_step(10.0)
    for _ in range(10):
        s.nudge(+1)
    assert abs(s.target(FL_HIP_FE) - 45.0) < 0.1, s.target(FL_HIP_FE)  # 50 - margin
    writes = bus.writes
    assert not s.nudge(+1) and bus.writes == writes, s.message


def test_limits_are_margin_inside_the_stops():
    s, _ = session(margin=5.0)
    lim = s.limits[FL_HIP_FE]
    assert (lim["lo"], lim["hi"]) == (-35.0, 45.0), lim
    assert lim["stops"] == (-40.0, 50.0)


def test_limits_never_cross_the_seam():
    for i in range(12):
        lim = jog.load_limits(0.0, records_dir=tempfile.mkdtemp())[i]
        for a in (lim["lo"], lim["hi"]):
            raw = a * params.MOTOR_DIRS[i] + params.CALIB_OFFSETS[i]
            assert -180.0 < raw < 180.0, (params.JOINT_NAMES[i], a, raw)


def test_stale_record_falls_back_to_safe_range():
    tmp = tempfile.mkdtemp()
    record(tmp, "FL", {"fl_knee": (-90.0, 80.0)})
    data = json.loads((Path(tmp) / "FL.json").read_text())
    data["joints"]["fl_knee"]["offset"] += 10.0
    (Path(tmp) / "FL.json").write_text(json.dumps(data))
    lim = jog.load_limits(5.0, records_dir=tmp)[FL_KNEE]
    assert lim["stops"] is None and "stale" in lim["source"], lim


def test_nothing_moves_during_runstop_and_resume_holds_in_place():
    s, bus = session()
    s.selected = FL_HIP_FE
    s.driver.runstopped = True
    assert not s.go_to(10.0) and bus.writes == 0
    bus.pos[12] = jog.to_steps(FL_HIP_FE, 12.0)    # someone moved it while limp
    assert s.resume(), s.message
    assert abs(s.target(FL_HIP_FE) - 12.0) < 0.1
    assert s.go_to(20.0)


def test_select_cycles_only_active_joints():
    s, _ = session(legs=("FL",))
    seen = set()
    for _ in range(6):
        seen.add(s.selected)
        s.select(+1)
    assert seen == {0, 1, 2}, seen


class _FLKneeAsOnTheRobot:
    """FL knee as calibrated on 2026-12-11: offset 6.33, dir -1, stops
    -180.2 / 0.7 -- its full fold sits past the servo's rollover."""

    def __enter__(self):
        self.saved = (list(params.CALIB_OFFSETS), list(params.MOTOR_DIRS))
        self.knee_straight = params.KNEE_STRAIGHT_DEG
        params.KNEE_STRAIGHT_DEG = 0.0     # that day's numbers had no knee correction
        params.CALIB_OFFSETS[FL_KNEE], params.MOTOR_DIRS[FL_KNEE] = 6.33, -1
        params.CALIB_OFFSETS[FL_HIP_FE], params.MOTOR_DIRS[FL_HIP_FE] = 100.37, -1
        return self

    def __exit__(self, *exc):
        params.CALIB_OFFSETS[:], params.MOTOR_DIRS[:] = self.saved
        params.KNEE_STRAIGHT_DEG = self.knee_straight


def crouched_session():
    """FL in the full crouch: hip_fe on its back stop (90), knee folded (72 steps)."""
    s, bus = session(joints={"fl_hip_fe": (90.4, -2.1), "fl_knee": (-180.2, 0.7)})
    bus.pos[12] = jog.to_steps(FL_HIP_FE, 90.0)
    bus.pos[13] = 72
    s.steps[FL_HIP_FE], s.steps[FL_KNEE] = bus.pos[12], 72
    return s, bus


def test_folded_knee_past_the_rollover_reads_minus_180_and_cannot_move():
    with _FLKneeAsOnTheRobot():
        s, bus = crouched_session()
        assert abs(s.target(FL_KNEE) + 180.0) < 0.5, s.target(FL_KNEE)   # not +180
        movable, note = s.joint_state(FL_KNEE)
        assert not movable and "rollover" in note and "by hand" in note and "RELAX" in note, note
        s.selected = FL_KNEE
        assert not s.go_to(-80.0) and bus.writes == 0, s.message
        bus.pos[13] = jog.to_steps(FL_KNEE, -165.0)          # unfolded by hand
        s.steps[FL_KNEE] = bus.pos[13]
        assert s.joint_state(FL_KNEE)[0] and s.go_to(-80.0), s.message


def test_joint_resting_on_its_stop_moves_only_toward_the_middle():
    with _FLKneeAsOnTheRobot():
        s, bus = crouched_session()
        movable, note = s.joint_state(FL_HIP_FE)
        assert movable and "upper stop" in note, note
        s.selected = FL_HIP_FE
        assert not s.nudge(+1)                               # further into the stop
        assert s.go_to(20.0), s.message                      # out toward the middle
        assert abs(s.target(FL_HIP_FE) - 20.0) < 0.2


def test_small_nudge_off_the_stop_is_allowed():
    with _FLKneeAsOnTheRobot():
        s, bus = crouched_session()
        s.selected = FL_HIP_FE
        s.set_step(1.0)
        assert s.nudge(-1), s.message                        # 90 -> 89, still in the pad
        assert abs(s.target(FL_HIP_FE) - 89.0) < 0.2


def test_knee_straight_deg_moves_every_knee_reading_and_command():
    """KNEE_STRAIGHT_DEG is live: changing it shifts what a knee reads and
    where a commanded angle lands, by the same amount, in the jog/poser
    conversion and in ServoDriver alike. Other joints do not move."""
    from qbi_hardware.servo_driver import ServoDriver
    drv = ServoDriver.__new__(ServoDriver)
    drv.calib_offsets, drv.motor_dirs = params.CALIB_OFFSETS, params.MOTOR_DIRS
    saved = params.KNEE_STRAIGHT_DEG
    try:
        for ks in (0.0, 33.0, 20.0):
            params.KNEE_STRAIGHT_DEG = ks
            for i in range(12):
                for steps in (1500, 2048, 2600):
                    a = jog.to_logical(i, steps)
                    assert abs(drv.steps_to_degrees(i, steps) - a) < 1e-9
                    assert abs(jog.to_steps(i, a) - steps) <= 1
            params.KNEE_STRAIGHT_DEG = 0.0
            base = [jog.to_logical(i, 2300) for i in range(12)]
            params.KNEE_STRAIGHT_DEG = ks
            for i in range(12):
                want = ks if params.JOINT_TYPES[i % 3] == "knee" else 0.0
                assert abs(jog.to_logical(i, 2300) - base[i] - want) < 1e-9
    finally:
        params.KNEE_STRAIGHT_DEG = saved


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
