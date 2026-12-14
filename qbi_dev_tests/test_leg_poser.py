#!/usr/bin/env python3
"""The leg poser's backend (qbi_hq/pose_session.py) on a simulated bus.

    python3 qbi_dev_tests/test_leg_poser.py

What is pinned: its forward kinematics is the exact inverse of the gait's
QBiKinematics.solve_leg_ik on all four legs; foot mode is OFF for a leg
calibrated with zero halfway between the stops (the 2026-12-11 records) and
ON for one zeroed at the IK's zero; EXECUTE moves the leg's three joints
together and they all arrive; a plan with a joint out of range, a leg that
is not powered, or a runstop is refused with nothing written; after RELAX
the next move starts from where the joints lie; saved poses round-trip;
the HTTP server answers /api/state and /api/plan.
"""

import json
import math
import sys
import tempfile
import threading
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import qbi_robot_parameters as params  # noqa: E402
from qbi_hardware.ik_solver import QBiKinematics  # noqa: E402
from qbi_hq import pose_session as ps  # noqa: E402
from qbi_hq.qbi_jog_joint import load_limits  # noqa: E402

FL, FR = 0, 1


def records(tmp, stops_by_type):
    """FL/FR records at params' calibration with the given stops per type."""
    for leg in ("FL", "FR"):
        joints = {}
        for j, jt in enumerate(params.JOINT_TYPES):
            name = f"{leg.lower()}_{jt}"
            i = params.JOINT_NAMES.index(name)
            e1, e2 = stops_by_type[jt]
            joints[name] = {"offset": params.CALIB_OFFSETS[i], "dir": params.MOTOR_DIRS[i],
                            "end_1_deg": e1, "end_2_deg": e2}
        (Path(tmp) / f"{leg}.json").write_text(json.dumps({"leg": leg, "joints": joints}))


HALFWAY = {"hip_aa": (34.0, -66.0), "hip_fe": (48.0, -44.6), "knee": (-98.2, 82.7)}
IK_ZERO = {"hip_aa": (40.0, -60.0), "hip_fe": (92.0, -5.0), "knee": (-170.0, 3.0)}


def session(stops=IK_ZERO, legs=("FL", "FR"), moves=None):
    tmp = tempfile.mkdtemp()
    records(tmp, stops)
    limits = load_limits(5.0, records_dir=tmp)
    driver = ps.SimDriver(limits)
    if moves is not None:
        real = driver.bus.sync_write_positions
        def counting(ids, steps, speed=0):
            moves.append(dict(zip(ids, steps)))
            real(ids, steps, speed)
        driver.bus.sync_write_positions = counting
    s = ps.PoseSession(driver, limits, list(legs), Path(tmp) / "poses.json",
                       hardware=False, sleep=lambda t: None)
    return s


def test_fk_inverts_the_gait_ik_on_every_leg():
    ik = QBiKinematics()
    for leg in range(4):
        o = ps.outboard(leg)
        for foot in [(0, o * 42, -150), (40, o * 60, -120), (-60, o * 20, -170), (20, o * 42, -90)]:
            angles = ik.solve_leg_ik(*foot, leg)
            got = ps.leg_points(leg, angles)["foot"]
            assert math.dist(got, foot) < 0.01, (leg, foot, got)


def test_straight_zero_pose_hangs_the_foot_below_the_hip_link():
    for leg in range(4):
        f = ps.leg_points(leg, [0, 0, 0])["foot"]
        want = (params.HIP_FE_X_OFFSET_MM[leg], ps.outboard(leg) * params.HIP_LINK_MM,
                -(params.THIGH_MM + params.SHIN_MM))      # below the hip_fe pivot
        assert math.dist(f, want) < 1e-6, (leg, f)


def test_foot_mode_off_for_halfway_zero_and_says_why():
    s = session(stops=HALFWAY)
    ok, reasons = s.foot_mode(FL)
    assert not ok and any("knee" in r for r in reasons) and any("hip_fe" in r for r in reasons), reasons
    assert "error" in s.plan_from_foot(FL, (0, 42, -150))


def test_foot_mode_on_for_ik_zero():
    s = session()
    assert s.foot_mode(FL)[0]
    p = s.plan_from_foot(FL, (0, 42, -150))
    assert not p["problems"], p
    assert math.dist(p["points"]["foot"], (0, 42, -150)) < 0.1


def test_execute_moves_three_joints_together_and_arrives():
    from qbi_hq.qbi_jog_joint import to_logical
    moves = []
    s = session(moves=moves)
    start = [ps.logical_now(s, j) for j in range(3)]
    target = s.plan_from_foot(FL, (20, 42, -140))["joints"]
    moves.clear()
    r = s.execute(FL, target, 1.0)
    assert r["ok"], r
    for j in range(3):          # a joint within MOVE_EPS of its target is left alone
        assert abs(ps.logical_now(s, j) - target[j]) < ps.MOVE_EPS_DEG, (j, target)
    # every write carried all three FL joints
    assert all({12, 13} <= set(m) for m in moves), moves[:2]
    # coordinated: halfway through, every joint is the same fraction of its way
    mid = moves[len(moves) // 2]
    fracs = [(to_logical(j, mid[sid]) - start[j]) / (target[j] - start[j])
             for j, sid in enumerate((11, 12, 13)) if abs(target[j] - start[j]) > 5]
    assert len(fracs) >= 2 and max(fracs) - min(fracs) < 0.05, fracs


def test_out_of_range_plan_is_refused_and_nothing_written():
    moves = []
    s = session(moves=moves)
    hi = s.limits[2]["hi"]
    r = s.execute(FL, [0.0, 10.0, hi + 10.0], 1.0)
    assert not r["ok"] and "outside" in r["message"], r
    assert moves == []


def test_unpowered_leg_and_runstop_are_refused():
    moves = []
    s = session(legs=("FL",), moves=moves)
    assert not s.execute(FR, [0, 10, -20], 1.0)["ok"]
    s.driver.runstopped = True
    r = s.execute(FL, [0, 10, -20], 1.0)
    assert not r["ok"] and "RUNSTOP" in r["message"], r
    assert moves == []


def test_after_relax_the_move_starts_where_the_joint_lies():
    s = session()
    s.relax()
    sid = params.SERVO_IDS[1]
    from qbi_hq.qbi_jog_joint import to_steps
    s.driver.bus.pos[sid] = to_steps(1, 30.0)          # pushed by hand while limp
    r = s.execute(FL, [0.0, 30.0, -20.0], 0.5)
    assert r["ok"], r
    assert not s.relaxed


def test_saved_poses_round_trip():
    s = session()
    s.save_pose("paw up", FL, [1, 20, -40])
    assert s.poses()["paw up"] == {"leg": "FL", "joints": [1.0, 20.0, -40.0]}
    s.delete_pose("paw up")
    assert "paw up" not in s.poses()


def test_http_server_answers_state_and_plan():
    from http.server import ThreadingHTTPServer
    from qbi_hq.qbi_leg_poser import make_handler
    s = session()
    srv = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(s))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        state = json.loads(urllib.request.urlopen(base + "/api/state").read())
        assert [l["name"] for l in state["legs"]] == list(params.LEG_NAMES)
        assert state["legs"][FL]["active"] and state["legs"][FL]["foot_mode"]
        req = urllib.request.Request(base + "/api/plan", method="POST",
                                     data=json.dumps({"leg": FL, "joints": [0, 20, -40]}).encode(),
                                     headers={"Content-Type": "application/json"})
        plan = json.loads(urllib.request.urlopen(req).read())
        assert plan["joints"] == [0.0, 20.0, -40.0] and not plan["problems"], plan
        page = urllib.request.urlopen(base + "/").read().decode()
        assert "EXECUTE" in page
    finally:
        srv.shutdown()


def test_a_blocked_joint_the_plan_leaves_alone_does_not_block():
    s = session()
    knee = 2
    # put the knee "past the rollover": a raw position beyond the seam edge
    off, d = params.CALIB_OFFSETS[knee], params.MOTOR_DIRS[knee]
    from qbi_hq.qbi_jog_joint import SEAM_MARGIN_DEG
    raw = 180.0 - SEAM_MARGIN_DEG / 2.0
    steps = int(round(2048 + raw * 4096 / 360.0)) % 4096
    s.jog.steps[knee] = s.driver.bus.pos[13] = steps
    s.limits[knee] = dict(s.limits[knee], stops=None, lo=-400.0, hi=400.0)
    assert not s.jog.joint_state(knee)[0]
    here = [s.jog.target(i) for i in range(3)]
    keep_knee = [here[0], here[1] + 5.0, here[2]]
    assert not s.check(FL, keep_knee), s.check(FL, keep_knee)
    r = s.execute(FL, keep_knee, 0.3)
    assert r["ok"], r
    assert s.driver.bus.pos[13] == steps                     # knee never rewritten
    move_knee = [here[0], here[1], here[2] - 5.0]
    assert any("rollover" in p for p in s.check(FL, move_knee))


def test_after_relax_hand_moves_are_followed():
    s = session()
    s.relax()
    from qbi_hq.qbi_jog_joint import to_steps
    s.driver.bus.pos[12] = to_steps(1, 33.0)                 # moved by hand
    s.start_polling()
    try:
        import time as _t
        for _ in range(50):
            if abs(s.jog.target(1) - 33.0) < 0.2:
                break
            _t.sleep(0.02)
    finally:
        s.stop()
    assert abs(s.jog.target(1) - 33.0) < 0.2, s.jog.target(1)
    assert s.state()["legs"][FL]["joints"][1]["now"] == 33.0


def test_two_legs_move_together_in_one_move():
    moves = []
    s = session(moves=moves)
    r = s.execute_many({FL: [0.0, 20.0, -40.0], FR: [0.0, 30.0, -60.0]}, 1.0)
    assert r["ok"], r
    assert r["legs"] == [FL, FR] and len(r["joints"]) >= 4, r
    # every write carries both legs' moving joints, so they travel as one
    fl_fe, fr_fe = params.SERVO_IDS[1], params.SERVO_IDS[4]
    assert all(fl_fe in m and fr_fe in m for m in moves)
    mid = moves[len(moves) // 2]
    from qbi_hq.qbi_jog_joint import to_logical
    s0 = [0.0, 0.0]   # both hip_fe started at 0 in the sim
    frac_fl = (to_logical(1, mid[fl_fe]) - s0[0]) / 20.0
    frac_fr = (to_logical(4, mid[fr_fe]) - s0[1]) / 30.0
    assert abs(frac_fl - frac_fr) < 0.05, (frac_fl, frac_fr)
    assert abs(s.jog.target(1) - 20.0) < 0.2 and abs(s.jog.target(4) - 30.0) < 0.2


def test_one_bad_leg_means_nothing_moves():
    moves = []
    s = session(moves=moves)
    r = s.execute_many({FL: [0.0, 20.0, -40.0], FR: [0.0, 30.0, 400.0]}, 1.0)
    assert not r["ok"] and "fr_knee" in r["message"], r
    assert moves == []


def test_unpowered_leg_in_a_multi_leg_plan_is_refused():
    moves = []
    s = session(moves=moves, legs=("FL",))
    r = s.execute_many({FL: [0.0, 20.0, -40.0], FR: [0.0, 30.0, -60.0]}, 1.0)
    assert not r["ok"] and "FR is not powered" in r["message"], r
    assert moves == []


def test_http_execute_takes_one_leg_or_several():
    from http.server import ThreadingHTTPServer
    from qbi_hq.qbi_leg_poser import make_handler
    s = session()
    srv = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(s))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"

    def post(body):
        req = urllib.request.Request(base + "/api/execute", method="POST",
                                     data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        return json.loads(urllib.request.urlopen(req).read())
    try:
        r = post({"leg": FL, "joints": [0, 10, -20], "seconds": 0.3})       # the old request
        assert r["ok"], r
        r = post({"plans": {"0": [0, 25, -50], "1": [0, 15, -30]}, "seconds": 0.3})
        assert r["ok"] and r["legs"] == [FL, FR], r
        assert abs(s.jog.target(1) - 25.0) < 0.2 and abs(s.jog.target(4) - 15.0) < 0.2
    finally:
        srv.shutdown()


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
