#!/usr/bin/env python3
"""Set the hip_fe and knee zeros from ONE known pose: the full crouch.

    python3 qbi_hq/qbi_zero_from_pose.py --dry-run      # read and show, change nothing
    python3 qbi_hq/qbi_zero_from_pose.py                # ... then write after y/N
    python3 qbi_hq/qbi_zero_from_pose.py --legs FL RL

Put the robot in the reference pose first (torque off, by hand):

    every THIGH horizontal, pointing straight BACK      hip_fe = +90 deg
    every KNEE fully folded, shin flat along the thigh  knee   = -180 deg

The script reads where each servo is and moves ONLY the zero (the offset in
CALIB_OFFSETS) so that this pose reads +90 / -180. Direction (MOTOR_DIRS) and
the measured range are kept: the stops recorded by qbi_leg_calibration.py are
shifted by the same amount, so qbi_hq/leg_calibration/<LEG>.json stays valid
for the jog screen and the poser. hip_aa is not touched -- in this pose the
folded leg lies along the hip_aa axis, so the pose says nothing about it.

Why this is enough: the IK needs to know where "straight" is on each joint.
Range and direction came out right in the 2026-12-11 calibration, but its
zero was taken halfway between the stops. One recognisable pose fixes that.

Checks printed for each joint, so a wrong pose is caught before writing:
  * the knee should sit ON its folded stop, and its travel of ~180 deg puts
    the other stop at ~0 (the straight leg);
  * the thigh should sit near its backward stop, the forward stop near 0.
"""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import qbi_robot_parameters as params  # noqa: E402
from qbi_factory_setup.calibration_solver import raw_deg  # noqa: E402
from qbi_hq.qbi_leg_calibration import write_params  # noqa: E402
from qbi_hq.qbi_jog_joint import RECORDS, to_logical, zero_shift  # noqa: E402

HIP_FE, KNEE = 1, 2
REFERENCE = {HIP_FE: 90.0, KNEE: -180.0}
WARN_FROM_STOP_DEG = 10.0     # pose this far from the expected stop: say so


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def unwrap_near(value, lo, hi):
    """value, +-360, whichever is closest to the range lo..hi (the servo
    reports across its 0/4095 seam as a jump of 360)."""
    mid = (lo + hi) / 2.0
    return min((value + k * 360.0 for k in (-1, 0, 1)), key=lambda v: abs(v - mid))


def solve(index, steps, record, reference):
    """New zero for one joint. Returns a dict with the old reading, the
    shift, the new offset and the record's stops moved by the shift."""
    d, off = params.MOTOR_DIRS[index], params.CALIB_OFFSETS[index]
    zs = zero_shift(index)                 # KNEE_STRAIGHT_DEG on a knee
    now = to_logical(index, steps)
    moved = 0.0 if record is None else zs - float(record.get("knee_straight_deg", 0.0))
    if record is not None:
        lo = min(record["end_1_deg"], record["end_2_deg"]) + moved
        hi = max(record["end_1_deg"], record["end_2_deg"]) + moved
        now = unwrap_near(now, lo, hi)
    shift = reference - now
    new_off = round(wrap180(raw_deg(steps) - (reference - zs) * d), 2)
    out = {"now": round(now, 1), "shift": round(shift, 1),
           "old_offset": off, "new_offset": new_off, "warnings": []}
    if record is not None:
        out["end_1_deg"] = round(record["end_1_deg"] + moved + shift, 2)
        out["end_2_deg"] = round(record["end_2_deg"] + moved + shift, 2)
        new_lo, new_hi = sorted((out["end_1_deg"], out["end_2_deg"]))
        nearest = min((new_lo, new_hi), key=lambda s: abs(s - reference))
        if abs(nearest - reference) > WARN_FROM_STOP_DEG:
            out["warnings"].append(f"the pose is {abs(nearest - reference):.0f} deg from "
                                   "the nearest stop -- is the joint really where the "
                                   "reference pose says?")
        other = new_hi if nearest == new_lo else new_lo
        if abs(other - zs) > 15.0:
            out["warnings"].append(f"the other stop lands at {other:.0f} deg, not near 0 "
                                   "(straight / vertical)")
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--legs", nargs="+", choices=params.LEG_NAMES,
                   default=list(params.LEG_NAMES))
    p.add_argument("--hip-fe", type=float, default=REFERENCE[HIP_FE],
                   help="hip_fe angle of the reference pose (default +90: thigh back, horizontal)")
    p.add_argument("--knee", type=float, default=REFERENCE[KNEE],
                   help="knee angle of the reference pose (default -180: fully folded)")
    p.add_argument("--dry-run", action="store_true", help="read and show, change nothing")
    p.add_argument("--port", default=params.SERIAL_PORT)
    args = p.parse_args(argv)
    reference = {HIP_FE: args.hip_fe, KNEE: args.knee}
    legs = [params.LEG_NAMES.index(n) for n in args.legs]

    records = {}
    for path in sorted(RECORDS.glob("*.json")):
        records[path.stem] = json.loads(path.read_text())

    from qbi_hardware.feetech import FeetechQBi
    ids = [params.SERVO_IDS[leg * 3 + j] for leg in legs for j in (HIP_FE, KNEE)]
    bus = FeetechQBi(port=args.port, baud=params.BAUD_RATE, servo_ids=ids)
    bus.open()
    try:                       # read only -- never a write
        got = {}
        for _ in range(5):
            for sid, s in zip(ids, bus.read_states(ids)):
                if s is not None:
                    got[sid] = s.position
    finally:
        bus.close()

    print(f"Reference pose: hip_fe = {args.hip_fe:+.0f}, knee = {args.knee:+.0f}\n")
    print(f"  {'joint':10s} {'reads':>7s} {'-> now':>7s} {'shift':>7s}   "
          f"{'offset old -> new':>20s}   stops after")
    plan = {}
    for leg in legs:
        rec_leg = records.get(params.LEG_NAMES[leg], {}).get("joints", {})
        for j in (HIP_FE, KNEE):
            i = leg * 3 + j
            name = params.JOINT_NAMES[i]
            sid = params.SERVO_IDS[i]
            if sid not in got:
                print(f"  {name:10s}  no reply -- skipped")
                continue
            r = solve(i, got[sid], rec_leg.get(name), reference[j])
            plan[i] = r
            stops = (f"{r['end_1_deg']:7.1f} / {r['end_2_deg']:7.1f}"
                     if "end_1_deg" in r else "(no record)")
            print(f"  {name:10s} {r['now']:7.1f} {reference[j]:7.1f} {r['shift']:+7.1f}   "
                  f"{r['old_offset']:9.2f} -> {r['new_offset']:8.2f}   {stops}")
            for w in r["warnings"]:
                print(f"      warning: {w}")
    if not plan:
        print("Nothing read.")
        return 1
    if args.dry_run:
        print("\n--dry-run: nothing changed.")
        return 0
    if input("\nWrite these zeros into qbi_robot_parameters.py and shift the "
             "records? [y/N] ").strip().lower() != "y":
        print("Not written.")
        return 0

    for leg in legs:
        full = [{"offset": params.CALIB_OFFSETS[leg * 3 + j], "dir": params.MOTOR_DIRS[leg * 3 + j]}
                for j in range(3)]
        changed = False
        for j in (HIP_FE, KNEE):
            if leg * 3 + j in plan:
                full[j]["offset"] = plan[leg * 3 + j]["new_offset"]
                changed = True
        if not changed:
            continue
        write_params(leg, full)
        rec = records.get(params.LEG_NAMES[leg])
        if rec is not None:
            for j in (HIP_FE, KNEE):
                i, name = leg * 3 + j, params.JOINT_NAMES[leg * 3 + j]
                if i in plan and name in rec["joints"]:
                    rj = rec["joints"][name]
                    rj["offset"] = plan[i]["new_offset"]
                    rj["end_1_deg"] = plan[i]["end_1_deg"]
                    rj["end_2_deg"] = plan[i]["end_2_deg"]
                    if name.endswith("knee"):
                        rj["knee_straight_deg"] = zero_shift(i)
                    rj.setdefault("notes", []).append(
                        f"zero moved by {plan[i]['shift']:+.1f} deg from the crouch pose "
                        f"(qbi_zero_from_pose, hip_fe {args.hip_fe:+.0f} / knee {args.knee:+.0f})")
            (RECORDS / f"{params.LEG_NAMES[leg]}.json").write_text(json.dumps(rec, indent=2) + "\n")
    print("Written. Check: python3 qbi_hq/qbi_jog_joint.py --legs FL  (straight leg = knee 0)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
