#!/usr/bin/env python3
"""Calibrate the legs one at a time, joint by joint: FIRST END -> MIDDLE (zero) -> SECOND END.

    python3 qbi_hq/qbi_leg_calibration.py               # FL, FR, RL, RR in turn
    python3 qbi_hq/qbi_leg_calibration.py --leg FL      # one leg
    python3 qbi_hq/qbi_leg_calibration.py --legs RL RR --joints knee
    python3 qbi_hq/qbi_leg_calibration.py --dry-run     # never writes params

Torque is OFF the whole time: you move each joint by hand. For every joint
the script asks for three poses, in this order:

    1. FIRST END    push the joint against one mechanical stop  -> Enter
    2. MIDDLE       hold it at the joint's ZERO pose            -> Enter
    3. SECOND END   push it against the other mechanical stop   -> Enter

The MIDDLE is the IK's zero, not "halfway between the stops":
    hip_aa  hip link horizontal (foot straight below the hip, |y| = L1)
    hip_fe  thigh hanging straight down
    knee    shin in line with the thigh (leg straight)

What it solves, per joint:
    CALIB_OFFSETS  from the MIDDLE pose alone (logical 0 there).
    MOTOR_DIRS     from which way the joint turned to reach each end. The
                   script names each end ("thigh BACKWARD", ...) and knows its
                   logical sign from ik_solver's convention, so a servo with
                   flipped polarity is detected and corrected here.

Why this can solve direction when qbi_homing_procedure.py cannot: that
script takes two static readings, and for the knee they are ~180 deg apart,
where +180 and -180 land on the same raw value. This one READS THE SERVO
CONTINUOUSLY while you move the joint and adds up every small step, so it
knows the joint went 175 deg one way and not 185 the other.

It also reports each joint's measured stops in logical degrees, and warns
when params.SAFE_RANGE_DEG_BY_JOINT_TYPE reaches past them (the gait could
then drive the joint into its stop) or when the range crosses the servo's
0/4095 seam (it could not be commanded across it).

The result is printed, saved to qbi_hq/leg_calibration/<LEG>.json,
and -- after you confirm, right after each leg -- written into
qbi_robot_parameters.py for that leg's joints only, so stopping half-way
keeps the legs already done. A leg with a silent servo or a failed joint can
be retried, redone or skipped. --dry-run never writes params.
"""

import argparse
import json
import re
import select
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import qbi_robot_parameters as params  # noqa: E402
from qbi_factory_setup.calibration_solver import raw_deg  # noqa: E402
from qbi_robot_parameters import LEFT_LEGS, LEG_NAMES  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parent.parent
RESULTS_DIR = Path(__file__).resolve().parent / "leg_calibration"

POLL_S = 0.02            # read the servo every 20 ms while you move it
GAP_WARN_S = 0.25        # longer than this without a reading: tracking may slip
MIN_TRAVEL_DEG = 10.0    # an end closer than this to the middle says nothing about direction
SAFE_MARGIN_DEG = 1.0    # tolerance on "safe range reaches past the stop"

# Each joint's two ends, in the order they are asked for, with the sign the
# end has in ik_solver's logical frame (left legs; hip_aa flips on the
# right, because "outward" is -y there -- see qbi_homing_procedure's
# hardstop_mirrors_between_sides). +0 means "may sit right at zero".
JOINT_ENDS = {
    "hip_aa": (("OUTWARD: foot swung away from the body (wide stance)", +1),
               ("INWARD: foot swung under the body (narrow stance)", -1)),
    "hip_fe": (("BACKWARD: thigh swung toward the tail", +1),
               ("FORWARD: thigh swung toward the nose", -1)),
    "knee": (("FOLDED: shin folded forward as far as it goes", -1),
             ("OPEN: shin swung back the other way (may be at straight)", +1)),
}
ZERO_POSE = {
    "hip_aa": "hip link HORIZONTAL (foot straight below the hip)",
    "hip_fe": "thigh hanging STRAIGHT DOWN",
    "knee": "leg STRAIGHT (shin in line with the thigh)",
}


def wrap_deg(deg):
    """Into [-180, 180)."""
    return (deg + 180.0) % 360.0 - 180.0


class Unwrapper:
    """Accumulates a joint's motion from successive raw readings, so a turn
    of more than 180 deg is not folded back. Needs readings closer together
    than half a turn, which a hand-moved joint at 50 Hz always is."""

    def __init__(self, first_steps):
        self.last = raw_deg(first_steps)
        self.total = 0.0

    def update(self, steps):
        now = raw_deg(steps)
        self.total += wrap_deg(now - self.last)
        self.last = now
        return self.total


def end_sign(joint_type, leg_index, which):
    """Logical sign of end `which` (0 or 1) of this joint on this leg."""
    sign = JOINT_ENDS[joint_type][which][1]
    if joint_type == "hip_aa" and leg_index not in LEFT_LEGS:
        sign = -sign
    return sign


def solve_joint(joint_type, leg_index, zero_steps, travel_1, travel_2):
    """Solve one joint from its three poses.

    zero_steps -- raw servo steps at the MIDDLE (zero) pose
    travel_1/2 -- unwrapped raw degrees from the middle to the first/second
                  end (positive = the servo's raw position increased)

    Returns a dict with offset, dir, the two ends in logical degrees, and
    lists of problems ("errors" make the result unusable, "warnings" don't).
    """
    errors, warnings = [], []
    offset = round(raw_deg(zero_steps), 2)
    s1 = end_sign(joint_type, leg_index, 0)
    s2 = end_sign(joint_type, leg_index, 1)

    votes = []
    if abs(travel_1) >= MIN_TRAVEL_DEG:
        votes.append(s1 * (1 if travel_1 > 0 else -1))
    if abs(travel_2) >= MIN_TRAVEL_DEG:
        votes.append(s2 * (1 if travel_2 > 0 else -1))
    if not votes:
        errors.append("neither end is more than "
                      f"{MIN_TRAVEL_DEG:.0f} deg from the middle -- the joint "
                      "did not move?")
        motor_dir = None
    elif len(set(votes)) > 1:
        errors.append("both ends are on the SAME side of the middle -- the "
                      "middle was not between them, or the same stop was "
                      "used twice")
        motor_dir = None
    else:
        motor_dir = votes[0]

    result = {"offset": offset, "dir": motor_dir,
              "raw_travel_1": round(travel_1, 2),
              "raw_travel_2": round(travel_2, 2),
              "errors": errors, "warnings": warnings}
    if motor_dir is None:
        return result

    end_1 = round(travel_1 * motor_dir, 2)
    end_2 = round(travel_2 * motor_dir, 2)
    result["end_1_deg"] = end_1
    result["end_2_deg"] = end_2

    lo_stop, hi_stop = min(end_1, end_2, 0.0), max(end_1, end_2, 0.0)
    lo_safe, hi_safe = params.SAFE_RANGE_DEG_BY_JOINT_TYPE[joint_type]
    if lo_safe < lo_stop - SAFE_MARGIN_DEG or hi_safe > hi_stop + SAFE_MARGIN_DEG:
        warnings.append(f"safe range {lo_safe:g}..{hi_safe:g} reaches past the "
                        f"measured stops {lo_stop:.1f}..{hi_stop:.1f}: the gait "
                        "can drive this joint into its stop")

    # Commanded steps are CENTER + (offset + logical*dir) * k, with no wrap:
    # every pose between the stops must map inside the servo's 0..4095.
    raw_ends = (offset + travel_1, offset + travel_2)
    if any(r < -180.0 or r >= 180.0 for r in raw_ends):
        warnings.append("the joint's range crosses the servo's 0/4095 seam "
                        f"(raw {raw_ends[0]:.1f} / {raw_ends[1]:.1f} deg): "
                        "re-seat the horn so the middle sits nearer raw 0")
    return result


# -- hardware ------------------------------------------------------------

def _read_steps(bus, servo_id):
    state = bus.read_state(servo_id)
    return None if state is None else state.position


def _wait_tracking(bus, servo_id, tracker, prompt):
    """Keep reading the servo until Enter. Returns (steps, total, gap_s)."""
    print(f"    {prompt}  -> Enter")
    last_ok = time.monotonic()
    worst_gap = 0.0
    steps = None
    while True:
        s = _read_steps(bus, servo_id)
        now = time.monotonic()
        if s is not None:
            worst_gap = max(worst_gap, now - last_ok)
            last_ok = now
            steps = s
            total = tracker.update(s)
            sys.stdout.write(f"\r      moved {total:+7.1f} deg   ")
            sys.stdout.flush()
        ready, _, _ = select.select([sys.stdin], [], [], POLL_S)
        if ready:
            sys.stdin.readline()
            if steps is not None and now - last_ok < GAP_WARN_S:
                print()
                return steps, tracker.total, worst_gap
            print("\r      no fresh reading from the servo -- try Enter again")


def calibrate_joint(bus, leg, j):
    index = leg * 3 + j
    name = params.JOINT_NAMES[index]
    joint_type = params.JOINT_TYPES[j]
    servo_id = params.SERVO_IDS[index]
    print(f"\n  --- {name} (id {servo_id}) ---")

    first = None
    while first is None:
        first = _read_steps(bus, servo_id)
    tracker = Unwrapper(first)
    gaps = []
    _, at_1, g = _wait_tracking(bus, servo_id, tracker,
                                f"1. FIRST END  -- {JOINT_ENDS[joint_type][0][0]}")
    gaps.append(g)
    zero_steps, at_zero, g = _wait_tracking(bus, servo_id, tracker,
                                            f"2. MIDDLE     -- {ZERO_POSE[joint_type]}")
    gaps.append(g)
    _, at_2, g = _wait_tracking(bus, servo_id, tracker,
                                f"3. SECOND END -- {JOINT_ENDS[joint_type][1][0]}")
    gaps.append(g)

    result = solve_joint(joint_type, leg, zero_steps,
                         at_1 - at_zero, at_2 - at_zero)
    if max(gaps) > GAP_WARN_S:
        result["warnings"].append(f"the servo went quiet for {max(gaps):.2f} s "
                                  "while moving -- if it moved fast then, the "
                                  "tracked angle may be off; redo this joint")
    return name, result


def write_params(leg, results):
    """Replace this leg's 3 entries in CALIB_OFFSETS / MOTOR_DIRS."""
    offsets = list(params.CALIB_OFFSETS)
    dirs = list(params.MOTOR_DIRS)
    for j in range(3):
        r = results[j]
        offsets[leg * 3 + j] = r["offset"]
        dirs[leg * 3 + j] = r["dir"]
    path = REPO_ROOT / "qbi_robot_parameters.py"
    text = path.read_text()
    text = re.sub(r"CALIB_OFFSETS = \[.*?\]", f"CALIB_OFFSETS = {offsets}",
                  text, count=1, flags=re.DOTALL)
    text = re.sub(r"MOTOR_DIRS = \[.*?\]", f"MOTOR_DIRS = {dirs}",
                  text, count=1, flags=re.DOTALL)
    path.write_text(text)
    params.CALIB_OFFSETS[:] = offsets
    params.MOTOR_DIRS[:] = dirs
    return path


def _summary(leg, names, results):
    print(f"\n{'=' * 72}\n  {LEG_NAMES[leg]} result\n{'=' * 72}")
    print(f"  {'joint':10s} {'offset':>8s} {'(was)':>8s} {'dir':>4s} {'(was)':>5s}"
          f"   {'end 1':>7s} {'end 2':>7s}  safe range")
    for j, (name, r) in enumerate(zip(names, results)):
        i = leg * 3 + j
        lo, hi = params.SAFE_RANGE_DEG_BY_JOINT_TYPE[params.JOINT_TYPES[j]]
        if r["dir"] is None:
            print(f"  {name:10s}  FAILED")
        else:
            print(f"  {name:10s} {r['offset']:8.2f} {params.CALIB_OFFSETS[i]:8.2f} "
                  f"{r['dir']:+4d} {params.MOTOR_DIRS[i]:+5d}   "
                  f"{r['end_1_deg']:7.1f} {r['end_2_deg']:7.1f}  {lo:g}..{hi:g}")
        for e in r["errors"]:
            print(f"      ERROR: {e}")
        for w in r["warnings"]:
            print(f"      warning: {w}")


def build_parser():
    p = argparse.ArgumentParser(
        description="Calibrate legs one at a time: first end -> middle -> "
                    "second end, per joint.",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    p.add_argument("--legs", nargs="+", choices=LEG_NAMES, default=list(LEG_NAMES),
                   help="legs to do, in this order (default: FL FR RL RR)")
    p.add_argument("--leg", choices=LEG_NAMES, default=None,
                   help="just this one leg (same as --legs LEG)")
    p.add_argument("--joints", nargs="+", choices=params.JOINT_TYPES,
                   default=list(params.JOINT_TYPES),
                   help="only these joints of each leg (default: all three)")
    p.add_argument("--dry-run", action="store_true",
                   help="measure and report, never write qbi_robot_parameters.py")
    p.add_argument("--port", default=params.SERIAL_PORT)
    return p


def _ask(prompt, choices):
    """Ask until the answer is one of `choices` (first one = Enter)."""
    while True:
        answer = input(prompt).strip().lower() or choices[0]
        if answer in choices:
            return answer


def save_record(leg, names, results):
    RESULTS_DIR.mkdir(exist_ok=True)
    out = RESULTS_DIR / f"{LEG_NAMES[leg]}.json"
    out.write_text(json.dumps({"leg": LEG_NAMES[leg],
                               "when": datetime.now().isoformat(timespec="seconds"),
                               "joints": dict(zip(names, results))}, indent=2) + "\n")
    return out


def run_leg(bus, leg, js, dry_run):
    """Calibrate one leg. Returns 'done', 'skip' or 'quit'."""
    ids = [params.SERVO_IDS[leg * 3 + j] for j in js]
    while True:
        missing = [sid for sid in ids if bus.ping(sid) is None]
        if not missing:
            break
        print(f"  Servo(s) {missing} on {LEG_NAMES[leg]} did not answer.")
        choice = _ask("  [r]etry / [s]kip this leg / [q]uit? ", ["r", "s", "q"])
        if choice == "s":
            return "skip"
        if choice == "q":
            return "quit"
    for sid in ids:
        bus.sync_write_torque(sid, False)

    while True:
        names, results = [], []
        for j in js:
            name, r = calibrate_joint(bus, leg, j)
            names.append(name)
            results.append(r)
        _summary(leg, names, results)
        out = save_record(leg, names, results)
        print(f"\n  saved {out.relative_to(REPO_ROOT)}")
        if not any(r["errors"] for r in results):
            break
        choice = _ask(f"  Some joints FAILED. [r]edo {LEG_NAMES[leg]} / "
                      "[s]kip it / [q]uit? ", ["r", "s", "q"])
        if choice == "s":
            return "skip"
        if choice == "q":
            return "quit"

    if dry_run:
        print("  --dry-run: qbi_robot_parameters.py not changed.")
        return "done"
    if _ask("  Write these into qbi_robot_parameters.py? [y/N] ", ["n", "y"]) != "y":
        print("  Not written.")
        return "done"
    full = []
    for j in range(3):
        if j in js:
            full.append(results[js.index(j)])
        else:
            i = leg * 3 + j
            full.append({"offset": params.CALIB_OFFSETS[i], "dir": params.MOTOR_DIRS[i]})
    path = write_params(leg, full)
    print(f"  Wrote {LEG_NAMES[leg]} into {path.name}.")
    return "done"


def main(argv=None):
    args = build_parser().parse_args(argv)
    legs = [LEG_NAMES.index(n) for n in ([args.leg] if args.leg else args.legs)]
    js = [params.JOINT_TYPES.index(t) for t in args.joints]
    ids = [params.SERVO_IDS[leg * 3 + j] for leg in legs for j in js]

    from qbi_hardware.feetech import FeetechQBi
    bus = FeetechQBi(port=args.port, baud=params.BAUD_RATE, servo_ids=ids)
    bus.open()
    print(f"Calibrating {' '.join(LEG_NAMES[l] for l in legs)}: torque OFF, "
          "move each joint by hand.\n"
          "For each joint: FIRST END, then MIDDLE (its zero), then SECOND END.\n"
          "Move smoothly; the script follows the joint the whole way.")
    done = []
    try:
        for n, leg in enumerate(legs):
            print(f"\n{'#' * 72}\n  LEG {LEG_NAMES[leg]}  ({n + 1} of {len(legs)})\n{'#' * 72}")
            if n > 0:
                choice = _ask(f"  Ready for {LEG_NAMES[leg]}? [Enter] go / "
                              "[s]kip / [q]uit ", ["", "s", "q"])
                if choice == "s":
                    continue
                if choice == "q":
                    break
            outcome = run_leg(bus, leg, js, args.dry_run)
            if outcome == "quit":
                break
            if outcome == "done":
                done.append(LEG_NAMES[leg])
    finally:
        bus.close()
    print(f"\nFinished: {', '.join(done) or 'no legs'}. "
          "Check with: python3 -m qbi_monitor.qbi_servo_status --once")
    return 0


if __name__ == "__main__":
    sys.exit(main())
