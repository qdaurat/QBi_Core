#!/usr/bin/env python3
"""Factory setup, stage 2: whole-robot joint calibration, run AFTER all 12
servos have been ID'd and mechanically installed
(qbi_feetech_id_and_zero_set.py, stage 1).

    python3 qbi_factory_setup/qbi_homing_procedure.py            # all 4 legs
    python3 qbi_factory_setup/qbi_homing_procedure.py --legs FL  # one leg
    python3 qbi_factory_setup/qbi_homing_procedure.py --dry-run  # never write

This is the bench-validated single-leg method applied to all four legs. It
solves ONLY calib_offset. motor_dir is treated as an already-known
constant, read from qbi_robot_parameters.MOTOR_DIRS and never modified.

WHY motor_dir is not solved here
--------------------------------
An earlier version of this script solved motor_dir and calib_offset together
from the same two poses. That is not sound for the knee: its hardstop and
zero pose are ~180deg apart, and raw position increasing by 180deg and
decreasing by 180deg land on the IDENTICAL raw value (180 == -180 mod 360).
No two-pose measurement can tell those apart. Taking motor_dir as given
removes the ambiguity completely -- only calib_offset is left, and one
linear equation per pose solves it directly.

Methodology (2 poses per joint)
-------------------------------
  1. Mechanical hardstop -- torque off, rotate the joint to its physical
     limit by hand, press Enter. Its expected logical value is a MECHANICAL
     fact (magnitude from the leg's design) combined with ik_solver.py's own
     verified sign convention -- never a free-standing guess.
  2. Second pose:
       hip_fe / knee -- "leg fully straight", where ik_solver.solve_leg_ik
         computes exactly [0, 0, 0]. That is a structural property of the
         law-of-cosines math, true for ANY L1/L2/L3, so the pose can be
         identified by eye with no IK call at runtime.
       hip_aa -- a SECOND mechanical hardstop instead. Two real hardstops at
         the joint's own physical extremes calibrate tighter than anchoring
         one end to a pose judged by eye.

Each pose gives an INDEPENDENT calib_offset estimate. The script reports both
plus their average, and flags a disagreement over a few degrees loudly --
that is the signature of a real mistake (misread hardstop, a pose that wasn't
where you thought, or a stale MOTOR_DIRS entry), not something to quietly
average away.

Run one leg at a time with --legs the first time through. Twelve joints in
one sitting is a long session, and a mistake on joint 11 is cheaper to catch
if you've already sanity-checked leg 1.
"""

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from qbi_hardware.feetech import FeetechQBi  # noqa: E402
from qbi_factory_setup.calibration_solver import raw_deg, solve_offset  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

# Leg indexing comes from qbi_robot_parameters, the single source of truth.
# hip_aa's HARDSTOP TARGETS mirror between sides; hip_fe's and knee's do not.
# See hardstop_mirrors_between_sides() for why.
from qbi_robot_parameters import LEG_NAMES, LEFT_LEGS  # noqa: E402

# Disagreement between the two independent offset estimates, in degrees,
# above which something is actually wrong rather than just hand-imprecise.
DISAGREEMENT_WARN_DEG = 5.0

# Foot position giving exactly [0,0,0] on all three joints, for ANY L1/L2/L3
# -- derived from qbi_robot_parameters rather than hardcoded, so a leg
# redesign can't leave it silently stale (a hardcoded value already went
# wrong once when the thigh/shin changed from 80/106 to 90/101.7). Left-leg
# y sign (+y is LEFT, so +L1 is outboard on FL/RL); mirrored for right legs
# by zero_foot_position().
ZERO_FOOT_POSITION = (0, params.HIP_LINK_MM, -(params.THIGH_MM + params.SHIN_MM))

# Hardstop's intended logical value per joint type, in ik_solver.py's own
# convention. Magnitude is a mechanical fact; sign comes from ik_solver's
# established convention -- never an independent guess.
#   hip_aa: rotation about +x, so a wider stance is POSITIVE FOR LEFT LEGS
#           (negative for right ones -- see
#           hardstop_mirrors_between_sides). The 30deg hardstop is on the
#           wide-stance side -> +30, left-leg sign.
#   hip_fe: rotation about +y, 0 at the straight zero pose, BACKWARD
#           positive. The hardstop is 90deg back from there -> +90.
#   knee:   straight is 0; the real hardstop is a full 180deg forward fold.
#           The leg is built knees-back so the shin only ever folds forward,
#           which is negative about +y -> -180.
HARDSTOP_LOGICAL_DEG = {
    "hip_aa": 30.0,
    "hip_fe": 90.0,
    "knee": -180.0,
}

# Second-pose override per joint type: a SECOND mechanical hardstop instead
# of the shared zero pose. Absent means "use the zero pose".
#   hip_aa: a hardstop on the OPPOSITE side from the +30 wide-stance one,
#           i.e. the narrow-stance extreme -> -90 (left-leg sign).
SECOND_HARDSTOP_LOGICAL_DEG = {
    "hip_aa": -90.0,
}


def hardstop_mirrors_between_sides(joint_type):
    """True for joints whose HARDSTOP TARGET flips sign on the right legs.

    Only hip_aa -- and note carefully what does and does not mirror. The
    ANGLE CONVENTION does not: since the right-handed rewrite, all three
    thetas are right-hand-rule rotations about FIXED body axes (+x for
    hip_aa, +y for hip_fe and knee), identical on both sides. Nothing about
    the frame itself is per-leg any more.

    What mirrors is the hardstop's physical LOCATION. hip_aa's two hardstops
    sit at the wide- and narrow-stance extremes, and "outboard" points
    opposite ways on the two sides -- +y on FL/RL, -y on FR/RR -- so one and
    the same mechanical stop lands at +30 on a left leg and -30 on a right
    one. hip_fe and knee swing fore/aft, a direction both sides agree on, so
    their targets are identical across all four legs.

    (Called mirrors_between_sides back when theta1's convention really did
    mirror. Same behaviour, but the name now says which of the two things is
    doing the mirroring -- the stop's location, not the sign convention.)

    Get this wrong and FR/RR calibrate against inverted targets; the
    two-estimate cross-check below would scream, but it would read as bad
    posing and send you hunting the wrong cause.
    """
    return joint_type == "hip_aa"


def hardstop_logical(joint_type, leg_index):
    """Hardstop target for this joint on this specific leg."""
    value = HARDSTOP_LOGICAL_DEG[joint_type]
    if value is not None and hardstop_mirrors_between_sides(joint_type) \
            and leg_index not in LEFT_LEGS:
        return -value
    return value


def second_hardstop_logical(joint_type, leg_index):
    """Second-hardstop target, or None to use the zero pose instead."""
    value = SECOND_HARDSTOP_LOGICAL_DEG.get(joint_type)
    if value is not None and hardstop_mirrors_between_sides(joint_type) \
            and leg_index not in LEFT_LEGS:
        return -value
    return value


def zero_foot_position(leg_index):
    """The 'leg fully straight' foot position, y mirrored per side."""
    x, y, z = ZERO_FOOT_POSITION
    return (x, y if leg_index in LEFT_LEGS else -y, z)


def record_pose(driver, servo_id, label):
    input(f"  Pose it at '{label}', then press Enter to record "
          f"(torque is OFF, safe to move by hand)...")
    state = driver.read_state(servo_id)
    raw = state.position if state is not None else None
    if raw is None:
        print(f"    WARNING: no reading from servo {servo_id}.")
    else:
        print(f"    raw_steps={raw}  raw_deg={raw_deg(raw):+.2f}")
    return raw


def calibrate_joint(driver, servo_id, joint_name, joint_type_key, joint_index,
                    leg_index):
    """Two poses -> one calib_offset, with motor_dir taken as known."""
    print(f"\n--- {joint_name} (servo {servo_id}) ---")

    target_hardstop = hardstop_logical(joint_type_key, leg_index)
    if target_hardstop is None:
        print(f"  SKIPPED {joint_name}: no confirmed hardstop target for "
              f"'{joint_type_key}'.")
        return None

    motor_dir = params.MOTOR_DIRS[joint_index]
    target_second = second_hardstop_logical(joint_type_key, leg_index)

    side = "left" if leg_index in LEFT_LEGS else "right"
    if hardstop_mirrors_between_sides(joint_type_key):
        print(f"  ({side} leg -- hip_aa targets mirrored accordingly: "
              f"hardstop {target_hardstop:+.0f}, second {target_second:+.0f})")

    driver.sync_write_torque(servo_id, False)
    hardstop_raw = record_pose(driver, servo_id, "its mechanical hardstop")

    if target_second is not None:
        pose2_label, pose2_logical = "second hardstop", target_second
        pose2_raw = record_pose(driver, servo_id,
                                "its second mechanical hardstop")
    else:
        pose2_label, pose2_logical = "zero pose", 0.0
        pose2_raw = record_pose(
            driver, servo_id,
            "leg fully straight (foot straight down, fully extended)")

    if hardstop_raw is None or pose2_raw is None:
        print(f"  SKIPPED {joint_name}: missing a reading, can't solve.")
        return None

    result = solve_offset(hardstop_raw, target_hardstop,
                          pose2_raw, pose2_logical, motor_dir)
    if result is None:
        print(f"  SKIPPED {joint_name}: hardstop and {pose2_label} read almost "
              f"the same raw position -- these must be physically distinct "
              f"poses.")
        return None

    offset_hardstop, offset_pose2 = result
    disagreement = abs(offset_hardstop - offset_pose2)
    offset = (offset_hardstop + offset_pose2) / 2.0
    flag = ("" if disagreement < DISAGREEMENT_WARN_DEG
            else "  <- unexpected, double check posing or MOTOR_DIRS")
    print(f"  Solved: calib_offset={offset:.2f} (known motor_dir={motor_dir}; "
          f"from hardstop={offset_hardstop:.2f}, "
          f"from {pose2_label}={offset_pose2:.2f}, "
          f"disagreement={disagreement:.2f}deg){flag}")
    return {"calib_offset": round(offset, 2), "disagreement": disagreement}


def write_calibration(new_offsets, new_dirs):
    """Rewrite CALIB_OFFSETS/MOTOR_DIRS in qbi_robot_parameters.py."""
    path = Path(__file__).resolve().parent.parent / "qbi_robot_parameters.py"
    text = path.read_text()
    text = re.sub(r"CALIB_OFFSETS = \[.*?\]", f"CALIB_OFFSETS = {new_offsets}",
                  text, count=1, flags=re.DOTALL)
    text = re.sub(r"MOTOR_DIRS = \[.*?\]", f"MOTOR_DIRS = {new_dirs}",
                  text, count=1, flags=re.DOTALL)
    path.write_text(text)
    return path


def build_parser():
    p = argparse.ArgumentParser(
        description="Solve every joint's calib_offset from reference poses.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--legs", default="all",
                   help="comma-separated legs to do: FL,FR,RL,RR or 'all'")
    p.add_argument("--dry-run", action="store_true",
                   help="solve and report, never offer to write")
    p.add_argument("--port", default=params.SERIAL_PORT)
    return p


def parse_legs(spec):
    if spec.strip().lower() == "all":
        return list(range(4))
    indices = []
    for token in spec.split(","):
        name = token.strip().upper()
        if name not in LEG_NAMES:
            raise ValueError(f"unknown leg {name!r}, expected one of "
                             f"{', '.join(LEG_NAMES)}")
        indices.append(LEG_NAMES.index(name))
    return sorted(set(indices))


def main(argv=None):
    args = build_parser().parse_args(argv)

    try:
        legs = parse_legs(args.legs)
    except ValueError as exc:
        print(exc)
        return 1

    joint_indices = [leg * 3 + j for leg in legs for j in range(3)]
    servo_ids = [params.SERVO_IDS[i] for i in joint_indices]

    driver = FeetechQBi(port=args.port, baud=params.BAUD_RATE,
                        servo_ids=servo_ids)
    driver.open()
    try:
        missing = [sid for sid in servo_ids if driver.ping(sid) is None]
        if missing:
            print(f"Servo(s) {missing} did not respond. Check wiring/power "
                  f"-- aborting.")
            return 1
        print(f"Homing {', '.join(LEG_NAMES[i] for i in legs)} "
              f"({len(servo_ids)} joints). Torque is off throughout.")

        results = {}
        for leg in legs:
            print(f"\n{'=' * 56}\n  {LEG_NAMES[leg]} leg\n{'=' * 56}")
            print(f"  zero pose = foot at {zero_foot_position(leg)}")
            for j in range(3):
                index = leg * 3 + j
                results[index] = calibrate_joint(
                    driver, params.SERVO_IDS[index], params.JOINT_NAMES[index],
                    params.JOINT_TYPES[j], index, leg)

        for servo_id in servo_ids:
            driver.sync_write_torque(servo_id, False)

        _print_summary(results, legs)

        new_offsets = list(params.CALIB_OFFSETS)
        for index, result in results.items():
            if result is not None:
                new_offsets[index] = result["calib_offset"]

        untouched = [i for i in range(12) if i not in results]
        print("\nProposed qbi_robot_parameters.py update "
              "(MOTOR_DIRS is NOT modified by this script):")
        print(f"  CALIB_OFFSETS = {new_offsets}")
        if untouched:
            print(f"  indices {untouched} not covered by this run, "
                  f"passed through unchanged")

        if args.dry_run:
            print("\n--dry-run: nothing written.")
            return 0

        answer = input("\nWrite CALIB_OFFSETS to qbi_robot_parameters.py? "
                       "[y/N] ").strip().lower()
        if answer != "y":
            print("Not writing. Nothing changed.")
            return 0

        path = write_calibration(new_offsets, list(params.MOTOR_DIRS))
        print(f"Updated {path}.")
        return 0
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 1
    finally:
        for servo_id in servo_ids:
            try:
                driver.sync_write_torque(servo_id, False)
            except Exception:
                pass
        driver.close()


def _print_summary(results, legs):
    print("\n\n=== Summary ===")
    print(f"{'joint':>10} {'servo':>6} {'motor_dir':>10} {'calib_offset':>13} "
          f"{'disagree':>10}")
    suspect = []
    for leg in legs:
        for j in range(3):
            index = leg * 3 + j
            name = params.JOINT_NAMES[index]
            servo = params.SERVO_IDS[index]
            result = results.get(index)
            if result is None:
                print(f"{name:>10} {servo:>6}   -- not solved, keeping "
                      f"existing value --")
                continue
            disagreement = result["disagreement"]
            mark = "" if disagreement < DISAGREEMENT_WARN_DEG else "  <-"
            print(f"{name:>10} {servo:>6} {params.MOTOR_DIRS[index]:>10} "
                  f"{result['calib_offset']:>13.2f} "
                  f"{disagreement:>7.2f}deg{mark}")
            if disagreement >= DISAGREEMENT_WARN_DEG:
                suspect.append(name)

    if suspect:
        print(f"\n  {len(suspect)} joint(s) disagree between their two pose "
              f"estimates:")
        print(f"    {', '.join(suspect)}")
        print("  That usually means a misread hardstop, a pose that wasn't")
        print("  where you thought, or a wrong MOTOR_DIRS entry for that")
        print("  joint. Worth redoing those before writing.")


if __name__ == "__main__":
    sys.exit(main())
