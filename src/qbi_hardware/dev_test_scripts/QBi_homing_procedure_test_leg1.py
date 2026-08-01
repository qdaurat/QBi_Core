#!/usr/bin/env python3
"""Dev/bench version of the homing procedure, scoped to ONLY the FL leg
(servos 11-13) -- for iterating on and validating calibration against the one
physical bench leg, before rolling changes into
qbi_factory_setup/QBi_homing_procedure.py.

This script solves ONLY calib_offset, per joint. motor_dir is NOT solved
here -- it's treated as an already-known constant, read straight from
qbi_robot_parameters.MOTOR_DIRS, and is never written back. That's a
deliberate scope change from an earlier version of this script that solved
both from these same two poses: with an unknown motor_dir, a pose pair
~180deg apart (true of the knee's hardstop-to-zero span) has a genuine,
irreducible sign ambiguity (raw increasing by 180deg and decreasing by
180deg land on the identical raw position, 180 == -180 mod 360) that a
two-pose measurement can't resolve. Given motor_dir instead of solving for
it removes that ambiguity entirely -- there's nothing left to disambiguate,
since only calib_offset remains unknown, and one linear equation per pose
solves for it directly.

Methodology (2 poses per joint, hardstop + a second reference pose):
  1. Mechanical hardstop -- torque off, you rotate it to its physical limit,
     press Enter to record. Its expected logical value below is a MECHANICAL
     fact (magnitude from the leg's design spec) combined with
     ik_solver.py's own established, verified sign convention for that
     joint -- never an independently hand-guessed number. See
     HARDSTOP_LOGICAL_DEG's comments for the reasoning per joint.
  2. The second pose is normally "leg fully straight" -- foot at
     (0, -HIP_LINK_MM, -(THIGH_MM+SHIN_MM)) -- torque off, you extend the
     leg fully by eye, press Enter to record. ik_solver.solve_leg_ik at that
     exact position computes EXACTLY [0, 0, 0] for all three joints, and
     this is a structural property of the law-of-cosines math (true for ANY
     L1/L2/L3, including after a leg redesign changes them -- see
     ZERO_FOOT_POSITION below, computed from qbi_robot_parameters.py rather
     than hand-typed) -- so it's safe to identify this pose by eye, with no
     IK call needed at runtime.
     hip_aa instead uses a SECOND mechanical hardstop here (see
     SECOND_HARDSTOP_LOGICAL_DEG) -- two real hardstops, at the joint's own
     two physical extremes, calibrate tighter than anchoring one end to a
     hardstop and the other to a pose identified purely by eye.

Both poses give an INDEPENDENT calib_offset estimate (calibration_solver.
solve_offset) once motor_dir is known; this script reports both and their
average, and flags it loudly if they disagree by more than a few degrees --
that disagreement is the sign of a real mistake (wrong hardstop reading, a
pose that wasn't actually where you thought, or a stale MOTOR_DIRS entry),
not something to silently average past.

This intentionally does NOT reuse QBi_homing_procedure.py's calibrate_joint
(that one still solves motor_dir too, from the old 2-pose IK-anchored
method) -- only write_calibration() (the regex-based qbi_robot_parameters.py
updater) and calibration_solver's raw_deg are shared, since those two are
methodology-agnostic.

Run directly:

    python3 src/qbi_hardware/dev_test_scripts/QBi_homing_procedure_test_leg1.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "qbi_factory_setup"))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import QBi_homing_procedure as homing  # noqa: E402 (reused only for write_calibration + FeetechQBi)
from calibration_solver import raw_deg, solve_offset, MIN_POSE_SEPARATION_DEG  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

SERVO_IDS = params.SERVO_IDS[0:3]
JOINT_NAMES = params.JOINT_NAMES[0:3]
JOINT_TYPES = params.JOINT_TYPES  # ["hip_aa", "hip_fe", "knee"]

# Foot position that gives exactly [0,0,0] for all 3 joints, for ANY
# L1/L2/L3 (see module docstring) -- computed from qbi_robot_parameters.py's
# geometry rather than hardcoded, so a leg redesign (L2/L3 changing) can't
# leave this silently wrong the way a hardcoded (0, -42, -186) already did
# once (that value was exact for the OLD 80/106 thigh/shin, not the current
# 90/105 -- full extension is now -195, not -186).
ZERO_FOOT_POSITION = (0, -params.HIP_LINK_MM, -(params.THIGH_MM + params.SHIN_MM))

# Hardstop's intended logical value (ik_solver.py's own convention) per
# joint type: magnitude from the leg's mechanical design, sign from
# ik_solver.py's established, MOUNTING-INDEPENDENT convention -- never a
# free-standing guess:
#   - hip_aa: wider stance is verified NEGATIVE in ik_solver's output
#     (y=-85 -> -20deg, y=0 -> +17deg). The 30deg hardstop is on the wider
#     -stance/CCW side -> target -30.0.
#   - knee: confirmed this session -- knee is straight (0deg) at the zero
#     pose (matches ik_solver's theta3=0 at full extension), and the real
#     mechanical hardstop is a FULL 180deg fold, CW/forward (the shin
#     swinging forward, under the body) -- not the previously-assumed
#     90deg. bending/crouching is ALWAYS negative in ik_solver.py's theta3
#     formula (theta3 = -(pi - theta3_rad), structurally <=0 for any real
#     crouch, ranging the full 0..-180 as the leg folds from straight to
#     fully collapsed) -- this is a property of the leg's geometry, not the
#     servo's mounting, so it doesn't change even with this leg's flipped
#     knee mounting. The 180deg forward-fold hardstop -> target -180.0.
#   - hip_fe: confirmed on hardware -- hardstop is 90deg from the
#     standing-straight zero pose with the leg swinging BACKWARD (trailing
#     behind the body), not forward. ik_solver.py's convention (documented
#     in its class docstring, +x = forward): moving the foot forward
#     strictly INCREASES theta2, moving it backward strictly decreases it,
#     with theta2 = 0 exactly at the (x=0) zero pose above -- enforced by
#     dev_test_scripts/test_ik_math.py (not hand-verified against a specific
#     numeric example here, which would go stale the same way the old
#     ZERO_FOOT_POSITION did on the last leg redesign). So the 90deg
#     BACKWARD-swing hardstop -> target -90.0.
HARDSTOP_LOGICAL_DEG = {
    "hip_aa": -30.0,
    "hip_fe": -90.0,
    "knee": -180.0,
}

# Second-pose override, per joint type: a SECOND mechanical hardstop instead
# of the shared "leg fully straight" zero pose (see calibrate_joint). Same
# sourcing rule as HARDSTOP_LOGICAL_DEG -- a MECHANICAL fact combined with
# ik_solver.py's convention, never a free-standing guess. Not set (absent
# from this dict) means "use the zero pose," same as before.
#   - hip_aa: a hardstop was added on the OPPOSITE side from the existing
#     -30 (wide-stance) one -- i.e. the narrow-stance/cross-body extreme.
#     Per the same convention (wide stance verified NEGATIVE), the opposite
#     extreme is POSITIVE -> target +90.0.
SECOND_HARDSTOP_LOGICAL_DEG = {
    "hip_aa": 90.0,
}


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


def calibrate_joint(driver, servo_id, joint_name, joint_type_key, joint_index):
    print(f"\n--- {joint_name} (servo {servo_id}) ---")
    hardstop_logical = HARDSTOP_LOGICAL_DEG[joint_type_key]
    if hardstop_logical is None:
        print(f"  SKIPPED {joint_name}: hardstop logical target not yet confirmed for '{joint_type_key}'.")
        return None

    motor_dir = params.MOTOR_DIRS[joint_index]
    second_hardstop_logical = SECOND_HARDSTOP_LOGICAL_DEG.get(joint_type_key)

    driver.sync_write_torque(servo_id, False)
    hardstop_raw = record_pose(driver, servo_id, "its mechanical hardstop")
    if second_hardstop_logical is not None:
        pose2_label, pose2_logical = "second hardstop", second_hardstop_logical
        pose2_raw = record_pose(driver, servo_id, "its second mechanical hardstop")
    else:
        pose2_label, pose2_logical = "zero pose", 0.0
        pose2_raw = record_pose(driver, servo_id, "leg fully straight (foot straight down, fully extended)")

    if hardstop_raw is None or pose2_raw is None:
        print(f"  SKIPPED {joint_name}: missing a reading, can't solve calibration.")
        return None

    result = solve_offset(hardstop_raw, hardstop_logical, pose2_raw, pose2_logical, motor_dir)
    if result is None:
        print(f"  SKIPPED {joint_name}: hardstop and {pose2_label} read almost the same raw position "
              f"(< {MIN_POSE_SEPARATION_DEG:.0f}deg apart) -- these must be physically distinct poses.")
        return None

    offset_hardstop, offset_pose2 = result
    disagreement = abs(offset_hardstop - offset_pose2)
    offset = (offset_hardstop + offset_pose2) / 2.0
    flag = "" if disagreement < 5.0 else "  <- unexpected, double check posing or MOTOR_DIRS"
    print(f"  Solved: calib_offset={offset:.2f} (known motor_dir={motor_dir}; "
          f"from hardstop={offset_hardstop:.2f}, from {pose2_label}={offset_pose2:.2f}, "
          f"disagreement={disagreement:.2f}deg){flag}")
    return {"calib_offset": round(offset, 2)}


def main():
    driver = homing.FeetechQBi(port=params.SERIAL_PORT, baud=params.BAUD_RATE, servo_ids=SERVO_IDS)
    driver.open()
    try:
        missing = [sid for sid in SERVO_IDS if driver.ping(sid) is None]
        if missing:
            print(f"Servo(s) {missing} did not respond. Check wiring/power -- aborting.")
            return 1
        print(f"Found servos {SERVO_IDS} (FL leg).")

        results = []
        for i in range(3):
            results.append(calibrate_joint(driver, SERVO_IDS[i], JOINT_NAMES[i], JOINT_TYPES[i], i))
        for servo_id in SERVO_IDS:
            driver.sync_write_torque(servo_id, False)

        print("\n\n=== Summary (FL leg only) ===")
        print(f"{'joint':>10} {'servo':>6} {'motor_dir (known)':>18} {'calib_offset':>13}")
        for i in range(3):
            r = results[i]
            if r is None:
                print(f"{JOINT_NAMES[i]:>10} {SERVO_IDS[i]:>6}  -- not solved, keeping existing value --")
            else:
                print(f"{JOINT_NAMES[i]:>10} {SERVO_IDS[i]:>6} {params.MOTOR_DIRS[i]:>18} {r['calib_offset']:>13.2f}")

        # Merge into the full 12-element list -- only indices 0-2 (FL) change,
        # 3-11 (the other 3 legs, not touched by this run) pass through as-is.
        # MOTOR_DIRS is passed through UNCHANGED -- this script never solves
        # or writes it, only calib_offset.
        new_offsets = list(params.CALIB_OFFSETS)
        for i in range(3):
            if results[i] is not None:
                new_offsets[i] = results[i]["calib_offset"]

        print("\nProposed qbi_robot_parameters.py update (FL leg indices 0-2 only, 3-11 unchanged; "
              "MOTOR_DIRS is not modified by this script):")
        print(f"  CALIB_OFFSETS = {new_offsets}")

        answer = input("\nWrite CALIB_OFFSETS to qbi_robot_parameters.py? [y/N] ").strip().lower()
        if answer != "y":
            print("Not writing. Nothing changed.")
            return 0

        path = homing.write_calibration(new_offsets, list(params.MOTOR_DIRS))
        print(f"Updated {path}.")
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        for servo_id in SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
