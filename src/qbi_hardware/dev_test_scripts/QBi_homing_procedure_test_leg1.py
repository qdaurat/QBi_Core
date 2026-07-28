#!/usr/bin/env python3
"""Dev/bench version of the homing procedure, scoped to ONLY the FL leg
(servos 11-13) -- for iterating on and validating calibration against the one
physical bench leg, before rolling changes into
qbi_factory_setup/QBi_homing_procedure.py.

Methodology (2 poses per joint, hardstop + verified zero):
  1. Mechanical hardstop -- torque off, you rotate it to its physical limit,
     press Enter to record. Its expected logical value below is a MECHANICAL
     fact (magnitude from the leg's design spec) combined with
     ik_solver.py's own established, verified sign convention for that
     joint -- never an independently hand-guessed number. See
     HARDSTOP_LOGICAL_DEG's comments for the reasoning per joint.
  2. "Leg fully straight" -- foot at (0, -HIP_LINK_MM, -(THIGH_MM+SHIN_MM))
     -- torque off, you extend the leg fully by eye, press Enter to record.
     ik_solver.solve_leg_ik at that exact position computes EXACTLY [0, 0, 0]
     for all three joints, and this is a structural property of the
     law-of-cosines math (true for ANY L1/L2/L3, including after a leg
     redesign changes them -- see ZERO_FOOT_POSITION below, computed from
     qbi_robot_parameters.py rather than hand-typed) -- so it's safe to
     identify this pose by eye, with no IK call needed at runtime.

This intentionally does NOT reuse QBi_homing_procedure.py's calibrate_joint
(that one still uses the old 2-3 IK-anchored-pose method) -- only
write_calibration() (the regex-based qbi_robot_parameters.py updater) and
calibration_solver's solve_calibration/raw_deg are shared, since those two
are methodology-agnostic.

Run directly:

    python3 src/qbi_hardware/dev_test_scripts/QBi_homing_procedure_test_leg1.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "qbi_factory_setup"))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import QBi_homing_procedure as homing  # noqa: E402 (reused only for write_calibration + FeetechQBi)
from calibration_solver import raw_deg, solve_calibration  # noqa: E402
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
#     knee mounting. The 180deg forward-fold hardstop -> target -180.0. If
#     the new mounting really is flipped, that will show up as a positive
#     motor_dir once solved from real data -- not as a change to this
#     target.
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


def calibrate_joint(driver, servo_id, joint_name, joint_type_key):
    print(f"\n--- {joint_name} (servo {servo_id}) ---")
    hardstop_logical = HARDSTOP_LOGICAL_DEG[joint_type_key]
    if hardstop_logical is None:
        print(f"  SKIPPED {joint_name}: hardstop logical target not yet confirmed for '{joint_type_key}'.")
        return None

    driver.sync_write_torque(servo_id, False)
    hardstop_raw = record_pose(driver, servo_id, "its mechanical hardstop")
    zero_raw = record_pose(driver, servo_id, "leg fully straight (foot straight down, fully extended)")

    if hardstop_raw is None or zero_raw is None:
        print(f"  SKIPPED {joint_name}: missing a reading, can't solve calibration.")
        return None

    result = solve_calibration(hardstop_raw, hardstop_logical, zero_raw, 0.0)
    if result is None:
        print(f"  SKIPPED {joint_name}: hardstop and zero poses read the same raw position, "
              f"can't solve (something's wrong -- these must be physically distinct poses).")
        return None

    motor_dir, offset, dir_estimate = result
    flag = "" if abs(abs(dir_estimate) - 1.0) < 0.15 else "  <- unexpected, double check posing"
    print(f"  Solved: motor_dir={motor_dir} calib_offset={offset:.2f} (dir check {dir_estimate:.2f}){flag}")
    return {"motor_dir": motor_dir, "calib_offset": round(offset, 2)}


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
            results.append(calibrate_joint(driver, SERVO_IDS[i], JOINT_NAMES[i], JOINT_TYPES[i]))
        for servo_id in SERVO_IDS:
            driver.sync_write_torque(servo_id, False)

        print("\n\n=== Summary (FL leg only) ===")
        print(f"{'joint':>10} {'servo':>6} {'motor_dir':>10} {'calib_offset':>13}")
        for i in range(3):
            r = results[i]
            if r is None:
                print(f"{JOINT_NAMES[i]:>10} {SERVO_IDS[i]:>6}  -- not solved, keeping existing value --")
            else:
                print(f"{JOINT_NAMES[i]:>10} {SERVO_IDS[i]:>6} {r['motor_dir']:>10} {r['calib_offset']:>13.2f}")

        # Merge into the full 12-element lists -- only indices 0-2 (FL) change,
        # 3-11 (the other 3 legs, not touched by this run) pass through as-is.
        new_offsets = list(params.CALIB_OFFSETS)
        new_dirs = list(params.MOTOR_DIRS)
        for i in range(3):
            if results[i] is not None:
                new_offsets[i] = results[i]["calib_offset"]
                new_dirs[i] = results[i]["motor_dir"]

        print("\nProposed qbi_robot_parameters.py updates (FL leg indices 0-2 only, 3-11 unchanged):")
        print(f"  CALIB_OFFSETS = {new_offsets}")
        print(f"  MOTOR_DIRS = {new_dirs}")

        answer = input("\nWrite CALIB_OFFSETS/MOTOR_DIRS to qbi_robot_parameters.py? [y/N] ").strip().lower()
        if answer != "y":
            print("Not writing. Nothing changed.")
            return 0

        path = homing.write_calibration(new_offsets, new_dirs)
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
