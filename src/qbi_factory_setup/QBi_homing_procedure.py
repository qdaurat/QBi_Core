#!/usr/bin/env python3
"""Factory setup, stage 2: whole-robot joint calibration, run AFTER all 12
servos have been ID'd and mechanically installed
(feetech_id_and_zero_set.py, stage 1).

For each of the 4 legs and each of its 3 joints:
  1. Record the joint's mechanical hardstop pose (torque off, you manually
     rotate it to its physical limit, press Enter to record the raw
     encoder reading). Never commands the servo to move -- same safe,
     human-guided pattern as test_manual/find_calibration.py.
  2. Record 2 IK-anchored reference poses (the same ones
     find_calibration.py uses), also by hand.
  3. Solve calib_offset/motor_dir from the 2 IK-anchored poses
     (calibration_solver.solve_calibration -- proven, IK-anchored, not a
     hand-asserted angle).
  4. Convert the hardstop's raw reading through that JUST-SOLVED
     calibration to discover what it equals in logical degrees. This is
     deliberately a *discovered* fact, not something you tell the script in
     advance -- we've twice already been burned by hand-asserting what an
     angle means in ik_solver.py's convention, so this script never asks
     you to do that. It prints the discovered value so you can sanity-check
     it against your own physical knowledge of the hardstop.

At the end: prints a full 12-joint summary, and asks for confirmation
before writing the solved CALIB_OFFSETS/MOTOR_DIRS into
qbi_hardware/qbi_robot_parameters.py. It does NOT auto-update
SAFE_RANGE_DEG_BY_JOINT_TYPE -- deciding which side of a range a discovered
hardstop constrains needs a sign judgment call safer left to you than a
heuristic, given this value exists specifically to prevent re-hitting a
hardstop. The discovered hardstop angles are printed clearly so you can set
that yourself.

Run directly (all 12 servos already on the bus):

    python3 src/qbi_factory_setup/QBi_homing_procedure.py
"""

import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qbi_hardware" / "qbi_hardware"))
from Feetech import FeetechQBi  # noqa: E402
from ik_solver import QBiKinematics  # noqa: E402
from calibration_solver import raw_deg, solve_calibration  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

# Same two IK-anchored reference poses find_calibration.py uses -- proven to
# give good angular separation on every joint. Same (x, y, z) works for
# every leg; ik_solver.solve_leg_ik's leg_index handles left/right mirroring.
REFERENCE_POSES = [
    ("standing (foot ~straight down)", (0, -42, -160)),
    ("crouched and turned out (foot pulled up/back and swung outward)", (0, -85, -110)),
]

LEG_LABELS = ["FL", "FR", "RL", "RR"]

_ik = QBiKinematics()


def read_raw(driver, servo_id):
    state = driver.read_state(servo_id)
    return state.position if state is not None else None


def record_pose(driver, servo_id, label):
    input(f"  Pose it at '{label}', then press Enter to record "
          f"(torque is OFF, safe to move by hand)...")
    raw = read_raw(driver, servo_id)
    if raw is None:
        print(f"    WARNING: no reading from servo {servo_id}.")
    else:
        print(f"    raw_steps={raw}  raw_deg={raw_deg(raw):+.2f}")
    return raw


def calibrate_joint(driver, servo_id, joint_name, leg_index, joint_index_in_leg):
    print(f"\n--- {joint_name} (servo {servo_id}) ---")
    driver.sync_write_torque(servo_id, False)

    hardstop_raw = record_pose(driver, servo_id, "its mechanical hardstop")

    pose_raw = []
    pose_logical = []
    for label, foot_xyz in REFERENCE_POSES:
        ik_degrees = _ik.solve_leg_ik(*foot_xyz, leg_index)
        raw = record_pose(driver, servo_id, label)
        pose_raw.append(raw)
        pose_logical.append(ik_degrees[joint_index_in_leg])

    if hardstop_raw is None or None in pose_raw:
        print(f"  SKIPPED {joint_name}: missing a reading, can't solve calibration.")
        return None

    result = solve_calibration(pose_raw[0], pose_logical[0], pose_raw[1], pose_logical[1])
    if result is None:
        print(f"  SKIPPED {joint_name}: reference poses too close together, "
              f"direction sign would be unreliable -- redo with poses further apart.")
        return None

    motor_dir, offset, dir_estimate = result
    hardstop_logical_deg = (raw_deg(hardstop_raw) - offset) * motor_dir
    flag = "" if abs(abs(dir_estimate) - 1.0) < 0.15 else "  <- unexpected, double check posing"
    print(f"  Solved: motor_dir={motor_dir} calib_offset={offset:.2f} (dir check {dir_estimate:.2f}){flag}")
    print(f"  Discovered hardstop angle (logical/IK convention): {hardstop_logical_deg:+.1f}deg -- "
          f"compare this against your own physical knowledge of where this hardstop is.")

    return {"motor_dir": motor_dir, "calib_offset": round(offset, 2), "hardstop_deg": hardstop_logical_deg}


def write_calibration(new_offsets, new_dirs):
    path = Path(__file__).resolve().parent.parent / "qbi_hardware" / "qbi_hardware" / "qbi_robot_parameters.py"
    text = path.read_text()
    text = re.sub(r"CALIB_OFFSETS = \[.*?\]", f"CALIB_OFFSETS = {new_offsets}", text, count=1, flags=re.DOTALL)
    text = re.sub(r"MOTOR_DIRS = \[.*?\]", f"MOTOR_DIRS = {new_dirs}", text, count=1, flags=re.DOTALL)
    path.write_text(text)
    return path


def main():
    driver = FeetechQBi(port=params.SERIAL_PORT, baud=params.BAUD_RATE, servo_ids=params.SERVO_IDS)
    driver.open()
    try:
        missing = [sid for sid in params.SERVO_IDS if driver.ping(sid) is None]
        if missing:
            print(f"Servo(s) {missing} did not respond. Check wiring/power before homing -- aborting.")
            return 1
        print(f"Found all 12 servos.")

        results = [None] * 12
        for leg_index in range(4):
            print(f"\n=== Leg {leg_index} ({LEG_LABELS[leg_index]}) ===")
            leg_servo_ids = params.SERVO_IDS[leg_index * 3:leg_index * 3 + 3]
            for joint_index_in_leg in range(3):
                i = leg_index * 3 + joint_index_in_leg
                results[i] = calibrate_joint(driver, params.SERVO_IDS[i], params.JOINT_NAMES[i],
                                              leg_index, joint_index_in_leg)
            for servo_id in leg_servo_ids:
                driver.sync_write_torque(servo_id, False)

        print("\n\n=== Summary ===")
        print(f"{'joint':>10} {'servo':>6} {'motor_dir':>10} {'calib_offset':>13} {'hardstop_deg':>13}")
        for i in range(12):
            r = results[i]
            if r is None:
                print(f"{params.JOINT_NAMES[i]:>10} {params.SERVO_IDS[i]:>6}  -- not solved, keeping existing value --")
            else:
                print(f"{params.JOINT_NAMES[i]:>10} {params.SERVO_IDS[i]:>6} {r['motor_dir']:>10} "
                      f"{r['calib_offset']:>13.2f} {r['hardstop_deg']:>13.1f}")

        print("\nDiscovered hardstop angles by joint type (use these to set")
        print("SAFE_RANGE_DEG_BY_JOINT_TYPE in qbi_robot_parameters.py by hand -- this script")
        print("won't guess which side of the range each hardstop constrains):")
        for joint_type in params.JOINT_TYPES:
            per_leg = [(LEG_LABELS[i // 3], r["hardstop_deg"]) for i, r in enumerate(results)
                       if r is not None and params.joint_type(i) == joint_type]
            print(f"  {joint_type}: " + ", ".join(f"{leg}={deg:+.1f}deg" for leg, deg in per_leg))

        new_offsets = list(params.CALIB_OFFSETS)
        new_dirs = list(params.MOTOR_DIRS)
        for i, r in enumerate(results):
            if r is not None:
                new_offsets[i] = r["calib_offset"]
                new_dirs[i] = r["motor_dir"]

        print("\nProposed qbi_robot_parameters.py updates:")
        print(f"  CALIB_OFFSETS = {new_offsets}")
        print(f"  MOTOR_DIRS = {new_dirs}")

        answer = input("\nWrite CALIB_OFFSETS/MOTOR_DIRS to qbi_robot_parameters.py? [y/N] ").strip().lower()
        if answer != "y":
            print("Not writing. Nothing changed.")
            return 0

        path = write_calibration(new_offsets, new_dirs)
        print(f"Updated {path}.")
        print("Remember to also review/update SAFE_RANGE_DEG_BY_JOINT_TYPE by hand using the")
        print("discovered hardstop angles printed above.")
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        for servo_id in params.SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
