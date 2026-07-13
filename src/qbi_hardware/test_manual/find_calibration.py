#!/usr/bin/env python3
"""Manual hardware tool: find the correct calib_offset/motor_dir for each
joint on THIS specific leg module.

This never commands a servo to move -- it torques all 3 off and only reads
their encoder position while you pose the leg by hand. Zero risk of
re-hitting a mechanical limit, unlike a script-driven sweep.

Procedure: pose the leg at two clearly different, known configurations
(the standing pose, and a second reference pose you choose and tell it the
logical angle for) and record the raw encoder reading at each. Given the
raw steps at both poses and what logical angle each pose is supposed to
represent, this solves for the calib_offset/motor_dir that make that true,
and prints them next to leg_common.py's current (possibly wrong, borrowed
from the assembled robot) values for comparison.

Run directly:

    python3 src/qbi_hardware/test_manual/find_calibration.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import leg_common as lc  # noqa: E402


def raw_deg(steps):
    """Steps -> degrees relative to the servo's own raw center (2048), with
    NO calib_offset/motor_dir applied -- the uncalibrated ground truth."""
    return (steps - lc.CENTER_STEPS) * (360.0 / 4096.0)


def read_raw(driver):
    states = lc.read_all(driver)
    return {servo_id: states[servo_id].position for servo_id in lc.SERVO_IDS if servo_id in states}


def record_pose(driver, label):
    input(f"\nPose the leg at '{label}', then press Enter to record "
          f"(torque is OFF, safe to move by hand)...")
    raw = read_raw(driver)
    for i, servo_id in enumerate(lc.SERVO_IDS):
        if servo_id in raw:
            print(f"  servo {servo_id} ({lc.JOINT_NAMES[i]}): "
                  f"raw_steps={raw[servo_id]}  raw_deg={raw_deg(raw[servo_id]):+.2f}")
        else:
            print(f"  servo {servo_id} ({lc.JOINT_NAMES[i]}): no reading")
    return raw


def solve_calibration(raw_a, logical_a, raw_b, logical_b):
    """Solve calib_offset/motor_dir from two (raw_steps, intended logical deg) pairs.

    logical = (raw_deg - offset) * dir  must hold at both poses.
    """
    ra, rb = raw_deg(raw_a), raw_deg(raw_b)
    if ra == rb:
        return None
    dir_estimate = (logical_a - logical_b) / (ra - rb)
    motor_dir = 1 if dir_estimate > 0 else -1
    offset = ra - logical_a * motor_dir
    return motor_dir, offset, dir_estimate


def main():
    driver = lc.make_driver()
    driver.open()
    try:
        found = lc.ping_all(driver)
        missing = [s for s in lc.SERVO_IDS if s not in found]
        if missing:
            print(f"Servo(s) {missing} did not respond to ping. Check wiring/power and try again.")
            return 1
        print(f"Found servos: {found}")

        for servo_id in lc.SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        print("All 3 servos torque OFF -- the leg is limp and safe to move by hand.\n")

        standing_labels = dict(zip(lc.JOINT_NAMES, lc.STANDING_POSE_DEGS))
        print(f"We'll record two poses. First: the intended standing pose {standing_labels}.")
        print("Second: any other clearly different, easy-to-repeat pose you choose")
        print("(e.g. leg fully extended/straight) -- you'll tell it the logical angle after.")

        standing_raw = record_pose(driver, "standing")
        second_raw = record_pose(driver, "second reference pose (e.g. fully extended)")

        print("\nWhat logical degree does the SECOND pose represent for each joint?")
        print("(0 typically means 'straight/neutral' -- use your own convention consistently)")
        second_logical = []
        for i, servo_id in enumerate(lc.SERVO_IDS):
            raw = input(f"  {lc.JOINT_NAMES[i]} (servo {servo_id}) logical degrees at second pose [0]: ").strip()
            second_logical.append(float(raw) if raw else 0.0)

        print(f"\n{'joint':>10} {'servo':>6} {'motor_dir':>10} {'calib_offset':>13} {'dir check':>10}")
        for i, servo_id in enumerate(lc.SERVO_IDS):
            if servo_id not in standing_raw or servo_id not in second_raw:
                print(f"{lc.JOINT_NAMES[i]:>10} {servo_id:>6}  -- missing a reading, skipped --")
                continue
            result = solve_calibration(
                standing_raw[servo_id], lc.STANDING_POSE_DEGS[i],
                second_raw[servo_id], second_logical[i],
            )
            if result is None:
                print(f"{lc.JOINT_NAMES[i]:>10} {servo_id:>6}  -- both poses read the same raw position, "
                      f"can't solve (move the leg further apart between poses) --")
                continue
            motor_dir, offset, dir_estimate = result
            flag = "" if abs(abs(dir_estimate) - 1.0) < 0.15 else "  <- unexpected, double check inputs"
            print(f"{lc.JOINT_NAMES[i]:>10} {servo_id:>6} {motor_dir:>10} {offset:>13.2f} {dir_estimate:>10.2f}{flag}")

        print("\nFor comparison, leg_common.py currently has:")
        for name, motor_dir, offset in zip(lc.JOINT_NAMES, lc.MOTOR_DIRS, lc.CALIB_OFFSETS):
            print(f"  {name}: motor_dir={motor_dir} calib_offset={offset}")
        print("\nIf the solved values above disagree with these, that's almost certainly why the")
        print("leg moved further than expected -- update CALIB_OFFSETS/MOTOR_DIRS in leg_common.py")
        print("(and hardware_node.py, once confirmed) to the solved values.")
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        for servo_id in lc.SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
