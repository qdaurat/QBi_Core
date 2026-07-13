#!/usr/bin/env python3
"""Manual hardware tool: find the correct calib_offset/motor_dir for each
joint on THIS specific leg module.

This never commands a servo to move -- it torques all 3 off and only reads
their encoder position while you pose the leg by hand. Zero risk of
re-hitting a mechanical limit, unlike a script-driven sweep.

Procedure: pose the leg so its foot roughly matches each of two reference
foot positions (in mm, relative to the hip -- see leg_common.foot_to_steps),
and record the raw encoder reading at each. The "intended logical angle" at
each pose comes directly from ik_solver.QBiKinematics.solve_leg_ik, NOT from
a hand-asserted convention -- an earlier version of this tool asked you to
type in what angle each pose "should" represent, which silently assumed your
own mental model of joint angles matched the IK solver's sign/zero
convention. It didn't (confirmed: IK gives hip_fe=-42.6deg for a real
"standing, foot straight down" pose, nowhere near a hand-guessed +45deg) --
that mismatch is what sent servo 2 into its hard stop. Anchoring both poses
to real IK output instead removes that whole class of error, since it's
calibrating against the exact same convention foot_to_steps() actually uses.

Run directly:

    python3 src/qbi_hardware/test_manual/find_calibration.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import leg_common as lc  # noqa: E402

# Two foot positions (mm, relative to hip -- x=fore/aft, y=sideways, z=height,
# see leg_common.foot_to_steps), chosen for good angular separation on EVERY
# joint (~20deg hip_aa, ~17deg hip_fe, ~28deg knee) -- varying z alone (as an
# earlier version of this did) leaves hip_aa un-calibratable, since hip_aa is
# mathematically locked to 0deg whenever y=-42 exactly, regardless of z.
REFERENCE_POSES = [
    ("standing (foot ~straight down)", (0, -42, -160)),
    ("crouched and turned out (foot pulled up/back and swung outward)", (0, -85, -110)),
]


def raw_deg(steps):
    """Steps -> degrees relative to the servo's own raw center (2048), with
    NO calib_offset/motor_dir applied -- the uncalibrated ground truth."""
    return (steps - lc.CENTER_STEPS) * (360.0 / 4096.0)


def read_raw(driver):
    states = lc.read_all(driver)
    return {servo_id: states[servo_id].position for servo_id in lc.SERVO_IDS if servo_id in states}


def record_pose(driver, label, foot_xyz):
    ik_degrees = lc.foot_to_logical_degrees(*foot_xyz)
    x, y, z = foot_xyz
    print(f"\nTarget foot position: ({x}, {y}, {z}) mm relative to the hip.")
    print(f"IK expects (for reference, not required to be exact): "
          f"{dict(zip(lc.JOINT_NAMES, (round(d, 1) for d in ik_degrees)))}")
    input(f"Pose the leg approximately at '{label}', then press Enter to record "
          f"(torque is OFF, safe to move by hand)...")
    raw = read_raw(driver)
    for i, servo_id in enumerate(lc.SERVO_IDS):
        if servo_id in raw:
            print(f"  servo {servo_id} ({lc.JOINT_NAMES[i]}): "
                  f"raw_steps={raw[servo_id]}  raw_deg={raw_deg(raw[servo_id]):+.2f}")
        else:
            print(f"  servo {servo_id} ({lc.JOINT_NAMES[i]}): no reading")
    return raw, ik_degrees


MIN_POSE_SEPARATION_DEG = 15.0


def solve_calibration(raw_a, logical_a, raw_b, logical_b):
    """Solve calib_offset/motor_dir from two (raw_steps, IK-computed logical deg) pairs.

    logical = (raw_deg - offset) * dir  must hold at both poses.

    Returns None if the two poses are too close together (in raw degrees) for
    the direction sign to be reliable -- with poses close together, ordinary
    hand-positioning imprecision is enough to flip the sign of dir_estimate,
    which looks exactly like "the servo's polarity changed" even though it
    didn't.
    """
    ra, rb = raw_deg(raw_a), raw_deg(raw_b)
    if abs(ra - rb) < MIN_POSE_SEPARATION_DEG:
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
        print("All 3 servos torque OFF -- the leg is limp and safe to move by hand.")

        pose_a_raw, pose_a_logical = record_pose(driver, *REFERENCE_POSES[0])
        pose_b_raw, pose_b_logical = record_pose(driver, *REFERENCE_POSES[1])

        print(f"\n{'joint':>10} {'servo':>6} {'motor_dir':>10} {'calib_offset':>13} {'dir check':>10}")
        for i, servo_id in enumerate(lc.SERVO_IDS):
            if servo_id not in pose_a_raw or servo_id not in pose_b_raw:
                print(f"{lc.JOINT_NAMES[i]:>10} {servo_id:>6}  -- missing a reading, skipped --")
                continue
            result = solve_calibration(
                pose_a_raw[servo_id], pose_a_logical[i],
                pose_b_raw[servo_id], pose_b_logical[i],
            )
            if result is None:
                print(f"{lc.JOINT_NAMES[i]:>10} {servo_id:>6}  -- poses too close together "
                      f"(<{MIN_POSE_SEPARATION_DEG:.0f} raw deg apart), direction sign would be "
                      f"unreliable -- pose the leg further apart between the two positions --")
                continue
            motor_dir, offset, dir_estimate = result
            flag = "" if abs(abs(dir_estimate) - 1.0) < 0.15 else "  <- unexpected, double check posing"
            print(f"{lc.JOINT_NAMES[i]:>10} {servo_id:>6} {motor_dir:>10} {offset:>13.2f} {dir_estimate:>10.2f}{flag}")

        print("\nFor comparison, leg_common.py currently has:")
        for name, motor_dir, offset in zip(lc.JOINT_NAMES, lc.MOTOR_DIRS, lc.CALIB_OFFSETS):
            print(f"  {name}: motor_dir={motor_dir} calib_offset={offset}")
        print("\nIf the solved values above disagree with these, update CALIB_OFFSETS/MOTOR_DIRS")
        print("in leg_common.py (and hardware_node.py, once confirmed) to the solved values.")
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
