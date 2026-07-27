#!/usr/bin/env python3
"""Manual dev tool: jog the FL leg one joint at a time in logical (IK-
convention) degrees, anchored to the calibrated zero pose -- leg fully
extended, foot straight down (ik_solver's own [0,0,0] pose), NOT
leg_common.STANDING_POSE_DEGS's crouched stance.

Sequence:
  1. Read and print each joint's current raw + logical position (no motion).
  2. Move to the zero pose ([0, 0, 0] logical degrees for hip_aa/hip_fe/knee).
  3. Drop into an interactive jog loop: enter '<joint> <delta_deg>' (e.g.
     'hip_fe 5' or 'knee -10') as many times as you like -- each command
     nudges that joint by delta_deg from its CURRENT commanded position
     (not back to zero), clamped to
     qbi_robot_parameters.SAFE_RANGE_DEG_BY_JOINT_TYPE. Torque stays
     enabled between commands so you can inspect each pose against a
     hardstop/expectation. Type 'q'/'quit' or press Ctrl+C to stop, which
     relaxes torque and exits.

Not part of the automated colcon/pytest suite -- opens a real serial port and
physically moves a connected leg. Run it directly:

    python3 src/qbi_hardware/dev_test_scripts/leg_jog.py
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import leg_common as lc  # noqa: E402

ZERO_POSE_DEGS = [0.0, 0.0, 0.0]
JOINT_ARG_NAMES = ["hip_aa", "hip_fe", "knee"]


def print_current_state(driver):
    for i, servo_id in enumerate(lc.SERVO_IDS):
        state = driver.read_state(servo_id)
        if state is None:
            print(f"  {lc.JOINT_NAMES[i]} (servo {servo_id}): no reading")
            continue
        logical_deg = lc.steps_to_deg(i, state.position)
        print(f"  {lc.JOINT_NAMES[i]} (servo {servo_id}): raw_steps={state.position} logical={logical_deg:+.2f}deg")


def move_and_wait(driver, target_degs, args, label):
    print(f"Moving to {label}: {[f'{d:+.1f}' for d in target_degs]} deg ...")
    target_steps = lc.move_joints(driver, target_degs, speed=args.speed, accel=args.accel)
    arrival = lc.wait_all_arrived(driver, target_steps, args.tolerance, args.timeout, poll_interval=0.02)
    for i, servo_id in enumerate(lc.SERVO_IDS):
        a = arrival[servo_id]
        status = "arrived" if a["arrived"] else "TIMED OUT"
        print(f"  {lc.JOINT_NAMES[i]}: {status} (final raw={a['final_position']})")


def jog_loop(driver, args):
    target_degs = list(ZERO_POSE_DEGS)
    print("\nJogging from zero. Enter '<joint> <delta_deg>', e.g. 'hip_fe 5' or 'knee -10'.")
    print(f"Joints: {JOINT_ARG_NAMES}. Type 'q' or 'quit' to stop (or Ctrl+C).\n")
    while True:
        line = input("jog> ").strip()
        if not line:
            continue
        if line.lower() in ("q", "quit", "exit"):
            break

        parts = line.split()
        if len(parts) != 2:
            print("  Expected '<joint> <delta_deg>', e.g. 'hip_fe 5'")
            continue
        joint_name, delta_str = parts
        joint_name = joint_name.lstrip("-")
        if joint_name not in JOINT_ARG_NAMES:
            print(f"  Unknown joint '{joint_name}'. Choose from {JOINT_ARG_NAMES}.")
            continue
        try:
            delta = float(delta_str)
        except ValueError:
            print(f"  Not a number: '{delta_str}'")
            continue

        i = JOINT_ARG_NAMES.index(joint_name)
        lo, hi = lc.params.safe_range_deg(i)
        requested = target_degs[i] + delta
        clamped = max(lo, min(hi, requested))
        if clamped != requested:
            print(f"  WARNING: {joint_name} {requested:+.1f}deg clamped to {clamped:+.1f}deg (safe range {lo}..{hi})")
        target_degs[i] = clamped

        move_and_wait(driver, target_degs, args, f"{joint_name} -> {target_degs[i]:+.1f}deg")


def main():
    parser = argparse.ArgumentParser(description="Jog the FL leg's joints, one at a time, from the calibrated zero pose")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--speed", type=int, default=500, help="Raw speed register value (slow default for jogging)")
    parser.add_argument("--accel", type=int, default=None, help="Raw accel register value")
    parser.add_argument("--tolerance", type=int, default=10, help="Arrival tolerance, raw steps")
    parser.add_argument("--timeout", type=float, default=3.0, help="Seconds to wait for arrival")
    args = parser.parse_args()

    driver = lc.make_driver(port=args.port, baud=args.baud)
    driver.open()
    try:
        found = lc.ping_all(driver)
        missing = [s for s in lc.SERVO_IDS if s not in found]
        if missing:
            print(f"Servo(s) {missing} did not respond to ping. Check wiring/power and try again.")
            return 1
        print(f"Found servos: {found}")

        print("Current position (before any motion):")
        print_current_state(driver)

        move_and_wait(driver, ZERO_POSE_DEGS, args, "zero pose")

        jog_loop(driver, args)
        return 0
    except (KeyboardInterrupt, EOFError):
        print("\nInterrupted.")
        return 1
    finally:
        print("Relaxing servo torque.")
        for servo_id in lc.SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
