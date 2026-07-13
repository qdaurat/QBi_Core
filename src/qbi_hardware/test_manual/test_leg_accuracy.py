#!/usr/bin/env python3
"""Manual hardware test: does the FL leg (servos 1-3) go where it's told?

Three parts, in order:
  1. Reference-pose check -- move to the IK solver's own documented "stand"
     pose and pause for a visual/protractor check.
  2. Foot-position grid sweep -- move through a small grid of foot targets,
     pausing at each for you to physically measure actual foot position
     (ruler/calipers, or a paper grid taped under the foot) against the
     commanded target, and log the encoder's own reported position too.
  3. Repeatability -- approach one target from a few different starting
     poses and check the spread in final resting position.

Not part of the automated colcon/pytest suite -- opens a real serial port
and physically moves a connected leg. Run it directly:

    python3 src/qbi_hardware/test_manual/test_leg_accuracy.py
"""

import argparse
import csv
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import leg_common as lc  # noqa: E402


def prompt_measurement(prompt):
    raw = input(prompt).strip()
    if not raw:
        return None
    try:
        parts = [float(p) for p in raw.replace(",", " ").split()]
        if len(parts) != 2:
            raise ValueError
        return tuple(parts)
    except ValueError:
        print("  Couldn't parse that as 'x z' or 'x,z' -- skipping this point.")
        return None


def move_and_settle(driver, x, y, z, speed, tolerance, timeout, poll_interval, settle_time):
    target_steps = lc.move_foot(driver, x, y, z, speed=speed)
    arrival = lc.wait_all_arrived(driver, target_steps, tolerance, timeout, poll_interval)
    time.sleep(settle_time)
    return target_steps, arrival


def print_setup_instructions(args):
    print("\n=== Coordinate system & measuring setup ===")
    print("Foot position (x, y, z) is relative to the HIP JOINT: x = fore/aft,")
    print("z = vertical (negative = down/away from hip), y = sideways.")
    print(f"y is held FIXED at {args.y}mm for the whole grid sweep + repeatability")
    print("check below -- the leg will stay in ONE vertical plane the entire time")
    print("and will NOT move side-to-side. That's expected, not a bug: at")
    print("y = -42mm (= the hip link length L1), the hip-roll joint (servo 1)")
    print("computes to exactly 0deg for any x/z, so only hip-pitch (servo 2) and")
    print("knee (servo 3) move. This test intentionally only covers that plane;")
    print("it does not validate hip-roll/servo 1 accuracy.")
    print()
    print("Measuring: rather than measuring absolute distance from the hip joint")
    print("(hard without precise fixturing), measure DISPLACEMENT from a marked")
    print("reference point. The first move below (the reference pose) is that")
    print("origin -- mark where the foot touches down (tape/paper on the table)")
    print("and label it (0, 0). At every later point this script prints the")
    print("commanded displacement (dx, dz) in mm from that mark; measure the")
    print("same with a ruler and enter it the same way.")
    print("dx: watch which way the foot moves going from the first to the second")
    print("grid point and call that 'positive dx' -- direction depends on how")
    print("this leg happens to be mounted on your bench, not a fixed compass")
    print("direction. dz: positive = foot rose (closer to hip), negative = foot")
    print("dropped (further from hip).")


def reference_pose_check(driver, args):
    print("\n=== 1. Reference pose check ===")
    print(f"Moving to the reference/origin pose: foot at (0, {args.y}, -150).")
    print("Expect: hip roll neutral, knee bent backward.\n")
    move_and_settle(driver, 0, args.y, -150, args.speed, args.tolerance, args.timeout, args.poll_interval, 0.5)
    input("Mark the foot's contact point now (tape/paper) as your (0, 0) origin,\n"
          "then check the leg with a square/protractor. Press Enter to continue...")


def grid_sweep(driver, args, writer):
    print("\n=== 2. Foot-position grid sweep ===")
    print("At each point, enter the MEASURED displacement (dx dz) in mm from the")
    print("origin you marked above. Press Enter to skip a point.\n")

    ref_x, ref_z = 0, -150
    for z in args.z_values:
        for x in args.x_values:
            y = args.y
            target_steps, arrival = move_and_settle(
                driver, x, y, z, args.speed, args.tolerance, args.timeout, args.poll_interval, args.settle,
            )
            encoder_deg = {
                servo_id: lc.steps_to_deg(i, arrival[servo_id]["final_position"])
                for i, servo_id in enumerate(lc.SERVO_IDS)
                if arrival[servo_id]["final_position"] is not None
            }
            cmd_dx, cmd_dz = x - ref_x, z - ref_z
            print(f"Commanded foot ({x}, {y}, {z}) -- displacement from origin dx={cmd_dx:+.0f} dz={cmd_dz:+.0f} -- "
                  f"arrived {[arrival[s]['arrived'] for s in lc.SERVO_IDS]}")
            measured = prompt_measurement("  Measured displacement (dx dz) from origin: ")
            row = {
                "cmd_x": x, "cmd_y": y, "cmd_z": z,
                "cmd_dx": cmd_dx, "cmd_dz": cmd_dz,
                "measured_dx": measured[0] if measured else "",
                "measured_dz": measured[1] if measured else "",
            }
            for i, servo_id in enumerate(lc.SERVO_IDS):
                row[f"servo{servo_id}_arrived"] = arrival[servo_id]["arrived"]
                row[f"servo{servo_id}_encoder_deg"] = round(encoder_deg.get(servo_id, float("nan")), 2)
            writer.writerow(row)


def repeatability_check(driver, args, writer):
    print("\n=== 3. Repeatability ===")
    print("Approaching one target foot position from a few different starting poses.")
    print("Measure displacement (dx dz) from the same origin mark as before.\n")
    ref_x, ref_z = 0, -150
    target = (0, args.y, -140)
    approaches = [
        ("from stand", (0, args.y, -150)),
        ("from crouch", (0, args.y, -115)),
        ("from splayed", (30, args.y, -140)),
    ]
    cmd_dx, cmd_dz = target[0] - ref_x, target[2] - ref_z
    for label, start in approaches:
        move_and_settle(driver, *start, args.speed, args.tolerance, args.timeout, args.poll_interval, args.settle)
        target_steps, arrival = move_and_settle(
            driver, *target, args.speed, args.tolerance, args.timeout, args.poll_interval, args.settle,
        )
        print(f"Approached {target} {label} -- displacement from origin dx={cmd_dx:+.0f} dz={cmd_dz:+.0f} "
              f"-- steps {target_steps}")
        measured = prompt_measurement(f"  Measured displacement (dx dz) from origin, {label}: ")
        writer.writerow({
            "cmd_x": target[0], "cmd_y": target[1], "cmd_z": target[2],
            "cmd_dx": cmd_dx, "cmd_dz": cmd_dz,
            "measured_dx": measured[0] if measured else "",
            "measured_dz": measured[1] if measured else "",
            "note": label,
        })


def main():
    parser = argparse.ArgumentParser(description="FL leg accuracy bench test")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--speed", type=int, default=800, help="Goal_Velocity, raw units")
    parser.add_argument("--y", type=float, default=-42, help="Fixed sideways foot offset, mm")
    parser.add_argument("--x-values", type=float, nargs="+", default=[-40, 0, 40])
    parser.add_argument("--z-values", type=float, nargs="+", default=[-160, -135, -110])
    parser.add_argument("--tolerance", type=int, default=10, help="Arrival tolerance, steps")
    parser.add_argument("--timeout", type=float, default=3.0)
    parser.add_argument("--poll-interval", type=float, default=0.02)
    parser.add_argument("--settle", type=float, default=1.0, help="Seconds to let the leg settle before measuring")
    parser.add_argument("--csv", default="leg_accuracy_results.csv")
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

        print_setup_instructions(args)

        csv_path = Path(args.csv)
        with csv_path.open("w", newline="") as f:
            fieldnames = ["cmd_x", "cmd_y", "cmd_z", "cmd_dx", "cmd_dz", "measured_dx", "measured_dz", "note"]
            for servo_id in lc.SERVO_IDS:
                fieldnames += [f"servo{servo_id}_arrived", f"servo{servo_id}_encoder_deg"]
            writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
            writer.writeheader()

            reference_pose_check(driver, args)
            grid_sweep(driver, args, writer)
            repeatability_check(driver, args, writer)

        print(f"\nResults written to {csv_path.resolve()}")
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        print("Relaxing servo torque.")
        for servo_id in lc.SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
