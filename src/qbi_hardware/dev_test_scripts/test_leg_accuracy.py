#!/usr/bin/env python3
"""Manual hardware test: does the FL leg (servos 11-13) go where it's told?

Commands the foot around a square (default 40x40mm) in the sagittal
(fore-aft x height) plane, 6 points per side, pausing for Enter before each
move so you can measure foot position by hand between points.

y is held fixed the whole time, so the leg stays in one vertical plane and
won't move side-to-side -- at y=-HIP_LINK_MM the hip-roll joint (servo 11)
computes to exactly 0deg for any x/z, so this only exercises hip-pitch
(servo 12) and knee (servo 13).

Not part of the automated colcon/pytest suite -- opens a real serial port
and physically moves a connected leg. Run it directly:

    python3 src/qbi_hardware/test_manual/test_leg_accuracy.py
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import leg_common as lc  # noqa: E402


def square_points(center_x, center_z, side, points_per_side):
    """Ordered (x, z) points tracing a closed square, points_per_side points
    (including both corners) along each of the 4 sides."""
    half = side / 2.0
    corners = [
        (center_x - half, center_z - half),
        (center_x + half, center_z - half),
        (center_x + half, center_z + half),
        (center_x - half, center_z + half),
        (center_x - half, center_z - half),
    ]
    points = [corners[0]]
    for (x0, z0), (x1, z1) in zip(corners, corners[1:]):
        for i in range(1, points_per_side):
            frac = i / (points_per_side - 1)
            points.append((x0 + (x1 - x0) * frac, z0 + (z1 - z0) * frac))
    return points


def main():
    parser = argparse.ArgumentParser(description="FL leg accuracy bench test -- traces a square")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--speed", type=int, default=0, help="Goal_Velocity, raw units")
    parser.add_argument("--y", type=float, default=-lc.params.HIP_LINK_MM,
                         help="Fixed sideways foot offset, mm (default: -HIP_LINK_MM, keeps hip_aa "
                              "at exactly 0deg -- see qbi_robot_parameters.py)")
    parser.add_argument("--center-x", type=float, default=lc.params.STANDING_FOOT_XYZ[0],
                         help="Square center, fore/aft mm (default: qbi_robot_parameters.STANDING_FOOT_XYZ)")
    parser.add_argument("--center-z", type=float, default=lc.params.STANDING_FOOT_XYZ[2],
                         help="Square center, height mm (default: qbi_robot_parameters.STANDING_FOOT_XYZ)")
    parser.add_argument("--side", type=float, default=40, help="Square side length, mm")
    parser.add_argument("--points-per-side", type=int, default=5)
    parser.add_argument("--tolerance", type=int, default=6, help="Arrival tolerance, steps")
    parser.add_argument("--timeout", type=float, default=3.0)
    parser.add_argument("--poll-interval", type=float, default=0.02)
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

        points = square_points(args.center_x, args.center_z, args.side, args.points_per_side)
        print(f"Tracing a {args.side:.0f}x{args.side:.0f}mm square centered at "
              f"({args.center_x:.0f}, {args.center_z:.0f}), {args.points_per_side} points/side "
              f"({len(points)} points total).\n")

        for i, (x, z) in enumerate(points):
            target_steps = lc.move_foot(driver, x, args.y, z, speed=args.speed)
            arrival = lc.wait_all_arrived(driver, target_steps, args.tolerance, args.timeout, args.poll_interval)
            arrived = [arrival[s]["arrived"] for s in lc.SERVO_IDS]
            print(f"[{i + 1}/{len(points)}] foot ({x:.1f}, {args.y}, {z:.1f}) -- arrived {arrived}")
            if i < len(points) - 1:
                input("  Press Enter for next point...")

        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        print("\nRelaxing servo torque.")
        for servo_id in lc.SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
