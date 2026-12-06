#!/usr/bin/env python3
"""Manual hardware test: sweep one servo between its position extremes.

Not part of the automated test suite -- this opens a real serial
port and physically moves a connected servo. Run it directly once the
servo is wired up:

    python3 qbi_dev_tests/sweep_servo.py
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from qbi_hardware.feetech import FeetechQBi  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402


def sweep(driver, servo_id, low, high, speed, hold_seconds, cycles):
    for cycle in range(cycles):
        for target in (low, high):
            print(f"[cycle {cycle + 1}/{cycles}] servo {servo_id} -> {target} steps")
            driver.sync_write_positions([servo_id], [target], speed=speed)
            time.sleep(hold_seconds)


def main():
    parser = argparse.ArgumentParser(description="Sweep one servo between its position limits")
    parser.add_argument("--port", default=params.SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=params.BAUD_RATE)
    parser.add_argument("--id", type=int, default=11, help="Servo ID to move (11=fl_hip_aa; see qbi_robot_parameters.SERVO_IDS)")
    parser.add_argument("--min", type=int, default=0, dest="low", help="Low extreme, in raw steps (0-4095)")
    parser.add_argument("--max", type=int, default=4095, dest="high", help="High extreme, in raw steps (0-4095)")
    parser.add_argument("--speed", type=int, default=0, help="Raw speed register value")
    parser.add_argument("--hold", type=float, default=7.0, help="Seconds to wait at each extreme")
    parser.add_argument("--cycles", type=int, default=3, help="Number of low<->high round trips")
    args = parser.parse_args()

    driver = FeetechQBi(port=args.port, baud=args.baud, servo_ids=[args.id])
    driver.open()
    try:
        if driver.ping(args.id) is None:
            print(f"Servo {args.id} did not respond to ping. Check wiring/power and try again.")
            return 1

        print(f"Servo {args.id} found. Sweeping between {args.low} and {args.high} steps.")
        sweep(driver, args.id, args.low, args.high, args.speed, args.hold, args.cycles)
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        print("Relaxing servo torque.")
        driver.sync_write_torque(args.id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
