#!/usr/bin/env python3
"""Which servo IDs answer on the bus? Pings 1-50 at one baud.

    python3 -m qbi.factory.scan
    python3 -m qbi.factory.scan --baud 1000000     # a factory-fresh servo

Separates "is the hardware visible on the bus at all" from "is a script's
ID list or calibration wrong": a servo missing here is wiring, power, baud
or ID. It sweeps a range rather than params.SERVO_IDS so that a servo stuck
at some other ID still shows up, and cross-references the result against
params.SERVO_IDS. Only pings and reads; writes nothing.
"""

import argparse
import sys

from qbi import params
from qbi.hardware.feetech import FeetechQBi


def build_parser():
    parser = argparse.ArgumentParser(
        description="Ping servo IDs 1-50 at the bus baud and report which answer.")
    parser.add_argument("--port", default=params.SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=params.BAUD_RATE,
                        help="baud to scan at (default: the robot's bus baud)")
    parser.add_argument("--min-id", type=int, default=1)
    parser.add_argument("--max-id", type=int, default=50)
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)

    driver = FeetechQBi(port=args.port, baud=args.baud)
    driver.open()
    try:
        print(f"Scanning IDs {args.min_id}-{args.max_id} at {args.baud} baud on {args.port}...\n")
        found = []
        for servo_id in range(args.min_id, args.max_id + 1):
            model = driver.ping(servo_id)
            if model is not None:
                found.append(servo_id)
                print(f"  id {servo_id:>3}: FOUND (model {model})")

        expected = set(params.SERVO_IDS)
        found_set = set(found)

        print(f"\n{len(found)} servo(s) responded: {found}")

        if not found:
            print("\nNo servos responded at all. Before suspecting any script's logic, check: "
                  "power to the servos, the serial connection, the baud rate "
                  f"({args.baud} -- try --baud 1000000 for a factory-fresh servo), "
                  "and that nothing else (another process) already has the port open.")
            return 1

        missing = sorted(expected - found_set)
        unexpected = sorted(found_set - expected)
        if missing:
            print(f"\nMISSING (in params.SERVO_IDS but didn't respond): {missing}")
            print("  -- these servos are either unpowered/unwired, or set to an ID outside "
                  f"{args.min_id}-{args.max_id} (widen --min-id/--max-id to check).")
        if unexpected:
            print(f"\nUNEXPECTED (responded but NOT in params.SERVO_IDS): {unexpected}")
            print("  -- likely a servo still at a factory-default or stale ID; "
                  "qbi.factory.servo_id assigns it its real ID.")
        if not missing and not unexpected:
            print("\nExactly matches params.SERVO_IDS -- the bus is fully accounted for.")

        return 0
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 1
    finally:
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
