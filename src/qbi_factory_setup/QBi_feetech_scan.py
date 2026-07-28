#!/usr/bin/env python3
"""Bus-level debugging tool: sweep raw servo IDs and report which ones
actually answer, at the robot's real bus baud rate.

Point of this script: when something's not working, it isolates "is the
hardware even visible on the bus" from "is a higher-level script's ID/
calibration logic wrong" -- if a servo doesn't show up here, the bug is
wiring/power/baud/ID, not qbi_robot_parameters.py or hardware_node.py. If it
DOES show up here but a QBi script can't find it, the bug is in that
script's own ID list, not the hardware.

Sweeps IDs 1-50 (not qbi_robot_parameters.SERVO_IDS -- that would only ever
confirm what's already expected; this instead has to be able to find a
servo that's stuck at some OTHER id) at BAUD_RATE, and prints each hit as it
scans plus a summary at the end, cross-referenced against
qbi_robot_parameters.SERVO_IDS so missing/unexpected IDs are obvious at a
glance.

Run directly:

    python3 src/qbi_factory_setup/QBi_feetech_scan.py
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qbi_hardware" / "qbi_hardware"))
from Feetech import FeetechQBi  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description="Sweep servo IDs 1-50 at the bus baud rate, report which respond")
    parser.add_argument("--port", default=params.SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=params.BAUD_RATE, help="Bus baud rate to scan at (default: the robot's configured baud)")
    parser.add_argument("--min-id", type=int, default=1)
    parser.add_argument("--max-id", type=int, default=50)
    args = parser.parse_args()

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
                  "power to the servos, the USB-serial connection, the baud rate "
                  f"({args.baud} -- try --baud with the servo's factory default if this is a fresh/unconfigured "
                  "servo), and that nothing else (another process) already has the port open.")
            return 1

        missing = sorted(expected - found_set)
        unexpected = sorted(found_set - expected)
        if missing:
            print(f"\nMISSING (in qbi_robot_parameters.SERVO_IDS but didn't respond): {missing}")
            print("  -- these servos are either unpowered/unwired, or set to an ID outside "
                  f"{args.min_id}-{args.max_id} (widen --min-id/--max-id to check).")
        if unexpected:
            print(f"\nUNEXPECTED (responded but NOT in qbi_robot_parameters.SERVO_IDS): {unexpected}")
            print("  -- likely a servo still at a factory-default or stale ID; see "
                  "feetech_id_and_zero_set.py to assign it its real ID.")
        if not missing and not unexpected:
            print("\nExactly matches qbi_robot_parameters.SERVO_IDS -- the bus is fully accounted for.")

        return 0
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 1
    finally:
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
