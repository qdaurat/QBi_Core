#!/usr/bin/env python3
"""Factory setup, stage 1: assign a final ID and center-zero ONE servo,
before its horn bracket is attached.

Run this with exactly ONE servo connected to the bus -- factory-fresh
servos typically share the same default ID, so more than one connected at
once makes the initial scan ambiguous (the script refuses to proceed if it
finds more than one).

Procedure:
  1. Confirm exactly one servo responds on the bus.
  2. Write its ID (and Baud_Rate, if it doesn't already match the robot's
     bus config) to its final value -- see qbi_hardware/qbi_robot_parameters.py
     for the ID <-> joint mapping.
  3. Sweep it through its full firmware position range (its own reported
     Min/Max_Position_Limit -- factory-fresh, that's the full 0-4095) and
     ask you to confirm the motion was smooth (no crunchy/grinding noise,
     and it visibly swept the full range) before going any further -- a
     motor problem is far cheaper to catch here than after the horn
     bracket is attached and the EEPROM is locked.
  4. Torque-enable, command position 2048 (center), hold.
  5. You attach the horn bracket now, oriented per the robot's build
     reference, while the servo holds center under torque.
  6. Lock the EEPROM (default on) -- ID/baud/zero are now fixed. If this
     servo ever needs to be redone, unlock it first:
     `python3 -m Feetech.cli unlock <id>` (from qbi_hardware/qbi_hardware/).

Run directly, either by joint name (recommended -- looks up the ID from
qbi_robot_parameters.py so you can't typo the number):

    python3 src/qbi_factory_setup/feetech_id_and_zero_set.py --joint fl_hip_aa

or by raw ID:

    python3 src/qbi_factory_setup/feetech_id_and_zero_set.py --new-id 11
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qbi_hardware" / "qbi_hardware"))
from Feetech import FeetechQBi, table  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402


def sweep_check(driver, servo_id, speed):
    """Sweep the servo through its full firmware position range and ask the
    user to confirm the motion was smooth, before committing to centering,
    bracket install, and EEPROM lock. Returns True to proceed, False to abort."""
    lo, hi = driver.get_position_limits(servo_id)
    if lo is None or hi is None:
        lo, hi = 0, 4095
        print("  Could not read firmware position limits -- using the full 0-4095 range.")

    print(f"\nSweeping servo {servo_id} through its full range ({lo} -> {hi}) to check for smooth motion...")
    driver.sync_write_positions([servo_id], [lo], speed=speed)
    time.sleep(2.0)
    driver.sync_write_positions([servo_id], [hi], speed=speed)
    time.sleep(2.0)

    answer = input("Was the motion smooth (no crunchy/grinding noise, and it seemed to sweep "
                    "the full ~360deg)? [y/N] ").strip().lower()
    if answer != "y":
        print("Aborting -- inspect or replace this servo before continuing "
              "(nothing has been locked or bracket-installed yet).")
        return False
    return True


def resolve_new_id(args):
    if args.joint is not None:
        if args.joint not in params.JOINT_NAMES:
            print(f"Unknown joint '{args.joint}'. Valid names: {params.JOINT_NAMES}")
            return None
        return params.SERVO_IDS[params.JOINT_NAMES.index(args.joint)]
    return args.new_id


def main():
    parser = argparse.ArgumentParser(description="Factory setup stage 1: assign ID + center-zero one servo before horn install")
    parser.add_argument("--port", default=params.SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=params.BAUD_RATE, help="Bus baud rate to connect at (should match the robot's bus)")
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--joint", choices=params.JOINT_NAMES, help="Target joint name, looked up in qbi_robot_parameters.py")
    target.add_argument("--new-id", type=int, help="Target ID directly, if not using --joint")
    parser.add_argument("--lock", dest="lock", action="store_true", default=True)
    parser.add_argument("--no-lock", dest="lock", action="store_false", help="Skip locking the EEPROM at the end")
    args = parser.parse_args()

    new_id = resolve_new_id(args)
    if new_id is None:
        return 1

    driver = FeetechQBi(port=args.port, baud=args.baud)
    driver.open()
    resolved_id = None
    try:
        print(f"Scanning bus at {args.baud} baud...")
        # Wide enough to find a servo at either a factory-default ID OR an
        # already-assigned real one (11-43, two-digit leg/joint scheme) --
        # this must cover re-running the script on a servo that's already
        # been through it once, not just fresh-from-the-factory servos.
        found = driver.scan(id_range=range(0, 50))
        if len(found) == 0:
            print("No servos found. Check wiring/power, or the servo may be at a different factory baud rate.")
            return 1
        if len(found) > 1:
            print(f"Found MULTIPLE servos: {found}. This script must run with exactly ONE servo "
                  "connected -- disconnect the others and retry.")
            return 1

        current_id = found[0]
        print(f"Found exactly one servo, current ID {current_id}.")

        # ID and Baud_Rate both live in the servo's EEPROM address range (see
        # table.py) -- if Lock is already 1 (e.g. this servo was locked
        # during a previous setup pass, under an old ID scheme), writes to
        # either register take effect LIVE for the rest of this power
        # session (so the ping check right below can still pass) but are
        # never persisted to flash, and silently revert to their old values
        # on the next power-up. Unlock first, unconditionally, so this
        # can't bite silently regardless of whether the ID actually needs
        # to change.
        driver.set_eeprom_lock(current_id, False)
        time.sleep(0.05)

        if current_id != new_id:
            print(f"Writing new ID: {current_id} -> {new_id}")
            driver.write_reg(current_id, "ID", new_id)
            time.sleep(0.1)
            if driver.ping(new_id) is None:
                print(f"FAILED: servo did not respond at the new ID {new_id} after the write. "
                      "Do not proceed -- it may still only be reachable at the old ID.")
                return 1
            if driver.ping(current_id) is not None:
                print(f"WARNING: something still responds at the OLD id {current_id} -- "
                      "check there isn't a second servo on the bus.")
            print(f"Confirmed: servo now responds at ID {new_id}.")
        else:
            print(f"Servo is already at the target ID {new_id}, skipping ID write.")
        resolved_id = new_id

        current_baud_code = driver.read_reg(resolved_id, "Baud_Rate")
        target_baud_code = table.STS_SMS_SERIES_BAUDRATE_TABLE.get(args.baud)
        if target_baud_code is None:
            print(f"NOTE: {args.baud} isn't in table.py's baud table, skipping Baud_Rate check.")
        elif current_baud_code != target_baud_code:
            print(f"Servo's Baud_Rate register ({current_baud_code}) doesn't match the bus "
                  f"({args.baud} -> code {target_baud_code}). Writing it now.")
            driver.write_reg(resolved_id, "Baud_Rate", target_baud_code)
            print("Baud_Rate updated. We're already talking to it at the right physical baud, "
                  "so no need to reopen our own port.")
        else:
            print(f"Baud_Rate already matches the bus ({args.baud}).")

        if not sweep_check(driver, resolved_id, speed=0):
            return 1

        print(f"\nCentering servo {resolved_id} at position 2048 (torque held)...")
        driver.sync_write_positions([resolved_id], [2048], speed=0)
        time.sleep(1.0)
        state = driver.read_state(resolved_id)
        if state is not None:
            print(f"Servo {resolved_id} now at position {state.position} (target 2048).")
        else:
            print("Could not confirm final position -- check the connection before attaching the horn.")

        input("\nAttach the horn bracket now, oriented per the robot's build reference, "
              "then press Enter to finish...")

        if args.lock:
            driver.set_eeprom_lock(resolved_id, True)
            print(f"EEPROM locked on servo {resolved_id}. To redo this servo later: "
                  f"python3 -m Feetech.cli unlock {resolved_id}")
        else:
            print("Skipping EEPROM lock (--no-lock).")

        print(f"\nServo {resolved_id} setup complete.")
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        if resolved_id is not None:
            driver.sync_write_torque(resolved_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
