#!/usr/bin/env python3
"""Give ONE new servo its ID and the bus baud, centre it, lock its EEPROM.

    python3 -m qbi.factory.servo_id --joint fl_hip_aa     # ID looked up in params
    python3 -m qbi.factory.servo_id --new-id 11

Run with exactly ONE servo on the bus, before its horn bracket goes on:
factory-fresh servos share ID 1, so two at once are ambiguous (refused).
The sweep turns it through its whole range, so it must be loose.

1. Scan at the bus baud (params.BAUD_RATE) AND the factory 1 Mbaud a new
   STS3215 ships at. Exactly one servo across both, or it stops.
2. A servo at 1M is moved off it BLIND: unlock, final ID, bus baud, with no
   reply checks, because replies at 1M over the PHAT are unreliable (a missed
   check ping once reported a failed ID write that had worked). The baud is
   written to the new AND the old ID, so the servo lands on the bus baud even
   if the ID write was lost. Everything is then checked at the bus baud.
3. At the bus baud: unlock, write ID and Baud_Rate (always: a value written
   while the EEPROM was locked lives only until power-off), check it answers.
4. Sweep it through its firmware position range and ask whether the motion
   was smooth. A bad motor is cheap to catch now, before the horn and lock.
5. Torque on at position 2048 (centre) and hold while you attach the horn.
6. Lock the EEPROM (default). To redo the servo later, unlock it first:
   `python3 -m qbi.factory.servo_registers --ids N --set Lock=0`.

Writes go through the runstop gate like every other bus owner: start the
qbi-runstop daemon, or set QBI_NO_RUNSTOP=1 for bench work.
"""

import argparse
import sys
import time

from qbi import params
from qbi.hardware.feetech import FeetechQBi, table
from qbi.hardware.feetech.port_handler import PortHandler

FACTORY_BAUD = 1_000_000
SCAN_IDS = range(0, 50)     # factory default (1) and the robot's 11-43
# A ping at 1M can miss, so the factory scan runs this many passes.
FACTORY_SCAN_PASSES = 2
# The first reads on a freshly reopened port can miss, so the scan at the
# bus baud after the move retries.
REFIND_TRIES, REFIND_GAP_S = 5, 0.1
EEPROM_WRITE_S = 0.05       # let each EEPROM write land before the next


def open_bus(port, baud):
    """FeetechQBi opened at `baud`. At 1M over the PHAT (a half-duplex link
    that echoes), the release margin moves into 1M's narrow window."""
    driver = FeetechQBi(port=port, baud=baud)
    if baud == FACTORY_BAUD and driver.port.direction.echoes:
        driver.port.TIMED_RELEASE_MARGIN_US = PortHandler.MARGIN_AT_1M_US
    driver.open()
    return driver


def scan_at(port, baud, passes=1, tries=1):
    """Servo IDs answering at `baud`: the union of `passes` scans, retried up
    to `tries` times while nothing answers. Opens and closes its own port."""
    driver = open_bus(port, baud)
    try:
        for attempt in range(tries):
            found = set()
            for _ in range(passes):
                found.update(driver.scan(id_range=SCAN_IDS))
            if found:
                return sorted(found)
            if attempt + 1 < tries:
                time.sleep(REFIND_GAP_S)
        return []
    finally:
        driver.close()


def move_off_factory_baud(port, current_id, new_id, bus_baud):
    """Unlock, final ID, bus baud, written at 1M with NO reply checks.
    Everything is verified at the bus baud afterwards."""
    driver = open_bus(port, FACTORY_BAUD)
    try:
        driver.set_eeprom_lock(current_id, False)
        time.sleep(EEPROM_WRITE_S)
        if current_id != new_id:
            driver.write_reg(current_id, "ID", new_id)
            time.sleep(EEPROM_WRITE_S)
        code = table.STS_SMS_SERIES_BAUDRATE_TABLE[bus_baud]
        # New ID first: if the ID write took, that is the servo's address
        # now. The old ID covers the case where it did not.
        for target in dict.fromkeys((new_id, current_id)):
            driver.write_reg(target, "Baud_Rate", code)
            time.sleep(EEPROM_WRITE_S)
    finally:
        driver.close()


def sweep_check(driver, servo_id, speed):
    """Sweep the servo through its firmware position range and ask whether
    the motion was smooth. True to go on, False to abort."""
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


def find_the_servo(args, new_id):
    """The one servo's ID at the bus baud, moving it off 1M first if that is
    where it is. None (after explaining) if there isn't exactly one."""
    bus = args.baud
    at_bus = scan_at(args.port, bus)
    at_factory = ([] if bus == FACTORY_BAUD else
                  scan_at(args.port, FACTORY_BAUD, passes=FACTORY_SCAN_PASSES))
    print(f"Scanned the bus: {at_bus or 'none'} at {bus} baud, "
          f"{at_factory or 'none'} at {FACTORY_BAUD} baud.")

    if not at_bus and not at_factory:
        print("No servos found at either baud. Check wiring and power.")
        return None
    if len(at_bus) + len(at_factory) > 1:
        print("Found MORE than one servo. This script must run with exactly ONE servo "
              "connected -- disconnect the others and retry.")
        return None
    if at_bus:
        return at_bus[0]

    current_id = at_factory[0]
    print(f"Servo {current_id} is at the factory {FACTORY_BAUD} baud. Writing ID {new_id} "
          f"and {bus} baud blind (replies at 1M are unreliable), then checking at {bus}...")
    move_off_factory_baud(args.port, current_id, new_id, bus)
    found = scan_at(args.port, bus, tries=REFIND_TRIES)
    if len(found) != 1:
        print(f"FAILED: after the move, {found or 'nothing'} answers at {bus} baud. "
              "Power-cycle the servo and run this again: it scans both bauds, so it "
              "picks up wherever the servo ended up.")
        return None
    print(f"Servo now answers at {bus} baud as ID {found[0]}.")
    return found[0]


def build_parser():
    parser = argparse.ArgumentParser(
        description="Assign one new servo its ID and the bus baud, centre it, "
                    "lock its EEPROM. Exactly one servo on the bus.")
    parser.add_argument("--port", default=params.SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=params.BAUD_RATE,
                        help="The robot's bus baud; the servo ends up at it. A servo still at "
                             f"the factory {FACTORY_BAUD} is found and moved automatically.")
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--joint", choices=params.JOINT_NAMES,
                        help="target joint name, its ID looked up in qbi.params")
    target.add_argument("--new-id", type=int, help="target ID directly, instead of --joint")
    parser.add_argument("--lock", dest="lock", action="store_true", default=True)
    parser.add_argument("--no-lock", dest="lock", action="store_false",
                        help="skip locking the EEPROM at the end")
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)

    new_id = resolve_new_id(args)
    if new_id is None:
        return 1
    bauds = table.STS_SMS_SERIES_BAUDRATE_TABLE
    if args.baud not in bauds:
        print(f"--baud {args.baud} is not a baud the STS3215 supports: {sorted(bauds)}")
        return 1

    driver = None
    resolved_id = None
    try:
        current_id = find_the_servo(args, new_id)
        if current_id is None:
            return 1
        driver = open_bus(args.port, args.baud)

        # ID and Baud_Rate are EEPROM: written while Lock is 1 they take
        # effect live (so the ping below passes) but revert at the next
        # power-up. Unlock first, unconditionally, and write both even when
        # they already read right.
        driver.set_eeprom_lock(current_id, False)
        time.sleep(EEPROM_WRITE_S)

        if current_id != new_id:
            print(f"Writing new ID: {current_id} -> {new_id}")
        else:
            print(f"Servo is at the target ID {new_id}; writing it again so it persists.")
        driver.write_reg(current_id, "ID", new_id)
        time.sleep(0.1)
        if driver.ping(new_id) is None:
            print(f"FAILED: servo did not respond at the new ID {new_id} after the write. "
                  "Do not proceed -- it may still only be reachable at the old ID.")
            return 1
        if current_id != new_id and driver.ping(current_id) is not None:
            print(f"WARNING: something still responds at the OLD id {current_id} -- "
                  "check there isn't a second servo on the bus.")
        print(f"Confirmed: servo responds at ID {new_id}.")
        resolved_id = new_id

        driver.write_reg(resolved_id, "Baud_Rate", bauds[args.baud])
        time.sleep(EEPROM_WRITE_S)
        print(f"Baud_Rate set to {args.baud} (code {bauds[args.baud]}).")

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
                  f"python3 -m qbi.factory.servo_registers --ids {resolved_id} --set Lock=0")
        else:
            print("Skipping EEPROM lock (--no-lock).")

        print(f"\nServo {resolved_id} setup complete.")
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        if driver is not None:
            if resolved_id is not None:
                try:
                    driver.sync_write_torque(resolved_id, False)
                except Exception:   # don't hide the real error behind this one
                    pass
            driver.close()


if __name__ == "__main__":
    sys.exit(main())
