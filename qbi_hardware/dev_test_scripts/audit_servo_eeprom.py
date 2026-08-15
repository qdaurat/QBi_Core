#!/usr/bin/env python3
"""Compare every servo's EEPROM config and flag anything not unanimous.

    python3 qbi_hardware/dev_test_scripts/audit_servo_eeprom.py
    python3 qbi_hardware/dev_test_scripts/audit_servo_eeprom.py --all
    python3 qbi_hardware/dev_test_scripts/audit_servo_eeprom.py --fix-phase

Why this matters: qbi_robot_parameters.MOTOR_DIRS is supposed to be the ONE
place a joint's direction is decided. If some servos carry a different
polarity in their own EEPROM (Phase, register 18) then direction is really
decided in two places -- and the split is invisible, because a calibration
run silently folds the difference into CALIB_OFFSETS. Everything looks fine
until a servo is swapped or re-homed, and then one joint runs backwards for
no apparent reason.

The same argument applies to the rest of the EEPROM: Homing_Offset shifts a
servo's zero, the position limits clamp its travel, Operating_Mode changes
what a position command even means. Any of those differing between units is
a config difference masquerading as a mechanical one.

So this reads the whole EEPROM block from every servo and reports, per
register, whether all twelve agree. Values are read live -- nothing here is
assumed from a datasheet.

NOT part of the automated test suite -- needs a real robot.
"""

import argparse
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from qbi_hardware.Feetech import FeetechQBi  # noqa: E402
from qbi_hardware.Feetech.servo_bus import CONTROL_TABLE  # noqa: E402
from qbi_hardware import qbi_robot_parameters as params  # noqa: E402

# Torque_Enable (40) is the first RAM register; everything below it is the
# persistent EEPROM config block.
EEPROM_MAX_ADDR = 40

# Registers whose disagreement actually changes how a joint behaves, as
# opposed to tuning that's legitimately allowed to differ.
BEHAVIOURAL = {
    "Phase",                  # motor polarity/commutation
    "Homing_Offset",          # shifts the servo's zero
    "Min_Position_Limit",
    "Max_Position_Limit",
    "Operating_Mode",         # position vs velocity vs step
    "Angular_Resolution",
    "Baud_Rate",
}


def eeprom_registers():
    """EEPROM register names, in address order."""
    return [name for name, (addr, _) in
            sorted(CONTROL_TABLE.items(), key=lambda kv: kv[1][0])
            if addr < EEPROM_MAX_ADDR and name != "ID"]


def read_all(bus, servo_ids, names):
    """{register: {servo_id: value}} -- None where the read failed."""
    table = {}
    for name in names:
        row = {}
        for servo_id in servo_ids:
            try:
                row[servo_id] = bus.read_reg(servo_id, name)
            except Exception:
                row[servo_id] = None
        table[name] = row
    return table


def majority(values):
    """Most common non-None value, or None if there isn't one."""
    counts = Counter(v for v in values if v is not None)
    return counts.most_common(1)[0][0] if counts else None


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Audit EEPROM config across all servos.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    parser.add_argument("--port", default=params.SERIAL_PORT)
    parser.add_argument("--all", action="store_true",
                        help="show every register, not just the mismatches")
    parser.add_argument("--fix-phase", action="store_true",
                        help="rewrite Phase on outliers to match the majority")
    args = parser.parse_args(argv)

    servo_ids = params.SERVO_IDS
    bus = FeetechQBi(port=args.port, baud=params.BAUD_RATE, servo_ids=servo_ids)
    try:
        bus.open()
    except Exception as exc:
        print(f"Could not open the bus on {args.port}: {exc}")
        return 1

    try:
        missing = [s for s in servo_ids if bus.ping(s) is None]
        if missing:
            print(f"Not responding: {missing} -- aborting, an audit needs "
                  f"every servo.")
            return 1

        names = eeprom_registers()
        print(f"Reading {len(names)} EEPROM registers from "
              f"{len(servo_ids)} servos...\n")
        table = read_all(bus, servo_ids, names)

        mismatches = []
        print(f"{'register':<26} {'common':>8}  status")
        print("-" * 64)
        for name in names:
            row = table[name]
            values = list(row.values())
            common = majority(values)
            odd = {s: v for s, v in row.items() if v != common}
            unreadable = [s for s, v in row.items() if v is None]

            if odd:
                mismatches.append((name, common, odd))
                detail = ", ".join(f"{s}={v}" for s, v in sorted(odd.items()))
                flag = "**" if name in BEHAVIOURAL else "  "
                print(f"{name:<26} {str(common):>8}  {flag} DIFFERS: {detail}")
            elif args.all:
                note = "(unreadable)" if unreadable else "all agree"
                print(f"{name:<26} {str(common):>8}     {note}")

        print("-" * 64)

        phase_row = table.get("Phase", {})
        phase_common = majority(list(phase_row.values()))
        print("\nPhase (register 18) -- motor polarity:")
        for servo_id in servo_ids:
            value = phase_row.get(servo_id)
            mark = "  " if value == phase_common else "<-"
            print(f"   servo {servo_id}: Phase = {value} {mark}")

        if all(v == phase_common for v in phase_row.values()):
            print(f"\n  ALL 12 SERVOS AGREE (Phase = {phase_common}).")
            print("  Polarity is uniform in hardware, so MOTOR_DIRS in")
            print("  qbi_robot_parameters.py is genuinely the only place")
            print("  direction is decided. Nothing to fix.")
        else:
            outliers = {s: v for s, v in phase_row.items() if v != phase_common}
            print(f"\n  MISMATCH: {len(outliers)} servo(s) differ from the "
                  f"majority Phase={phase_common}")
            for servo_id, value in sorted(outliers.items()):
                index = servo_ids.index(servo_id)
                print(f"    servo {servo_id} ({params.JOINT_NAMES[index]}): "
                      f"Phase = {value}")
            print("\n  Direction is currently decided in TWO places. Re-run")
            print("  with --fix-phase to normalise, then RE-HOME the affected")
            print("  legs -- their CALIB_OFFSETS absorbed the difference and")
            print("  will be wrong once the servos agree.")

            if args.fix_phase:
                print(f"\nWriting Phase={phase_common} to the outliers "
                      f"(EEPROM unlock -> write -> relock):")
                for servo_id in sorted(outliers):
                    try:
                        bus.set_eeprom_lock(servo_id, False)
                        bus.write_reg(servo_id, "Phase", phase_common)
                        bus.set_eeprom_lock(servo_id, True)
                        back = bus.read_reg(servo_id, "Phase")
                        mark = "ok  " if back == phase_common else "FAIL"
                        print(f"   {mark}  servo {servo_id}: now {back}")
                    except Exception as exc:
                        print(f"   FAIL  servo {servo_id}: {exc}")
                print("\n  Now re-home the affected legs:")
                print("    python3 qbi_factory_setup/QBi_homing_procedure.py "
                      "--legs <LEG>")

        behavioural = [m for m in mismatches if m[0] in BEHAVIOURAL]
        if behavioural:
            print(f"\n{len(behavioural)} behavioural register(s) differ "
                  f"(marked ** above) -- these change how a joint moves:")
            for name, common, odd in behavioural:
                print(f"    {name}: majority {common}, "
                      f"odd {dict(sorted(odd.items()))}")
        elif not mismatches:
            print("\nEvery EEPROM register is identical across all 12 servos.")
        return 0
    finally:
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
