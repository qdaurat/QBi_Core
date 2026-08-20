#!/usr/bin/env python3
"""Read servo control-table registers and compare them across servos.

    python3 qbi_dev_tests/test_servo_registers.py            # motion registers
    python3 qbi_dev_tests/test_servo_registers.py --audit    # every EEPROM reg
    python3 qbi_dev_tests/test_servo_registers.py --ids 12 13
    python3 qbi_dev_tests/test_servo_registers.py --set Maximum_Acceleration=80

Needs real hardware -- it opens the serial port. Reading is safe at any
time, torque on or off. --set is the only thing that writes, and it always
reads the value back to confirm the servo took it.

MEASURED DEFAULTS on this robot (2026-08-20, identical on all 12 servos) --
this is the restore path, so do not lose it:

    Maximum_Acceleration    50      Minimum_Startup_Force  16
    Maximum_Velocity_Limit  68      CW/CCW_Dead_Zone        1
    Acceleration             0      P / D / I          32/32/0
    Acceleration_Multiplier  1      Protection_Current    500

Maximum_Acceleration=50 is a CEILING on the SRAM Acceleration register, not
a default: writing Acceleration=60 and =150 produced byte-identical motion
because both clamp to 50. Acceleration=0 with Multiplier=1 already lands
there too, which is why sweeping --accel changed nothing.

Two jobs.

1. THE UNIFORMITY AUDIT. MOTOR_DIRS is only the single source of truth for
   joint direction because the servos are polarity-uniform -- all 12 read
   Phase=12 and every EEPROM register matches. `--audit` re-checks that and
   flags any register whose value is not identical on every servo. Run it
   after swapping a servo or tinkering with EEPROM: a servo that disagrees
   moves direction into a second, invisible place, and a homing run would
   silently fold the difference into CALIB_OFFSETS instead of failing.
   (This replaces the deleted audit_servo_eeprom.py that CLAUDE.md points at.)

2. THE MOTION REGISTERS, which is why it was written now. The commanded
   straight-line foot lift bows because the joints cannot track the
   commanded profile, and the fitted limit is ~432 deg/s^2 of ACCELERATION
   -- crossed by the knee's demand at WALK_FREQ 0.30, which is exactly
   where walking stops looking right. The registers below are the ones that
   set that limit and the startup dead time around it.

WHERE EACH LIVES, because it decides how freely you can experiment:
  * addr  0-39  EEPROM. Needs an unlock to write and has limited write
                cycles, so read first and change deliberately.
  * addr 40-79  SRAM. Free to write, no wear, and it resets on power
                cycle -- which makes Acceleration (41) the right knob to
                sweep first.
  * addr 80+    Factory block. Read it to understand the defaults; leave
                it alone unless there is a specific reason.
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from qbi_hardware.feetech import FeetechQBi  # noqa: E402
from qbi_hardware.feetech.table import STS_SMS_SERIES_CONTROL_TABLE as TABLE  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

# The registers that shape how fast a joint responds and how hard it pushes
# to get going. Ordered roughly by how likely each is to be the thing you
# are looking for.
MOTION_REGISTERS = [
    "Acceleration",                 # SRAM. 0 => Acceleration_Multiplier applies
    "Acceleration_Multiplier",      # factory, in force whenever the above is 0
    "Maximum_Acceleration",         # factory ceiling
    "Maximum_Velocity_Limit",       # factory ceiling -- a low value here would
                                    # explain why Goal_Velocity=0 ("unlimited")
                                    # only ever delivered ~45-69 deg/s
    "Minimum_Startup_Force",        # minimum drive; raises stiction breakaway
    "CW_Dead_Zone",                 # position error ignored before driving,
    "CCW_Dead_Zone",                # in steps (1 step = 0.088 deg)
    "P_Coefficient",
    "D_Coefficient",
    "I_Coefficient",
    "Torque_Limit",
    "Max_Torque_Limit",
    "Protective_Torque",
    "Overload_Torque",
    "Operating_Mode",
    "Phase",
]

# Read-only or per-servo-by-design, so an audit must not flag them.
EXPECTED_TO_DIFFER = {"ID", "Model_Number",
                      "Firmware_Major_Version", "Firmware_Minor_Version"}

# How many times to write a register before believing the servo will not
# take it. Writes are not acked on this bus, so the only evidence is the
# readback, and one dropped packet looks identical to a refusal.
WRITE_ATTEMPTS = 4

# Pause between writing a register and reading it back. Writing an
# EEPROM-backed register starts an internal write cycle, and the servo stops
# answering for the few milliseconds it lasts. Without this every readback
# after a factory-block write came back None and the tool reported "0/12 took
# the value" for writes that had in fact all landed.
WRITE_SETTLE_S = 0.02


def is_eeprom(name):
    return TABLE[name][0] < 40


def region(name):
    addr = TABLE[name][0]
    return "EEPROM" if addr < 40 else ("SRAM" if addr < 80 else "factory")


def audit_registers():
    """Every EEPROM register, plus the factory motion block."""
    names = [n for n in TABLE if is_eeprom(n) and n not in EXPECTED_TO_DIFFER]
    names.sort(key=lambda n: TABLE[n][0])
    extra = ["Maximum_Velocity_Limit", "Maximum_Acceleration",
             "Acceleration_Multiplier"]
    return names + [n for n in extra if n not in names]


def read_table(bus, servo_ids, names):
    """{register: {servo_id: value}}, None where the read failed."""
    out = {}
    for name in names:
        out[name] = {sid: bus.read_reg(sid, name) for sid in servo_ids}
    return out


def report(values, servo_ids, names, joint_of):
    width = max(len(n) for n in names) + 1
    head = " " * (width + 10) + "".join(f"{sid:>6}" for sid in servo_ids)
    print("\n" + head)
    print(" " * (width + 10) + "".join(
        f"{joint_of.get(sid, '')[:5]:>6}" for sid in servo_ids))
    print("-" * len(head))

    differing, unread = [], []
    for name in names:
        row = values[name]
        seen = [v for v in row.values() if v is not None]
        if not seen:
            unread.append(name)
        cells = "".join(f"{'--' if row[s] is None else row[s]:>6}"
                        for s in servo_ids)
        same = len(set(seen)) <= 1
        if not same:
            differing.append(name)
        mark = "  " if same else " *"
        print(f"{name:<{width}}{region(name):>9}{mark}{cells}")

    print("-" * len(head))
    if unread:
        print(f"\n  !! no servo answered for: {', '.join(unread)}")
    if differing:
        print(f"\n  * {len(differing)} register(s) DIFFER between servos:")
        for name in differing:
            vals = {s: values[name][s] for s in servo_ids}
            print(f"      {name} ({region(name)}): {vals}")
        print("\n    For EEPROM registers that is worth chasing down -- the "
              "\n    whole reason MOTOR_DIRS can be the single source of truth "
              "\n    for joint direction is that the servos are uniform.")
    else:
        print("\n  every register identical across all servos.")
    return differing


def check_tuned(bus_values, servo_ids, joint_of):
    """Compare the robot against params.SERVO_TUNED_REGISTERS.

    These are the registers this robot deliberately runs away from factory,
    and they live in the servos' own EEPROM rather than in the repo. A
    replacement servo therefore arrives at the FACTORY value and nothing
    else notices -- so this is the check that catches it.
    """
    tuned = getattr(params, "SERVO_TUNED_REGISTERS", {})
    covered = {n: v for n, v in tuned.items() if n in bus_values}
    if not covered:
        return True

    print("\n  vs params.SERVO_TUNED_REGISTERS")
    print("  " + "-" * 62)
    all_good = True
    for name, (wanted, factory) in covered.items():
        row = bus_values[name]
        off = {s: v for s, v in row.items() if v != wanted}
        if not off:
            print(f"    OK    {name} = {wanted} on all {len(servo_ids)} "
                  f"(factory was {factory})")
            continue
        all_good = False
        print(f"    DRIFT {name}: want {wanted}, factory {factory}")
        for sid, val in off.items():
            hint = "  <- factory value, looks like a fresh servo" \
                   if val == factory else ""
            print(f"            {sid} ({joint_of.get(sid, '?')}) = {val}{hint}")
    if not all_good:
        print(f"\n    Fix with:  python3 qbi_dev_tests/test_servo_registers.py "
              f"--set \\\n                 "
              + " ".join(f"{n}={w}" for n, (w, _) in covered.items()))
    return all_good


def apply_writes(bus, servo_ids, assignments, joint_of):
    """Write registers and VERIFY each by reading it back.

    Verification is not optional here. Servos on this bus are not configured
    to ack a WRITE, so an unaccepted write is silent -- and a factory-block
    register may well refuse one. Reading back is the only way to know
    whether anything actually changed.
    """
    ok, refused, failed, unverified = [], [], [], []
    for name, value in assignments:
        for sid in servo_ids:
            before = bus.read_reg(sid, name)
            # Unlock for anything outside plain SRAM. Harmless where it is
            # not needed -- Lock itself is a cheap SRAM write.
            needs_unlock = TABLE[name][0] < 40 or TABLE[name][0] >= 80

            # RETRY, because a dropped write here is SILENT: these servos are
            # not configured to ack a WRITE, so the packet is fired and
            # forgotten. A single pass once left 3 of 12 servos behind on
            # Maximum_Velocity_Limit, which is worse than not writing at all
            # -- it makes the legs behave differently from each other while
            # every readout still looks plausible.
            after, tries = before, 0
            for tries in range(1, WRITE_ATTEMPTS + 1):
                if needs_unlock:
                    bus.set_eeprom_lock(sid, False)
                try:
                    bus.write_reg(sid, name, value)
                finally:
                    if needs_unlock:
                        bus.set_eeprom_lock(sid, True)
                # Let any EEPROM write cycle finish before asking a question
                # the servo cannot answer mid-write.
                time.sleep(WRITE_SETTLE_S)
                after = bus.read_reg(sid, name)
                if after == value:
                    break

            label = f"{name}@{sid} ({joint_of.get(sid, '?')})"
            if after == value:
                ok.append((label, before, after, tries))
            elif after is None:
                # The servo did not answer. That says nothing about whether
                # the write landed -- do NOT call it a refusal or a clamp.
                unverified.append((label, before, value))
            elif after == before:
                refused.append((label, before, value))
            else:
                failed.append((label, before, value, after))

    print("\n  write results")
    print("  " + "-" * 62)
    for label, before, after, tries in ok:
        retry = "" if tries == 1 else f"   (took {tries} attempts)"
        print(f"    OK       {label}: {before} -> {after}{retry}")
    for label, before, want in refused:
        print(f"    REFUSED  {label}: still {before}, wanted {want}")
    for label, before, want, got in failed:
        print(f"    CLAMPED  {label}: {before} -> {got}, wanted {want}")
    for label, before, want in unverified:
        print(f"    UNKNOWN  {label}: no answer on readback, wanted {want}")

    total = len(ok) + len(refused) + len(failed) + len(unverified)
    print(f"\n    {len(ok)}/{total} confirmed.")

    if unverified:
        print(f"\n    UNKNOWN means the servo did not answer the readback, "
              f"NOT that the\n    write failed -- it may well have landed. "
              f"Re-run the plain read\n    (no --set) once the bus is quiet "
              f"to see the real state.")
    if refused or failed:
        print("    !! THE ROBOT IS NOW NON-UNIFORM. Re-run this exact command "
              "until it\n       reports all of them, or restore the ones that "
              "did change --\n       legs with different limits move "
              "differently, and every\n       readout still looks plausible "
              "while they do.")
    if refused:
        print("\n    A refused write can be a dropped packet (retried "
              f"{WRITE_ATTEMPTS}x above),\n    a read-only register on this "
              "firmware, or a value another limit\n    clamps. Nothing was "
              "damaged.")
    if failed:
        print("\n    A value that landed somewhere else means it was CLAMPED "
              "-- the\n    servo has a ceiling you have just found.")

    # Whatever happened above, finish by reading the registers back cleanly.
    # The per-write readback races the servo's own write cycle; this one does
    # not, so it is the authoritative answer to "what is on the robot now".
    time.sleep(0.1)
    print("\n  final state (re-read after settling):")
    final = {}
    for name, value in assignments:
        row = {sid: bus.read_reg(sid, name) for sid in servo_ids}
        final[name] = row
        got = sorted({v for v in row.values() if v is not None})
        missing = [s for s, v in row.items() if v is None]
        if got == [value] and not missing:
            print(f"    {name}: {value} on all {len(servo_ids)} servos")
        else:
            print(f"    {name}: {row}")
            if missing:
                print(f"      (no answer from {missing} -- re-run the plain "
                      f"read to check)")
    return not (refused or failed or unverified)


def parse_assignments(items):
    out = []
    for item in items:
        if "=" not in item:
            raise ValueError(f"expected NAME=VALUE, got {item!r}")
        name, _, raw = item.partition("=")
        name = name.strip()
        if name not in TABLE:
            raise ValueError(f"unknown register {name!r}")
        out.append((name, int(raw)))
    return out


def main(argv=None):
    p = argparse.ArgumentParser(
        description="Read and compare servo control-table registers.")
    p.add_argument("--ids", type=int, nargs="+", default=None,
                   help="servo IDs to read (default: all of params.SERVO_IDS)")
    p.add_argument("--audit", action="store_true",
                   help="read every EEPROM register, not just the motion ones")
    p.add_argument("--regs", nargs="+", default=None, metavar="NAME",
                   help="explicit register names instead of a preset")
    p.add_argument("--set", nargs="+", default=None, metavar="NAME=VALUE",
                   help="write registers, then read each back to confirm the "
                        "servo actually took it. Prints a restore command "
                        "first. Raise limits in STEPS, not straight to max: "
                        "higher acceleration means higher current spikes into "
                        "Protection_Current and a 2S pack that already sags "
                        "under load")
    p.add_argument("--yes", action="store_true",
                   help="skip the confirmation prompt for --set")
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--baud", type=int, default=params.BAUD_RATE)
    args = p.parse_args(argv)

    assignments = None
    if args.set:
        try:
            assignments = parse_assignments(args.set)
        except ValueError as exc:
            print(exc)
            return 2

    servo_ids = args.ids if args.ids else list(params.SERVO_IDS)
    joint_of = dict(zip(params.SERVO_IDS, params.JOINT_NAMES))

    if assignments:
        names = [n for n, _ in assignments]
    elif args.regs:
        unknown = [n for n in args.regs if n not in TABLE]
        if unknown:
            print(f"unknown register(s): {', '.join(unknown)}")
            print(f"known: {', '.join(sorted(TABLE))}")
            return 2
        names = args.regs
    elif args.audit:
        names = audit_registers()
    else:
        names = MOTION_REGISTERS

    bus = FeetechQBi(port=args.port, baud=args.baud, servo_ids=servo_ids)
    try:
        bus.open()
    except Exception as exc:
        print(f"Could not open the servo bus on {args.port}: {exc}")
        return 1
    try:
        values = read_table(bus, servo_ids, names)
        report(values, servo_ids, names, joint_of)

        if assignments:
            # Build the restore line from what is on the servos RIGHT NOW,
            # before anything is written -- so it always undoes exactly this
            # change, whatever state the robot was in.
            #
            # But if a register is ALREADY at the requested value, that line
            # would read "restore to the thing you are setting", which is a
            # useless no-op and actively misleading -- it looks like a way
            # back when it is not. Say so instead, and drop the write.
            restore, already = [], []
            for name, value in list(assignments):
                current = sorted({v for v in values[name].values()
                                  if v is not None})
                if current == [value]:
                    already.append(name)
                    assignments = [(n, v) for n, v in assignments if n != name]
                elif len(current) == 1:
                    restore.append(f"{name}={current[0]}")

            for name in already:
                print(f"\n  {name} is ALREADY {dict(parse_assignments(args.set))[name]} "
                      f"on every servo -- nothing to write.")
            if already:
                print("    (the factory default is in this script's docstring "
                      "if you need\n     the way back -- it is NOT recoverable "
                      "from the servos once changed)")
            if not assignments:
                return 0

            print("\n  ABOUT TO WRITE:")
            for name, value in assignments:
                print(f"    {name} ({region(name)}) -> {value} "
                      f"on servo(s) {servo_ids}")
            if restore:
                print("\n  Restore with:")
                print(f"    python3 qbi_dev_tests/test_servo_registers.py "
                      f"--set {' '.join(restore)}"
                      + (f" --ids {' '.join(map(str, servo_ids))}"
                         if args.ids else ""))
            if any(TABLE[n][0] < 40 for n, _ in assignments):
                print("\n  NOTE at least one target is EEPROM -- limited "
                      "write cycles.")
            if not args.yes:
                try:
                    if input("\n  Type 'yes' to write: ").strip() != "yes":
                        print("  aborted, nothing written.")
                        return 0
                except (EOFError, KeyboardInterrupt):
                    print("\n  aborted, nothing written.")
                    return 0
            apply_writes(bus, servo_ids, assignments, joint_of)
    finally:
        bus.close()

    check_tuned(bus_values=values, servo_ids=servo_ids, joint_of=joint_of)

    accel = values.get("Acceleration", {})
    mult = values.get("Acceleration_Multiplier", {})
    if accel and any(v == 0 for v in accel.values() if v is not None):
        print("\n  NOTE Acceleration is 0 on at least one servo, so "
              "Acceleration_Multiplier\n       is what is actually in force "
              f"there: {sorted(set(v for v in mult.values() if v is not None))}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
