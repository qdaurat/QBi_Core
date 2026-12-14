#!/usr/bin/env python3
"""Read the battery voltage off the servo bus.

    python3 -m qbi.monitor.check_battery              # one reading, then exit
    python3 -m qbi.monitor.check_battery --all        # per-servo voltages
    python3 -m qbi.monitor.check_battery --watch      # keep polling
    python3 -m qbi.monitor.check_battery --test-audio # check the speaker

Exit codes, so it is scriptable:
    0  good / ok
    1  low  (<= 20%)
    2  critical (<= 10%)
    3  no reading -- bus or power problem

This reads the supply voltage the servos report: what the actuators see,
but it sags under load, so take a reading with the robot at rest. Never
relaxes the servos on exit: a battery check must not drop a standing robot.
"""

import argparse
import sys
import time

from qbi import params
from qbi.monitor.battery import (
    BatteryLevel, CRITICAL_PERCENT, LOW_PERCENT, bar, describe,
    percent_from_voltage, voltage_from_percent)

EXIT_OK, EXIT_LOW, EXIT_CRITICAL, EXIT_NO_READING = 0, 1, 2, 3


def build_parser():
    p = argparse.ArgumentParser(
        description="Read QBi's battery voltage via the servo bus.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--watch", action="store_true",
                   help="poll continuously instead of reading once")
    p.add_argument("--interval", type=float, default=5.0, metavar="SEC",
                   help="seconds between reads when watching (default 5)")
    p.add_argument("--all", action="store_true",
                   help="read every servo, not just the first")
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--quiet", action="store_true",
                   help="print just the voltage")
    p.add_argument("--test-audio", action="store_true",
                   help="play the battery alerts through the speaker and exit")
    p.add_argument("--volume", type=int, default=None, metavar="PCT",
                   help="set speaker volume before playing (0-100). Omitted, "
                        "the system volume is left untouched")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)

    if args.test_audio:
        return _test_audio(args.volume)

    from qbi.hardware.servo_driver import ServoDriver
    driver = ServoDriver(port=args.port, verbose=False)
    try:
        driver.open()
    except Exception as exc:
        print(f"Could not open the servo bus on {args.port}: {exc}")
        print("Is the robot powered, and nothing else holding the bus?")
        return EXIT_NO_READING

    try:
        if args.watch:
            return _watch(driver, args)
        return _once(driver, args)
    finally:
        driver.close(relax=False)


def _once(driver, args):
    if args.all:
        return _report_all(driver, args)

    voltage = driver.battery_voltage()
    if voltage is None:
        print("No response from the servo bus.")
        return EXIT_NO_READING

    _print_reading(voltage, args.quiet)
    return exit_code(percent_from_voltage(voltage))


def _report_all(driver, args):
    """Every servo's voltage. They share a rail, so a spread across servos
    points at wiring resistance rather than the pack."""
    states = driver.read_all_states()
    voltages = [(i, s.voltage) for i, s in enumerate(states) if s is not None]

    if not voltages:
        print("No servos responded.")
        return EXIT_NO_READING

    print(f"{'joint':<12} {'volts':>7}  {'temp':>6}  status")
    print("-" * 46)
    for index, voltage in voltages:
        state = states[index]
        faults = ", ".join(state.faults) or "ok"
        print(f"{driver.joint_names[index]:<12} {voltage:7.2f}  "
              f"{state.temperature:5d}C  {faults}")

    values = [v for _, v in voltages]
    spread = max(values) - min(values)
    print()
    _print_reading(min(values), args.quiet)
    if spread > 0.3:
        print(f"\n  NOTE: {spread:.2f}V spread across servos -- they share a "
              f"rail, so that points at wiring resistance, not the pack.")
    if len(voltages) < len(states):
        missing = [driver.joint_names[i] for i, s in enumerate(states) if s is None]
        print(f"  WARNING: no reply from {', '.join(missing)}")

    return exit_code(percent_from_voltage(min(values)))


def _watch(driver, args):
    print(f"Polling every {args.interval:g}s. Ctrl+C to stop.\n")
    code = EXIT_OK
    try:
        while True:
            voltage = driver.battery_voltage()
            if voltage is None:
                print("  no response from the servo bus")
                code = EXIT_NO_READING
            else:
                _print_reading(voltage, args.quiet, prefix="  ")
                code = exit_code(percent_from_voltage(voltage))
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print()
    return code


def level_for(voltage):
    """The BatteryLevel a single reading falls in (no confirmation)."""
    percent = percent_from_voltage(voltage)
    if percent <= CRITICAL_PERCENT:
        return BatteryLevel.CRITICAL
    if percent <= LOW_PERCENT:
        return BatteryLevel.LOW
    return BatteryLevel.GOOD if voltage >= 7.4 else BatteryLevel.OK


def _print_reading(voltage, quiet, prefix=""):
    if quiet:
        print(f"{voltage:.2f}")
        return
    percent = percent_from_voltage(voltage)
    print(f"{prefix}{voltage:5.2f} V  [{bar(percent)}] {percent:5.1f}%   "
          f"{describe(level_for(voltage))}")


def exit_code(percent):
    if percent <= CRITICAL_PERCENT:
        return EXIT_CRITICAL
    if percent <= LOW_PERCENT:
        return EXIT_LOW
    return EXIT_OK


def _test_audio(volume=None):
    """Play the battery alerts to confirm the speaker works. `volume` is a
    percentage to set first; None leaves the system volume as it is."""
    from qbi.monitor.voice import Voice, missing_lines

    voice = Voice()
    print(f"\nthresholds: low <= {LOW_PERCENT:.0f}% "
          f"({voltage_from_percent(LOW_PERCENT):.2f}V), "
          f"critical <= {CRITICAL_PERCENT:.0f}% "
          f"({voltage_from_percent(CRITICAL_PERCENT):.2f}V)")

    absent = missing_lines()
    if absent:
        print(f"\nmissing audio for: {', '.join(absent)}")
        print("drop a .wav or .mp3 named for each line into sounds/voice/")

    if not voice.available:
        print("\nNo speaker available -- alerts would print instead.")
        return 1

    # Volume is system-wide (it also sets the bark's), so only when asked.
    if volume is not None:
        voice.set_volume(volume)
        print(f"\nvolume set to {volume}%, playing alerts...")
    else:
        print("\nplaying alerts at the current volume...")
    for line in ("battery_low", "battery_critical"):
        voice.say_and_wait(line)
        time.sleep(0.3)
    return 0


if __name__ == "__main__":
    sys.exit(main())
