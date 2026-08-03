#!/usr/bin/env python3
"""Watch the battery and warn (or cut torque) when it gets low.

    python3 -m qbi_monitor.run_battery_monitor
    python3 -m qbi_monitor.run_battery_monitor --relax-below 6.6

There is no dedicated battery sense line on QBi yet, so this reads the
supply voltage that servo ID 11 reports and treats it as a pack proxy. That
is what the servos actually see, which is the number that matters for
brownouts -- but it sags under load, so a dip during a hard trot is not
necessarily a flat battery.

The 2S LiPo running this robot is nominally 7.4V:
    8.4V full   7.4V nominal   6.8V get off the floor   6.0V damage
"""

import argparse
import signal
import sys
import time

from qbi_hardware.servo_driver import ServoDriver
from qbi_hardware import qbi_robot_parameters as params

FULL_V = 8.4
NOMINAL_V = 7.4
LOW_V = 6.8
CRITICAL_V = 6.4


def percent_remaining(voltage):
    """Rough state of charge for a 2S LiPo. Linear between empty and full,
    which is wrong in detail but fine for a 'go plug it in' warning."""
    span = FULL_V - CRITICAL_V
    return max(0.0, min(100.0, (voltage - CRITICAL_V) / span * 100.0))


def bar(fraction, width=28):
    filled = int(round(fraction * width))
    return "#" * filled + "-" * (width - filled)


def build_parser():
    p = argparse.ArgumentParser(
        description="Monitor QBi's battery voltage via the servo bus.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--interval", type=float, default=2.0, metavar="SEC",
                   help="seconds between reads (default 2)")
    p.add_argument("--warn-below", type=float, default=LOW_V, metavar="V",
                   help=f"print a warning below this (default {LOW_V})")
    p.add_argument("--relax-below", type=float, default=None, metavar="V",
                   help="torque off all servos below this voltage "
                        "(off by default -- the robot will sit down hard)")
    p.add_argument("--samples", type=int, default=3, metavar="N",
                   help="consecutive low reads before acting (default 3), so "
                        "a momentary sag under load doesn't trigger it")
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--once", action="store_true", help="read once and exit")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)

    driver = ServoDriver(port=args.port, verbose=False)
    try:
        driver.open()
    except Exception as exc:
        print(f"Could not open the servo bus on {args.port}: {exc}")
        return 1

    stop = {"now": False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("now", True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__("now", True))

    low_streak = 0
    print(f"Battery monitor (warn <{args.warn_below}V"
          + (f", relax <{args.relax_below}V" if args.relax_below else "")
          + "). Ctrl+C to stop.\n")

    try:
        while not stop["now"]:
            voltage = driver.battery_voltage()
            if voltage is None:
                print("  no response from servo -- is the bus powered?")
                low_streak = 0
            else:
                pct = percent_remaining(voltage)
                status = _status(voltage, args.warn_below)
                print(f"  {voltage:5.2f}V  [{bar(pct / 100.0)}] {pct:5.1f}%  {status}")

                threshold = args.relax_below or args.warn_below
                low_streak = low_streak + 1 if voltage < threshold else 0

                if args.relax_below and voltage < args.relax_below \
                        and low_streak >= args.samples:
                    print(f"\n!! {voltage:.2f}V under {args.relax_below}V "
                          f"on {low_streak} reads -- torque OFF")
                    print("!! the robot will drop; catch it or expect a thud")
                    driver.relax()
                    return 2

            if args.once:
                break
            time.sleep(args.interval)
    finally:
        # Never relax on the way out -- an unattended monitor exiting should
        # not drop a robot that is standing.
        driver.close(relax=False)
    return 0


def _status(voltage, warn_below):
    if voltage < CRITICAL_V:
        return "CRITICAL - stop now"
    if voltage < warn_below:
        return "LOW - recharge soon"
    if voltage < NOMINAL_V:
        return "ok"
    return "good"


if __name__ == "__main__":
    sys.exit(main())
