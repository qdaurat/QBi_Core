#!/usr/bin/env python3
"""Live gamepad readout -- see whether sticks and buttons actually work.

    python3 qbi_dev_tests/test_joystick.py
    python3 qbi_dev_tests/test_joystick.py --raw      # every evdev event
    python3 qbi_dev_tests/test_joystick.py --list     # just show devices

Nothing here touches a servo. It answers three questions in order, so a
failure tells you where to look:

    1. is a gamepad present as an input device at all?
    2. does JoystickHandler recognise it?
    3. do the sticks and buttons produce sane values?

Question 1 is the one that catches the usual Bluetooth trap: a controller
can report "Connected" in bluetoothctl while no /dev/input/eventN exists,
because the HID profile never bound. If nothing is listed here, the problem
is pairing, not this code.
"""

import argparse
import sys
import time
from pathlib import Path

# Absolute import off an explicit sys.path, not a relative one, so this runs
# both as `python3 qbi_dev_tests/test_joystick.py` and by plain path (which
# is how the IDE launches it, and how every other test_*.py here is run).
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

try:
    from evdev import InputDevice, categorize, ecodes, list_devices
    EVDEV = True
except ImportError:
    EVDEV = False

from qbi_behavior.joystick_handler import (  # noqa: E402
    JoystickHandler, looks_like_gamepad)

BAR_WIDTH = 21


def list_input_devices():
    """Every readable input device, with a guess at which is a gamepad."""
    if not EVDEV:
        print("python-evdev not installed:  pip install evdev")
        return []

    found = []
    print(f"{'device':<20} {'name':<34} gamepad?")
    print("-" * 68)
    for path in sorted(list_devices()):
        try:
            dev = InputDevice(path)
        except (OSError, PermissionError) as exc:
            print(f"{path:<20} {'<cannot open: ' + str(exc) + '>':<34}")
            continue
        # Same predicate the handler itself uses -- one implementation, so
        # this can never report a device the handler would reject.
        looks_like = looks_like_gamepad(dev)
        print(f"{path:<20} {dev.name:<34} {'YES' if looks_like else 'no'}")
        if looks_like:
            found.append(dev)
        else:
            dev.close()
    return found


def bar(value):
    """-1..1 as a centred bar, so stick travel is visible at a glance."""
    half = BAR_WIDTH // 2
    position = int(round(value * half))
    cells = ["-"] * BAR_WIDTH
    cells[half] = "|"
    cells[max(0, min(BAR_WIDTH - 1, half + position))] = "#"
    return "".join(cells)


def raw_dump(duration):
    """Every evdev event, unfiltered -- for when the mapping looks wrong."""
    devices = list_input_devices()
    if not devices:
        print("\nNo gamepad found.")
        return 1
    dev = devices[0]
    print(f"\nRaw events from {dev.name}. Move everything. Ctrl+C to stop.\n")
    started = time.monotonic()
    try:
        for event in dev.read_loop():
            if duration and time.monotonic() - started > duration:
                break
            if event.type in (ecodes.EV_ABS, ecodes.EV_KEY):
                print(f"  {categorize(event)}")
    except KeyboardInterrupt:
        pass
    return 0


def live_readout(duration):
    """The normal test: what JoystickHandler actually reports."""
    joystick = JoystickHandler()
    if not joystick.connected:
        print("\nJoystickHandler found no gamepad.")
        print("If a controller IS paired, check that an input device exists:")
        print("    ls /dev/input/event*")
        print("A controller can show 'Connected' in bluetoothctl while the")
        print("HID profile never bound -- then there is nothing to read.")
        return 1

    joystick.start()
    print(f"\nReading '{joystick.device.name}'. Move the sticks and press")
    print("buttons -- values should respond. Ctrl+C to stop.\n")

    started = time.monotonic()
    seen_axes = set()
    seen_buttons = set()
    try:
        while duration is None or time.monotonic() - started < duration:
            snapshot = joystick.snapshot()
            axes = snapshot["axes"]
            pressed = [name for name, down in snapshot["buttons"].items() if down]

            for name, value in axes.items():
                if abs(value) > 0.2:
                    seen_axes.add(name)
            seen_buttons.update(pressed)

            lines = [
                f"  left  X {bar(axes['left_x'])} {axes['left_x']:+.2f}"
                f"    Y {bar(axes['left_y'])} {axes['left_y']:+.2f}",
                f"  right X {bar(axes['right_x'])} {axes['right_x']:+.2f}"
                f"    Y {bar(axes['right_y'])} {axes['right_y']:+.2f}",
                f"  buttons: {' '.join(pressed) if pressed else '(none)':<48}",
            ]
            sys.stdout.write("\r\033[K" + "\n\r\033[K".join(lines))
            sys.stdout.write(f"\033[{len(lines) - 1}A")
            sys.stdout.flush()
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\n" * 4)
        joystick.stop()

    print("Coverage this session:")
    print(f"  axes moved:      {', '.join(sorted(seen_axes)) or 'NONE'}")
    print(f"  buttons pressed: {', '.join(sorted(seen_buttons)) or 'NONE'}")

    expected = {"left_x", "left_y", "right_x", "right_y"}
    missing = expected - seen_axes
    if missing:
        print(f"\n  Never saw movement on: {', '.join(sorted(missing))}")
        print("  Either you didn't move them, or the axis mapping is off --")
        print("  re-run with --raw to see the unfiltered evdev codes.")
    else:
        print("\n  All four stick axes responded. The gamepad is good, and")
        print("  qbi_controller_teleop will drive the gait from it.")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Check that a gamepad is connected and readable.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    parser.add_argument("--list", action="store_true",
                        help="list input devices and exit")
    parser.add_argument("--raw", action="store_true",
                        help="dump raw evdev events instead of mapped values")
    parser.add_argument("--duration", type=float, default=None, metavar="SEC")
    args = parser.parse_args(argv)

    if not EVDEV:
        print("python-evdev not installed:  pip install evdev")
        return 1

    print("Input devices:\n")
    devices = list_input_devices()
    for dev in devices:
        dev.close()

    if args.list:
        return 0
    if not devices:
        print("\nNo gamepad among them. It isn't paired, or it paired without")
        print("binding the HID profile -- check: journalctl -u bluetooth -n 20")
        return 1

    return raw_dump(args.duration) if args.raw else live_readout(args.duration)


if __name__ == "__main__":
    sys.exit(main())
