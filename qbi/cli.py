"""QBi's commands: `qbi_bark --hardware` runs `python3 -m qbi.demos.bark --hardware`.

Installed by `pip install --user -e .` (setup.sh does it); `qbi` alone lists
them. Each command starts its module in a fresh interpreter, exactly as
`python3 -m` would (the bark demo loads libcamera before main), so options
and behaviour are the module's own: `qbi_<command> --help`.
"""

import os
import sys
from pathlib import Path

# (command, module, what it is), in the order `qbi` lists them
COMMANDS = [
    ("Demos", None, None),
    ("qbi_bark", "qbi.demos.bark", "find a person, look, walk up, bark"),
    ("qbi_walk", "qbi.demos.walk_keyboard", "walk with the keyboard"),
    ("qbi_poser", "qbi.demos.leg_poser", "pose a leg in the browser (:8083)"),
    ("qbi_eyes", "qbi.eyes.run", "the eyes; with --angry etc. tells the running eyes"),
    ("qbi_eyes_gui", "qbi.demos.eyes_gui", "eye buttons in the browser (:8084)"),
    ("App", None, None),
    ("qbi_app", "qbi.app.server", "serve the iPhone/Mac app (ws :8765); --sim = no robot"),
    ("Calibration", None, None),
    ("qbi_calibrate_leg", "qbi.calibration.leg_calibration", "calibrate one leg's joints"),
    ("qbi_zero", "qbi.calibration.zero_from_pose", "set the zeros from a known pose"),
    ("qbi_jog", "qbi.calibration.jog", "move single joints by hand"),
    ("Diagnostics (read only)", None, None),
    ("qbi_status", "qbi.monitor.servo_status", "live table of all 12 servos"),
    ("qbi_battery", "qbi.monitor.check_battery", "battery voltage"),
    ("qbi_scan", "qbi.factory.scan", "which servo ids answer"),
    ("Building a robot (write servo EEPROM or files)", None, None),
    ("qbi_bus_bringup", "qbi.factory.bus_bringup", "bring up a new PHAT's servo bus"),
    ("qbi_servo_id", "qbi.factory.servo_id", "give a new servo its id"),
    ("qbi_servo_registers", "qbi.factory.servo_registers", "check / set servo EEPROM values"),
    ("qbi_calibrate_camera", "qbi.factory.calibrate_camera", "checkerboard camera calibration"),
]

MODULES = {name: module for name, module, _ in COMMANDS if module}


def usage():
    lines = ["QBi commands (each takes --help):"]
    for name, module, what in COMMANDS:
        if module is None:
            lines.append(f"\n{name}:")
        else:
            lines.append(f"  {name:<22}{what}")
    return "\n".join(lines)


def main(argv=None):
    """`qbi`: list the commands."""
    print(usage())
    return 0


def run(name=None, argv=None):
    """`qbi_<command>`: the installed script's own name says which module."""
    name = Path(sys.argv[0]).name if name is None else name
    argv = sys.argv[1:] if argv is None else list(argv)
    module = MODULES.get(name)
    if module is None:
        print(f"qbi: unknown command '{name}'\n\n{usage()}", file=sys.stderr)
        return 2
    os.execv(sys.executable, [sys.executable, "-m", module, *argv])


if __name__ == "__main__":
    sys.exit(main())
