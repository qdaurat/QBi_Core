"""Manual servo diagnostics: relax / lock / unlock / pid / scan /
state / limits / mode / phase.

Battery reads live in qbi_monitor.qbi_check_battery instead -- it uses the
calibration-aware ServoDriver and the real low/critical thresholds.

Run directly:

    python3 -m qbi_hardware.feetech.cli <subcommand>
"""

import argparse
import sys
import time

from .protocol_packet_handler import BROADCAST_ID
from .servo_bus import FeetechQBi
import qbi_robot_parameters as params

_OPERATING_MODES = {0: "position", 1: "wheel/velocity", 2: "PWM open-loop", 3: "step"}


def _cli_relax(driver, args):
    driver.sync_write_torque(BROADCAST_ID, False)
    print("Torque disabled! All servos are now relaxed.")


def _cli_lock(driver, args, locked):
    driver.set_eeprom_lock(BROADCAST_ID, locked)
    state = "Locked" if locked else "Unlocked"
    print(f"EEPROM {state}.")


def _cli_pid(driver, args):
    p, d, i = driver.get_pid_gains(args.id)
    if p is None:
        print(f"Could not read PID gains from servo {args.id}. Check cables.")
        return
    print(f"Servo {args.id} current PID: P={p} D={d} I={i}")
    if args.p is None and args.d is None and args.i is None:
        return
    driver.set_pid_gains(args.id, p=args.p, d=args.d, i=args.i)
    new_p, new_d, new_i = driver.get_pid_gains(args.id)
    print(f"Servo {args.id} updated PID: P={new_p} D={new_d} I={new_i}")


def _cli_limits(driver, args):
    lo, hi = driver.get_position_limits(args.id)
    if lo is None or hi is None:
        print(f"Could not read position limits from servo {args.id}. Check cables.")
        return
    lo_deg = (lo - 2048) * (360.0 / 4096.0)
    hi_deg = (hi - 2048) * (360.0 / 4096.0)
    print(f"Servo {args.id} firmware soft limits: {lo}-{hi} steps ({lo_deg:.1f} to {hi_deg:.1f} deg, "
          f"raw/uncalibrated -- centered on this servo's own zero point, not a logical joint angle).")
    print("Note: this is the firmware soft limit only. It does not account for mechanical "
          "hard-stops from the leg's linkage -- those have to be found empirically.")


def _cli_mode(driver, args):
    mode = driver.read_reg(args.id, "Operating_Mode")
    if mode is None:
        print(f"Could not read operating mode from servo {args.id}. Check cables.")
        return
    name = _OPERATING_MODES.get(mode, "unknown")
    print(f"Servo {args.id} operating mode: {mode} ({name})")
    if mode != 0:
        print("Goal_Position writes are only obeyed in mode 0 (position) -- this servo will "
              "ignore position commands entirely until its mode is set back to 0.")


def _cli_phase(driver, args):
    phase = driver.read_reg(args.id, "Phase")
    if phase is None:
        print(f"Could not read Phase from servo {args.id}. Check cables.")
        return
    print(f"Servo {args.id} Phase register (addr 18): {phase}")
    print("This is a firmware-level direction/behavior setting, distinct from any "
          "calib_offset/motor_dir in software. If this value ever differs between "
          "power cycles, that's a genuine hardware polarity change -- lock the EEPROM "
          "(the 'lock' subcommand) once confirmed correct to prevent it from being "
          "rewritten.")


def _cli_scan(driver, args):
    found = driver.scan()
    if not found:
        print("No servos found.")
        return
    for servo_id in found:
        print(f"Found servo id {servo_id}")


def _cli_state(driver, args):
    state = driver.read_state(args.id)
    if state is None:
        print(f"Could not read state from servo {args.id}.")
        return
    print(state)


def main():
    parser = argparse.ArgumentParser(prog="feetech_cli", description="QBi servo bus diagnostics")
    parser.add_argument("--port", default=params.SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=params.BAUD_RATE)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("relax", help="Disable torque on all servos")
    sub.add_parser("lock", help="Lock EEPROM on all servos")
    sub.add_parser("unlock", help="Unlock EEPROM on all servos")
    sub.add_parser("scan", help="Scan the bus for servo IDs")

    pid_parser = sub.add_parser("pid", help="Read/write position PID gains for one servo")
    pid_parser.add_argument("id", type=int)
    pid_parser.add_argument("--p", type=int, default=None)
    pid_parser.add_argument("--d", type=int, default=None)
    pid_parser.add_argument("--i", type=int, default=None)

    state_parser = sub.add_parser("state", help="Dump position/velocity/load/voltage/temp for one servo")
    state_parser.add_argument("id", type=int)

    limits_parser = sub.add_parser("limits", help="Read firmware soft position limits for one servo")
    limits_parser.add_argument("id", type=int)

    mode_parser = sub.add_parser("mode", help="Read operating mode (position/wheel/PWM/step) for one servo")
    mode_parser.add_argument("id", type=int)

    phase_parser = sub.add_parser("phase", help="Read the firmware Phase (direction) register for one servo")
    phase_parser.add_argument("id", type=int)

    args = parser.parse_args()

    driver = FeetechQBi(port=args.port, baud=args.baud)
    driver.open()
    try:
        time.sleep(0.1)
        if args.command == "relax":
            _cli_relax(driver, args)
        elif args.command == "lock":
            _cli_lock(driver, args, True)
        elif args.command == "unlock":
            _cli_lock(driver, args, False)
        elif args.command == "scan":
            _cli_scan(driver, args)
        elif args.command == "pid":
            _cli_pid(driver, args)
        elif args.command == "state":
            _cli_state(driver, args)
        elif args.command == "limits":
            _cli_limits(driver, args)
        elif args.command == "mode":
            _cli_mode(driver, args)
        elif args.command == "phase":
            _cli_phase(driver, args)
    finally:
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
