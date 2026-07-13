"""Clean STS3215 driver/SDK for QBi.

Speaks the raw FeeTech SM/STS serial protocol (header 0xFF 0xFF, checksum =
~sum(data) & 0xFF). Knows about servo IDs and registers only -- no concept
of legs, joints, degrees, or calibration. That mapping lives in
hardware_node.py, which is the one QBi-specific consumer of this driver.

Reference: https://github.com/hello-robot/stretch4_body/tree/main/stretch4_body/core/feetech
FeeTech signed registers (velocity, load, ...) are sign-magnitude, not
two's complement: bit 15 is a sign flag over a 15-bit magnitude.
"""

import argparse
import struct
import sys
import threading
import time
from dataclasses import dataclass

import serial

BROADCAST_ID = 0xFE

INST_WRITE = 0x03
INST_READ = 0x02
INST_SYNC_WRITE = 0x83
INST_PING = 0x01

ADDR_MODEL_NUMBER = 3
ADDR_MIN_POSITION_LIMIT = 9
ADDR_MAX_POSITION_LIMIT = 11
ADDR_PHASE = 18  # EEPROM: can invert direction at the firmware level -- if this
                 # ever changes on its own, that's a real polarity flip, unlike
                 # our own MOTOR_DIRS constant which never changes by itself
ADDR_POS_P_GAIN = 21
ADDR_POS_D_GAIN = 22
ADDR_POS_I_GAIN = 23
ADDR_OPERATING_MODE = 33  # 0=position, 1=wheel/velocity, 2=PWM open-loop, 3=step -- Goal_Position is only obeyed in mode 0
ADDR_TORQUE_ENABLE = 40
ADDR_GOAL_ACCEL = 41
ADDR_GOAL_POSITION = 42
ADDR_GOAL_TIME = 44  # time-based trajectory field, unused in position-control mode; always zeroed here
ADDR_GOAL_VELOCITY = 46
ADDR_EEPROM_LOCK = 55
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
ADDR_HARDWARE_ERROR_STATUS = 65
ADDR_MOVING = 66
ADDR_PRESENT_CURRENT = 69

# address -> (name, size in bytes, signed)
# Signed fields use sign-magnitude encoding (see module docstring), not
# two's complement.
REGISTERS = {
    ADDR_MODEL_NUMBER: ("model_number", 2, False),
    ADDR_MIN_POSITION_LIMIT: ("min_position_limit", 2, False),
    ADDR_MAX_POSITION_LIMIT: ("max_position_limit", 2, False),
    ADDR_PHASE: ("phase", 1, False),
    ADDR_POS_P_GAIN: ("pos_p_gain", 1, False),
    ADDR_POS_D_GAIN: ("pos_d_gain", 1, False),
    ADDR_POS_I_GAIN: ("pos_i_gain", 1, False),
    ADDR_OPERATING_MODE: ("operating_mode", 1, False),
    ADDR_TORQUE_ENABLE: ("torque_enable", 1, False),
    ADDR_GOAL_ACCEL: ("goal_accel", 1, False),
    ADDR_GOAL_POSITION: ("goal_position", 2, False),
    ADDR_GOAL_TIME: ("goal_time", 2, False),
    ADDR_GOAL_VELOCITY: ("goal_velocity", 2, False),
    ADDR_EEPROM_LOCK: ("eeprom_lock", 1, False),
    ADDR_PRESENT_POSITION: ("present_position", 2, False),
    ADDR_PRESENT_POSITION + 2: ("present_velocity", 2, True),
    ADDR_PRESENT_POSITION + 4: ("present_load", 2, True),
    ADDR_PRESENT_VOLTAGE: ("present_voltage", 1, False),
    ADDR_PRESENT_TEMPERATURE: ("present_temperature", 1, False),
    ADDR_HARDWARE_ERROR_STATUS: ("hardware_error_status", 1, False),
    ADDR_MOVING: ("moving", 1, False),
    ADDR_PRESENT_CURRENT: ("present_current", 2, True),
}

# read_state() pulls this whole block (addr 56-70: position, velocity, load,
# voltage, temperature, then skipping unused/reserved addr 64/67-68, current)
# in one request, so current draw doesn't cost a second bus transaction.
STATE_BLOCK_ADDR = ADDR_PRESENT_POSITION
STATE_BLOCK_LEN = ADDR_PRESENT_CURRENT + 2 - STATE_BLOCK_ADDR


@dataclass
class ServoState:
    position: int
    velocity: int
    load: int
    voltage: float
    temperature: int
    current: int = 0


def _sign_magnitude_decode(raw, bitlen=15):
    if raw & (1 << bitlen):
        return -(raw & ~(1 << bitlen))
    return raw


def _sign_magnitude_encode(value, bitlen=15):
    if value < 0:
        return (-value) | (1 << bitlen)
    return value


class FeetechQBi:
    """Driver for a bus of FeeTech STS3215 servos."""

    def __init__(self, port="/dev/ttyUSB0", baud=1_000_000, servo_ids=range(1, 13), timeout=0.05):
        self.port_name = port
        self.baud = baud
        self.servo_ids = list(servo_ids)
        self.timeout = timeout
        self.ser = None
        self._lock = threading.RLock()

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def open(self):
        self.ser = serial.Serial(self.port_name, self.baud, timeout=self.timeout)

    def close(self):
        if self.ser is not None:
            self.ser.flush()  # wait for buffered writes (e.g. a torque-off) to actually go out before closing
            self.ser.close()
            self.ser = None

    @staticmethod
    def _checksum(data):
        return (~(sum(data) & 0xFF)) & 0xFF

    def _write_packet(self, servo_id, instruction, params):
        length = len(params) + 2
        packet = [0xFF, 0xFF, servo_id, length, instruction] + list(params)
        packet.append(self._checksum(packet[2:]))
        with self._lock:
            self.ser.reset_input_buffer()
            self.ser.write(bytearray(packet))

    def _read_reply(self, expected_id, data_len, extra_read=6):
        """Read a status packet reply.

        A well-formed reply is always exactly 6 + data_len bytes, so read
        exactly that many first -- pyserial returns as soon as they arrive
        (sub-millisecond at this baud rate) instead of blocking for the full
        port timeout waiting for bytes that will never come. Only fall back
        to reading (and re-scanning for) extra bytes if that exact-size read
        didn't parse, e.g. stray noise ahead of the real header.
        """
        exact_len = 6 + data_len
        raw = self.ser.read(exact_len)
        packet = self._parse_reply(raw, expected_id, data_len)
        if packet is not None or len(raw) < exact_len:
            return packet
        raw += self.ser.read(extra_read)
        return self._parse_reply(raw, expected_id, data_len)

    def _parse_reply(self, raw, expected_id, data_len):
        exact_len = 6 + data_len
        if len(raw) < exact_len:
            return None
        for i in range(len(raw) - (exact_len - 1)):
            if raw[i] == 0xFF and raw[i + 1] == 0xFF:
                packet = raw[i : i + exact_len]
                if len(packet) < exact_len:
                    continue
                if packet[2] != expected_id:
                    continue
                if self._checksum(packet[2:-1]) != packet[-1]:
                    continue
                return bytes(packet[5 : 5 + data_len])
        return None

    def ping(self, servo_id):
        """Returns the servo's model number on success, None if it didn't respond.

        The PING instruction's reply itself carries no parameters (just an
        ack + checksum) -- the model number comes from a separate follow-up
        register read, address 3.
        """
        with self._lock:
            self._write_packet(servo_id, INST_PING, [])
            reply = self._read_reply(servo_id, 0)
        if reply is None:
            return None
        model_number = self.read_reg(servo_id, ADDR_MODEL_NUMBER)
        return model_number if model_number is not None else 0

    def scan(self, id_range=range(0, 20)):
        return [servo_id for servo_id in id_range if self.ping(servo_id) is not None]

    def read_reg(self, servo_id, addr):
        name, size, signed = REGISTERS[addr]
        with self._lock:
            self._write_packet(servo_id, INST_READ, [addr, size])
            reply = self._read_reply(servo_id, size)
        if reply is None:
            return None
        if size == 1:
            value = reply[0]
        else:
            value = struct.unpack("<H", reply)[0]
        if signed:
            value = _sign_magnitude_decode(value)
        return value

    def write_reg(self, servo_id, addr, value):
        """Write a register. Servos aren't configured to ack WRITE instructions
        on this bus (same as the code this replaces), so there's nothing to
        verify -- this fires the packet once."""
        _name, size, signed = REGISTERS[addr]
        if signed:
            value = _sign_magnitude_encode(value)
        if size == 1:
            data = [int(value) & 0xFF]
        else:
            data = [int(value) & 0xFF, (int(value) >> 8) & 0xFF]
        with self._lock:
            self._write_packet(servo_id, INST_WRITE, [addr] + data)

    def sync_write_positions(self, servo_ids, steps, speed=1000, accel=None):
        """Move multiple servos simultaneously. steps/speed are raw register units.

        Writes Goal_Position (42-43), Goal_Time (44-45, forced to 0 -- it's a
        time-based-trajectory field that's irrelevant in the velocity-based
        control this uses, and must be zeroed or it competes with
        Goal_Velocity), and Goal_Velocity (46-47, the actual speed control)
        as one contiguous block. accel (0-254, raw units), when given, is
        folded into the same packet (addr 41) rather than sent as a separate
        write first -- two back-to-back instructions with no gap made the
        servo silently drop the second one.
        """
        if accel is not None:
            start_addr = ADDR_GOAL_ACCEL
            data_len = 7  # 1 byte accel + 2 pos + 2 goal_time(=0) + 2 velocity
        else:
            start_addr = ADDR_GOAL_POSITION
            data_len = 6  # 2 pos + 2 goal_time(=0) + 2 velocity
        total_len = (data_len + 1) * len(servo_ids) + 4
        packet = [0xFF, 0xFF, BROADCAST_ID, total_len, INST_SYNC_WRITE, start_addr, data_len]
        for servo_id, pos in zip(servo_ids, steps):
            pos = max(0, min(4095, int(pos)))
            vel = int(speed)
            entry = [servo_id]
            if accel is not None:
                entry.append(int(accel) & 0xFF)
            entry.extend([pos & 0xFF, pos >> 8, 0, 0, vel & 0xFF, vel >> 8])
            packet.extend(entry)
        packet.append(self._checksum(packet[2:]))
        with self._lock:
            self.ser.write(bytearray(packet))

    def sync_write_torque(self, servo_id, enabled):
        self.write_reg(servo_id, ADDR_TORQUE_ENABLE, 1 if enabled else 0)

    def read_state(self, servo_id):
        with self._lock:
            self._write_packet(servo_id, INST_READ, [STATE_BLOCK_ADDR, STATE_BLOCK_LEN])
            reply = self._read_reply(servo_id, STATE_BLOCK_LEN)
        if reply is None:
            return None
        pos_raw, vel_raw, load_raw = struct.unpack("<HHH", reply[0:6])
        volt_raw, temp_raw = struct.unpack("<BB", reply[6:8])
        # bytes 8-12 are addr 64 (unused) + hardware_error_status(65) +
        # moving(66) + addr 67-68 (unused) -- skipped, not part of ServoState
        current_raw = struct.unpack("<H", reply[13:15])[0]
        return ServoState(
            position=pos_raw,
            velocity=_sign_magnitude_decode(vel_raw),
            load=_sign_magnitude_decode(load_raw),
            voltage=volt_raw / 10.0,
            temperature=temp_raw,
            current=_sign_magnitude_decode(current_raw),
        )

    def get_pid_gains(self, servo_id):
        p = self.read_reg(servo_id, ADDR_POS_P_GAIN)
        d = self.read_reg(servo_id, ADDR_POS_D_GAIN)
        i = self.read_reg(servo_id, ADDR_POS_I_GAIN)
        return p, d, i

    def set_pid_gains(self, servo_id, p=None, d=None, i=None):
        if p is not None:
            self.write_reg(servo_id, ADDR_POS_P_GAIN, p)
        if d is not None:
            self.write_reg(servo_id, ADDR_POS_D_GAIN, d)
        if i is not None:
            self.write_reg(servo_id, ADDR_POS_I_GAIN, i)

    def set_eeprom_lock(self, servo_id, locked):
        self.write_reg(servo_id, ADDR_EEPROM_LOCK, 1 if locked else 0)

    def get_hardware_error(self, servo_id):
        return self.read_reg(servo_id, ADDR_HARDWARE_ERROR_STATUS)

    def get_position_limits(self, servo_id):
        """Firmware soft limits (EEPROM), raw steps. None if the servo didn't answer."""
        lo = self.read_reg(servo_id, ADDR_MIN_POSITION_LIMIT)
        hi = self.read_reg(servo_id, ADDR_MAX_POSITION_LIMIT)
        return lo, hi

    def is_moving(self, servo_id):
        return self.read_reg(servo_id, ADDR_MOVING) == 1


# bit -> description, for Hardware_Error_Status (addr 65)
HARDWARE_ERROR_FLAGS = {
    0x01: "overvoltage",
    0x02: "sensor",
    0x04: "overtemperature",
    0x08: "overcurrent",
    0x20: "overload",
}


def describe_hardware_error(status_byte):
    if not status_byte:
        return []
    return [desc for bit, desc in HARDWARE_ERROR_FLAGS.items() if status_byte & bit]


# --------------------------------------------------------------------------
# CLI: manual servo diagnostics (relax / lock / unlock / pid / scan / battery / state)
# --------------------------------------------------------------------------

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


_OPERATING_MODES = {0: "position", 1: "wheel/velocity", 2: "PWM open-loop", 3: "step"}


def _cli_mode(driver, args):
    mode = driver.read_reg(args.id, ADDR_OPERATING_MODE)
    if mode is None:
        print(f"Could not read operating mode from servo {args.id}. Check cables.")
        return
    name = _OPERATING_MODES.get(mode, "unknown")
    print(f"Servo {args.id} operating mode: {mode} ({name})")
    if mode != 0:
        print("Goal_Position writes are only obeyed in mode 0 (position) -- this servo will "
              "ignore position commands entirely until its mode is set back to 0.")


def _cli_phase(driver, args):
    phase = driver.read_reg(args.id, ADDR_PHASE)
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


def _cli_battery(driver, args):
    state = driver.read_state(args.id)
    if state is None:
        print(f"Error: could not read from servo {args.id}. Is the E-Stop ON?")
        return
    volts = state.voltage
    percent = 0 if volts <= 6.6 else 100 if volts >= 8.4 else int((volts - 6.6) / (8.4 - 6.6) * 100)
    bar_len = int(percent / 5)
    bar = "#" * bar_len + "-" * (20 - bar_len)
    print(f"Battery Status: {volts}V  [{bar}]  {percent}%")
    if volts < 7.0:
        print("WARNING: LOW BATTERY - CHARGE NOW")


def _cli_state(driver, args):
    state = driver.read_state(args.id)
    if state is None:
        print(f"Could not read state from servo {args.id}.")
        return
    print(state)


def main():
    parser = argparse.ArgumentParser(prog="FeetechQBi", description="QBi servo bus diagnostics")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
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

    battery_parser = sub.add_parser("battery", help="Read battery voltage off a servo")
    battery_parser.add_argument("--id", type=int, default=1)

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
        elif args.command == "battery":
            _cli_battery(driver, args)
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
