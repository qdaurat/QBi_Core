"""FeetechQBi: register access by name over one bus of STS3215 servos.

Owns a PortHandler + ProtocolPacketHandler pair. Registers are addressed by
their table.py name ("Present_Position", ...), so every register touched is
traceable to the datasheet map. Structure inspired by Hello Robot's
stretch4_body feetech driver, collapsed into one class because QBi's 12
servos are identical and always used together.
"""

import sys
from dataclasses import dataclass

from qbi.hardware.feetech import table
from qbi.hardware.feetech.port_handler import PortHandler
from qbi import params
from qbi.hardware.feetech.protocol_packet_handler import (
    ProtocolPacketHandler,
    sign_magnitude_decode,
    sign_magnitude_encode,
)

CONTROL_TABLE = table.STS_SMS_SERIES_CONTROL_TABLE
ENCODINGS_TABLE = table.STS_SMS_SERIES_ENCODINGS_TABLE

# A state read fetches one contiguous block, Present_Position (56) through
# Present_Current (69-70). Status (65) sits inside it, so the servo's own
# fault flags come at no extra bus cost.
STATE_FIELDS = [
    "Present_Position",
    "Present_Velocity",
    "Present_Load",
    "Present_Voltage",
    "Present_Temperature",
    "Status",
    "Present_Current",
]

# Status / reply-error bits.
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


@dataclass
class ServoState:
    position: int
    velocity: int
    load: int
    voltage: float
    temperature: int
    current: int = 0
    # The Status register's fault byte; 0 = healthy.
    status: int = 0
    # The reply header's error byte (same bits as Status), sent with every reply.
    reply_error: int = 0

    @property
    def faults(self):
        """Fault names from either source, empty when healthy."""
        return describe_hardware_error(self.status | self.reply_error)


class FeetechQBi:
    """Driver for a bus of FeeTech STS3215 servos."""

    def __init__(self, port=params.SERIAL_PORT, baud=params.BAUD_RATE,
                 servo_ids=(), tx_tail_us=0.0, direction=None, runstop=True):
        # Only handed to the runstop guard (which servos to verify torque-off
        # on); every method takes explicit ids.
        self.servo_ids = list(servo_ids)
        self._port_handler = PortHandler(port=port, baud=baud,
                                         tx_tail_us=tx_tail_us,
                                         direction=direction)
        self._protocol = ProtocolPacketHandler(self._port_handler)

        # With runstop=True, open() puts a RunstopGuard in front of every
        # packet: nothing that could move or energise a servo reaches the bus
        # unless the button daemon is alive and says RUN. runstop=False or
        # $QBI_NO_RUNSTOP=1 bypasses it (bench work), loudly.
        self.runstop = runstop
        self.runstop_guard = None

    @property
    def port(self):
        """The underlying PortHandler, for bus bring-up and tuning."""
        return self._port_handler

    def open(self):
        self._port_handler.open()
        self._start_runstop_guard()

    def close(self):
        if self.runstop_guard is not None:
            # Stop the watcher before the port goes away; the caller's own
            # torque-off has already gone through the gate.
            self.runstop_guard.stop()
            self.runstop_guard = None
            self._protocol.gate = None
        self._port_handler.close()

    def _start_runstop_guard(self):
        # Imported here so the hardware-free tests never load the runstop package.
        from qbi.runstop.guard import (
            RunstopGuard, bypass_banner, bypass_requested)
        if not self.runstop or bypass_requested():
            print(bypass_banner(str(self._port_handler.port_name)),
                  file=sys.stderr, flush=True)
            return
        guard = RunstopGuard(self._protocol, self._port_handler.port_name,
                             servo_ids=self.servo_ids)
        self._protocol.gate = guard
        self.runstop_guard = guard
        try:
            guard.start()
        except Exception:
            self._protocol.gate = None
            self.runstop_guard = None
            self._port_handler.close()
            raise

    # -- registers by name ---------------------------------------------------

    def read_reg(self, servo_id, name):
        address, size = CONTROL_TABLE[name]
        raw = self._protocol.read(servo_id, address, size)
        if raw is None:
            return None
        value = raw[0] if size == 1 else self._protocol.unpack_u16(raw)
        bitlen = ENCODINGS_TABLE.get(name)
        if bitlen is not None:
            value = sign_magnitude_decode(value, bitlen)
        return value

    def write_reg(self, servo_id, name, value):
        """Write a register, once. The servos do not ack writes on this bus."""
        address, size = CONTROL_TABLE[name]
        bitlen = ENCODINGS_TABLE.get(name)
        if bitlen is not None:
            value = sign_magnitude_encode(value, bitlen)
        data = [int(value) & 0xFF] if size == 1 else self._protocol.pack_u16(int(value))
        self._protocol.write(servo_id, address, data)

    def ping(self, servo_id):
        """The servo's model number, or None if it did not answer."""
        if not self._protocol.ping(servo_id):
            return None
        model_number = self.read_reg(servo_id, "Model_Number")
        return model_number if model_number is not None else 0

    def scan(self, id_range=range(0, 50)):
        """IDs in id_range that answer a ping. 0-49 covers the factory ID 1
        and the robot's 11-43; each miss costs one read timeout."""
        return [servo_id for servo_id in id_range if self.ping(servo_id) is not None]

    def get_position_limits(self, servo_id):
        """Firmware position limits (EEPROM), raw steps; None where unread."""
        lo = self.read_reg(servo_id, "Min_Position_Limit")
        hi = self.read_reg(servo_id, "Max_Position_Limit")
        return lo, hi

    def set_eeprom_lock(self, servo_id, locked):
        """Lock 0 lets EEPROM writes persist; written while locked, a value
        lives only until power-off."""
        self.write_reg(servo_id, "Lock", 1 if locked else 0)

    # -- motion --------------------------------------------------------------

    def sync_write_positions(self, servo_ids, steps, speed):
        """Move several servos in one packet. steps/speed in raw register units.

        Writes Goal_Position, Goal_Time and Goal_Velocity as one block.
        Goal_Time is forced to 0: it is the time-based trajectory mode and
        would compete with Goal_Velocity.

        `speed` is one value for all, or one per servo. Goal_Velocity is an
        absolute rate, so a shared value makes joints with more travel
        arrive later; per-servo speeds sized to each joint's travel make
        them arrive together (see ServoDriver.command(sync_time=...)).
        """
        pos_addr, _ = CONTROL_TABLE["Goal_Position"]
        steps = list(steps)
        if isinstance(speed, (int, float)):
            speeds = [speed] * len(steps)
        else:
            speeds = list(speed)
            if len(speeds) != len(steps):
                raise ValueError(
                    f"speed sequence has {len(speeds)} entries for "
                    f"{len(steps)} servos")

        per_servo_data = []
        for pos, vel in zip(steps, speeds):
            pos = max(0, min(4095, int(pos)))
            # Keep a computed velocity from wrapping the 2-byte register.
            vel = max(0, min(4095, int(vel)))
            entry = self._protocol.pack_u16(pos)
            entry.extend([0, 0])  # Goal_Time
            entry.extend(self._protocol.pack_u16(vel))
            per_servo_data.append(entry)
        self._protocol.sync_write(servo_ids, pos_addr, per_servo_data)

    def sync_write_torque(self, servo_id, enabled):
        self.write_reg(servo_id, "Torque_Enable", 1 if enabled else 0)

    # -- state ---------------------------------------------------------------

    @staticmethod
    def state_block():
        """(start_address, length) of the block every state read fetches."""
        start_addr, _ = CONTROL_TABLE[STATE_FIELDS[0]]
        last_addr, last_size = CONTROL_TABLE[STATE_FIELDS[-1]]
        return start_addr, (last_addr + last_size) - start_addr

    def read_state(self, servo_id):
        """One servo's state by an individual READ. None if it did not answer."""
        start_addr, block_len = self.state_block()
        reply = self._protocol.read_with_error(servo_id, start_addr, block_len)
        if reply is None:
            return None
        return self._decode_state(reply[1], reply_error=reply[0])

    def read_states(self, servo_ids):
        """Every listed servo's state in ONE sync-read.

        A list aligned with servo_ids: a ServoState, or None for a servo
        that did not answer.
        """
        servo_ids = list(servo_ids)
        start_addr, block_len = self.state_block()
        replies = self._protocol.sync_read(servo_ids, start_addr, block_len)
        out = []
        for servo_id in servo_ids:
            reply = replies.get(servo_id)
            out.append(None if reply is None
                       else self._decode_state(reply[1], reply_error=reply[0]))
        return out

    def _decode_state(self, raw, reply_error=0):
        """State block bytes -> ServoState."""
        start_addr, _ = self.state_block()
        values = {}
        for name in STATE_FIELDS:
            address, size = CONTROL_TABLE[name]
            offset = address - start_addr
            field_bytes = raw[offset : offset + size]
            value = field_bytes[0] if size == 1 else self._protocol.unpack_u16(field_bytes)
            bitlen = ENCODINGS_TABLE.get(name)
            if bitlen is not None:
                value = sign_magnitude_decode(value, bitlen)
            values[name] = value

        return ServoState(
            position=values["Present_Position"],
            velocity=values["Present_Velocity"],
            load=values["Present_Load"],
            voltage=values["Present_Voltage"] / 10.0,
            temperature=values["Present_Temperature"],
            current=values["Present_Current"],
            status=values["Status"],
            reply_error=reply_error,
        )
