""" inspired from Hello Robot's stretch4_body repos: 
https://github.com/hello-robot/stretch4_body/tree/main/stretch4_body/core/feetech

Combines what Hello Robot splits into a per-servo wrapper + a bus/chain
manager -- QBi's 12 servos are homogeneous and always used together, so
there's one class here instead of two layers. It owns a PortHandler +
ProtocolPacketHandler pair and exposes register access *by name*
("Present_Position", "Goal_Velocity", ...) looked up directly in table.py,
so every register this code touches is grep-able straight back to the
datasheet-derived source of truth instead of a locally hand-picked
ADDR_* constant."""

from dataclasses import dataclass

from qbi.hardware.feetech import table
from qbi.hardware.feetech.port_handler import PortHandler
from qbi import params
from qbi.hardware.feetech.protocol_packet_handler import (
    BROADCAST_ID,
    ProtocolPacketHandler,
    sign_magnitude_decode,
    sign_magnitude_encode,
)

CONTROL_TABLE = table.STS_SMS_SERIES_CONTROL_TABLE
ENCODINGS_TABLE = table.STS_SMS_SERIES_ENCODINGS_TABLE

# read_state()'s block read, addr 56 (Present_Position) through addr 70
# (Present_Current) in one bus transaction -- addr 64/67/68 aren't named
# registers in table.py and get read incidentally as part of the span, then
# ignored.
# Read as one contiguous block, so the span between the first and last entry
# is fetched whether or not we name every register in it. "Status" (addr 65)
# already sits inside that span -- naming it here decodes the servo's own
# fault flags (overload/overcurrent/overtemperature/...) at zero extra bus
# cost. qbi.monitor depends on it.
STATE_FIELDS = [
    "Present_Position",
    "Present_Velocity",
    "Present_Load",
    "Present_Voltage",
    "Present_Temperature",
    "Status",
    "Present_Current",
]


@dataclass
class ServoState:
    position: int
    velocity: int
    load: int
    voltage: float
    temperature: int
    current: int = 0
    # Raw fault byte from the servo's Status register. Decode with
    # describe_hardware_error(); 0 means healthy.
    status: int = 0
    # The error byte from the reply packet's own header. Same bit layout as
    # Status (voltage / sensor / overheat / overcurrent / overload), sent
    # with EVERY reply -- it used to be parsed and thrown away.
    reply_error: int = 0

    @property
    def faults(self):
        """Human-readable fault names from either source, empty when healthy."""
        return describe_hardware_error(self.status | self.reply_error)


class FeetechQBi:
    """Driver for a bus of FeeTech STS3215 servos."""

    def __init__(self, port=params.SERIAL_PORT, baud=params.BAUD_RATE, servo_ids=(),
                 timeout=params.BUS_READ_TIMEOUT_S, transport="auto",
                 tx_tail_us=0.0,
                 direction=None, runstop=True, runstop_dir=None):
        # self.servo_ids isn't read anywhere in this class or by any caller
        # (every real caller passes explicit IDs to each method instead) --
        # it exists only so callers who don't care can omit the argument.
        # NOT defaulted to QBi's actual IDs on purpose: this driver is meant
        # to know about servo IDs and registers only (see class docstring),
        # so hardcoding qbi.params.SERVO_IDS here would be a
        # second copy of that list, free to silently drift out of sync with
        # it the same way the old range(1, 13) default did after the ID
        # scheme changed to the two-digit leg/joint numbering.
        self.servo_ids = list(servo_ids)
        # transport/tx_tail_us pass straight through to PortHandler, which
        # owns the half-duplex turnaround. "auto" picks USB vs UART from the
        # device name, so nothing above here has to care which is plugged in.
        self._port_handler = PortHandler(port=port, baud=baud, timeout=timeout,
                                         transport=transport,
                                         tx_tail_us=tx_tail_us,
                                         direction=direction)
        self._protocol = ProtocolPacketHandler(self._port_handler)

        # Runstop (qbi.runstop): with runstop=True, open() puts a
        # RunstopGuard in front of every packet, so no write that could move
        # or energise a servo reaches the bus unless the button daemon is
        # alive and says RUN. $QBI_NO_RUNSTOP=1 or runstop=False bypasses it
        # (factory/bench work), loudly.
        self.runstop = runstop
        self.runstop_dir = runstop_dir
        self.runstop_guard = None

    @property
    def port(self):
        """The underlying PortHandler -- for diagnostics and tuning."""
        return self._port_handler

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def open(self):
        self._port_handler.open()
        self._start_runstop_guard()

    def close(self):
        if self.runstop_guard is not None:
            # Stop the watcher BEFORE the port goes away; the caller's own
            # relax (torque 0) has already gone through the gate by now.
            self.runstop_guard.stop()
            self.runstop_guard = None
            self._protocol.gate = None
        self._port_handler.close()

    def _start_runstop_guard(self):
        # Imported here: the package is only needed once a real bus opens,
        # which keeps the hardware-free tests' import path unchanged.
        from qbi.runstop.guard import (
            RunstopGuard, bypass_banner, bypass_requested)
        if not self.runstop or bypass_requested():
            import sys
            print(bypass_banner(str(self._port_handler.port_name)),
                  file=sys.stderr, flush=True)
            return
        guard = RunstopGuard(self._protocol, self._port_handler.port_name,
                             servo_ids=self.servo_ids,
                             directory=self.runstop_dir)
        self._protocol.gate = guard
        self.runstop_guard = guard
        try:
            guard.start()
        except Exception:
            self._protocol.gate = None
            self.runstop_guard = None
            self._port_handler.close()
            raise

    @property
    def runstopped(self):
        """True while the runstop gate is shut (False when ungated)."""
        return self.runstop_guard is not None and self.runstop_guard.latched

    def is_open(self):
        ser = self._port_handler.ser
        return ser is not None and ser.is_open

    # ------------------------------------------------------------------
    # Register access by name, driven entirely by table.py
    # ------------------------------------------------------------------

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
        """Write a register. Servos aren't configured to ack WRITE instructions
        on this bus, so there's nothing to verify -- this fires the packet once."""
        address, size = CONTROL_TABLE[name]
        bitlen = ENCODINGS_TABLE.get(name)
        if bitlen is not None:
            value = sign_magnitude_encode(value, bitlen)
        data = [int(value) & 0xFF] if size == 1 else self._protocol.pack_u16(int(value))
        self._protocol.write(servo_id, address, data)

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------

    def ping(self, servo_id):
        """Returns the servo's model number on success, None if it didn't respond."""
        if not self._protocol.ping(servo_id):
            return None
        model_number = self.read_reg(servo_id, "Model_Number")
        return model_number if model_number is not None else 0

    def scan(self, id_range=range(0, 50)):
        # Default was range(0, 20) -- fine under the old sequential 1-12 ID
        # scheme, but QBi's real IDs now go up to 43 (two-digit leg/joint
        # numbering, e.g. 42 = rr_hip_fe), so that default silently missed
        # most of the robot. 50 covers the real scheme plus factory-default
        # headroom; still cheap since ping() only costs a timeout per miss.
        return [servo_id for servo_id in id_range if self.ping(servo_id) is not None]

    def get_position_limits(self, servo_id):
        """Firmware soft limits (EEPROM), raw steps. None if the servo didn't answer."""
        lo = self.read_reg(servo_id, "Min_Position_Limit")
        hi = self.read_reg(servo_id, "Max_Position_Limit")
        return lo, hi

    def get_hardware_error(self, servo_id):
        return self.read_reg(servo_id, "Status")

    def is_moving(self, servo_id):
        return self.read_reg(servo_id, "Moving") == 1

    # ------------------------------------------------------------------
    # Motion
    # ------------------------------------------------------------------

    def sync_write_positions(self, servo_ids, steps, speed=1000, accel=None):
        """Move multiple servos simultaneously. steps/speed are raw register units.

        Writes Goal_Position, Goal_Time (forced to 0 -- it's a time-based-
        trajectory field that's irrelevant in the velocity-based control this
        uses, and must be zeroed or it competes with Goal_Velocity), and
        Goal_Velocity (the actual speed control) as one contiguous block.
        Acceleration, when given, is folded into the same packet rather than
        sent as a separate write first -- two back-to-back instructions with
        no gap made the servo silently drop the second one.

        `speed` may be a single value for every servo, or a PER-SERVO
        sequence the same length as servo_ids. Per-servo matters more than it
        looks: Goal_Velocity is an absolute rate, not a fraction of the
        move, so one shared value makes every joint turn at the same deg/s
        and therefore finish at times proportional to how far each had to
        travel. Measured on this robot at speed=100: hip_fe covered 9.2deg
        in 1.0s while the knee needed 2.5s for 21.8deg, and the foot swung
        11mm off its commanded straight line in between. Sizing each
        servo's velocity to its own travel is what makes them arrive
        together -- see ServoDriver.command(sync_time=...).
        """
        accel_addr, _ = CONTROL_TABLE["Acceleration"]
        pos_addr, _ = CONTROL_TABLE["Goal_Position"]
        start_addr = accel_addr if accel is not None else pos_addr

        steps = list(steps)

        def per_servo(value, what):
            if isinstance(value, (int, float)):
                return [value] * len(steps)
            seq = list(value)
            if len(seq) != len(steps):
                raise ValueError(
                    f"{what} sequence has {len(seq)} entries for "
                    f"{len(steps)} servos")
            return seq

        speeds = per_servo(speed, "speed")
        # Acceleration is per-servo for the same reason velocity is: during
        # the ramp every joint covers the same 0.5*a*t^2 whatever its target,
        # so a shared value pulls a coordinated move out of proportion just
        # as a shared velocity did. Fitted limit on this robot is ~432deg/s2,
        # which the knee's swing demand crosses at WALK_FREQ 0.30.
        accels = None if accel is None else per_servo(accel, "accel")

        per_servo_data = []
        for i, (pos, vel) in enumerate(zip(steps, speeds)):
            pos = max(0, min(4095, int(pos)))
            # 4095 steps/s is 360deg/s, which is already past what an
            # STS3215 delivers; clamping here keeps a computed velocity from
            # wrapping the 2-byte register into a tiny value.
            vel = max(0, min(4095, int(vel)))
            entry = []
            if accels is not None:
                # One byte, and 0 means "use Acceleration_Multiplier" rather
                # than "no acceleration" -- so never round a real request
                # down into it.
                entry.append(max(0, min(254, int(accels[i]))) & 0xFF)
            entry.extend(self._protocol.pack_u16(pos))
            entry.extend([0, 0])  # Goal_Time, forced to 0
            entry.extend(self._protocol.pack_u16(vel))
            per_servo_data.append(entry)
        self._protocol.sync_write(servo_ids, start_addr, per_servo_data)

    def sync_write_torque(self, servo_id, enabled):
        self.write_reg(servo_id, "Torque_Enable", 1 if enabled else 0)

    @staticmethod
    def state_block():
        """(start_address, length) of the block every state read fetches."""
        start_addr, _ = CONTROL_TABLE[STATE_FIELDS[0]]
        last_addr, last_size = CONTROL_TABLE[STATE_FIELDS[-1]]
        return start_addr, (last_addr + last_size) - start_addr

    def read_state(self, servo_id):
        """One servo's state, by an individual READ. None if it didn't answer."""
        start_addr, block_len = self.state_block()
        reply = self._protocol.read_with_error(servo_id, start_addr, block_len)
        if reply is None:
            return None
        return self._decode_state(reply[1], reply_error=reply[0])

    def read_states(self, servo_ids):
        """Every listed servo's state in ONE sync-read bus transaction.

        Returns a list aligned with servo_ids: a ServoState, or None for a
        servo that did not answer. One silent servo costs only its own entry.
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
        """The state block's raw bytes -> ServoState. The one decoder both
        read paths share, so the field layout lives in one place."""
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

    # ------------------------------------------------------------------
    # PID / EEPROM lock
    # ------------------------------------------------------------------

    def get_pid_gains(self, servo_id):
        p = self.read_reg(servo_id, "P_Coefficient")
        d = self.read_reg(servo_id, "D_Coefficient")
        i = self.read_reg(servo_id, "I_Coefficient")
        return p, d, i

    def set_pid_gains(self, servo_id, p=None, d=None, i=None):
        if p is not None:
            self.write_reg(servo_id, "P_Coefficient", p)
        if d is not None:
            self.write_reg(servo_id, "D_Coefficient", d)
        if i is not None:
            self.write_reg(servo_id, "I_Coefficient", i)

    def set_eeprom_lock(self, servo_id, locked):
        self.write_reg(servo_id, "Lock", 1 if locked else 0)


# bit -> description, for the Status register (addr 65, aka Hardware_Error_Status)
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


__all__ = ["FeetechQBi", "ServoState", "BROADCAST_ID", "describe_hardware_error"]
