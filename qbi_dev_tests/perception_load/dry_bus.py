"""A dry servo bus: the REAL ServoDriver, with the wire simulated.

Nothing opens /dev/ttyAMA0 or claims GPIO17, so no servo can move -- but every
line of the driver above the serial port runs exactly as on the robot:
degrees -> steps, sync-write packet building, the half-duplex busy-wait for
the wire time at params.BAUD_RATE (which burns CPU, holding the GIL, on the
real bus too), the echo drain, and sync-read parsing and decoding.

DryWire stands in for the pyserial port. Bytes "arrive" when they would on
the real wire: our echo at the end of transmission, then each servo's reply
after the latency measured on QBi_PHAT V0 (2026-12-05). Waiting for them is a
sleep, as the real select() is, so the bus time costs wall clock, not CPU.
"""

import struct
import threading
import time

import qbi_robot_parameters as params
from qbi_hardware.servo_driver import ServoDriver

FIRST_REPLY_S = 60e-6       # our last stop bit -> the first reply's start bit
REPLY_GAP_S = 130e-6        # between consecutive replies of a sync-read
INST_READ, INST_PING, INST_SYNC_READ = 0x02, 0x01, 0x82
GOAL_POSITION = 42
ACCELERATION = 41


def _checksum(data):
    return (~(sum(data) & 0xFF)) & 0xFF


class DryDirection:
    """Half-duplex with an echo, like the PHAT, but no GPIO."""
    echoes = True

    def open(self):
        pass

    def close(self):
        pass

    def begin_transmit(self):
        pass

    def end_transmit(self):
        pass

    def describe(self):
        return "dry run (no GPIO)"


class DryWire:
    """Just enough of serial.Serial for PortHandler."""

    def __init__(self, baud, timeout):
        self.baud, self.timeout = baud, timeout
        self.is_open = True
        self._rx = []                 # [(ready_at, bytes)], in time order
        self._lock = threading.Lock()
        self._goal = {}               # id -> last commanded steps
        self.packets_out = 0
        self.bytes_out = 0

    # -- pyserial surface --------------------------------------------------

    def reset_input_buffer(self):
        with self._lock:
            self._rx.clear()

    def write(self, payload):
        payload = bytes(payload)
        now = time.monotonic()
        tx_end = now + len(payload) * 10.0 / self.baud
        self.packets_out += 1
        self.bytes_out += len(payload)
        with self._lock:
            self._rx.append((tx_end, payload))            # we hear ourselves
            for ready_at, reply in self._replies(payload, tx_end):
                self._rx.append((ready_at, reply))
        return len(payload)

    def read(self, n):
        """Up to n bytes, blocking up to the port timeout like pyserial."""
        deadline = time.monotonic() + self.timeout
        out = bytearray()
        while len(out) < n:
            now = time.monotonic()
            with self._lock:
                while self._rx and self._rx[0][0] <= now and len(out) < n:
                    ready_at, chunk = self._rx.pop(0)
                    take = n - len(out)
                    out += chunk[:take]
                    if len(chunk) > take:
                        self._rx.insert(0, (ready_at, chunk[take:]))
                next_at = self._rx[0][0] if self._rx else None
            if len(out) >= n:
                break
            wake = deadline if next_at is None else min(next_at, deadline)
            if wake <= now:
                break
            time.sleep(wake - now)
        return bytes(out)

    @property
    def in_waiting(self):
        now = time.monotonic()
        with self._lock:
            return sum(len(c) for t, c in self._rx if t <= now)

    def fileno(self):
        # No descriptor: PortHandler.read_bytes_within falls back to read().
        raise AttributeError("dry wire has no file descriptor")

    def flush(self):
        pass

    def close(self):
        self.is_open = False

    # -- the servos ----------------------------------------------------------

    def _replies(self, packet, tx_end):
        if len(packet) < 6 or packet[0] != 0xFF or packet[1] != 0xFF:
            return []
        servo_id, inst, body = packet[2], packet[4], packet[5:-1]
        if inst == 0x83:                              # SYNC WRITE: no reply
            self._note_goals(body)
            return []
        if inst == INST_SYNC_READ:
            address, size, ids = body[0], body[1], list(body[2:])
        elif inst == INST_READ:
            address, size, ids = body[0], body[1], [servo_id]
        elif inst == INST_PING:
            address, size, ids = 0, 0, [servo_id]
        else:
            return []
        out, at = [], tx_end + FIRST_REPLY_S
        for sid in ids:
            reply = self._status_packet(sid, address, size)
            at += len(reply) * 10.0 / self.baud
            out.append((at, reply))
            at += REPLY_GAP_S
        return out

    def _note_goals(self, body):
        start, per = body[0], body[1]
        if start not in (GOAL_POSITION, ACCELERATION):
            return
        offset = 0 if start == GOAL_POSITION else 1
        for i in range(2, len(body) - per, per + 1):
            sid = body[i]
            self._goal[sid] = struct.unpack_from("<H", body, i + 1 + offset)[0]

    def _status_packet(self, sid, address, size):
        regs = bytearray(256)
        pos = self._goal.get(sid, 2048)
        struct.pack_into("<H", regs, 56, pos)        # Present_Position
        regs[62] = 74                                 # Present_Voltage, 7.4 V
        regs[63] = 34                                 # Present_Temperature, C
        struct.pack_into("<H", regs, 69, 40)          # Present_Current
        data = bytes(regs[address:address + size])
        body = [sid, size + 2, 0] + list(data)
        return bytes([0xFF, 0xFF] + body + [_checksum(body)])


def dry_servo_driver():
    """A ServoDriver for all 12 servos on a DryWire. Never touches hardware."""
    driver = ServoDriver(port="dry-run", verbose=False)
    ph = driver.bus.port
    ph.direction = DryDirection()
    ph.ser = DryWire(params.BAUD_RATE, ph.timeout)
    driver._is_open = True
    return driver


class SilentVoice:
    """The safety monitor's alerts, printed nowhere and played nowhere."""

    def __getattr__(self, name):
        return lambda *args, **kwargs: None
