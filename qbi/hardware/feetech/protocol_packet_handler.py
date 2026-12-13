"""The FeeTech SMS/STS wire protocol.

Packet framing (0xFF 0xFF ID LEN INST ... CHECKSUM), the checksum, and the
sign-magnitude encoding of signed registers (a sign bit over an N-bit
magnitude, not two's complement; the bit is per register, see
table.STS_SMS_SERIES_ENCODINGS_TABLE).

ProtocolPacketHandler sends instructions over a PortHandler and parses the
replies. What a register means is servo_bus.py's business.
"""

import struct

BROADCAST_ID = 0xFE

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

# Per-servo allowance on top of the wire time when waiting for a sync-read's
# replies. Measured at 250k: each servo waits ~130 us before its turn, and a
# MISSING servo delays the ones after it by ~300 us more.
SYNC_READ_GAP_S = 0.0005
# Fixed slack for the first reply's latency and scheduling.
SYNC_READ_SLACK_S = 0.001


def sign_magnitude_decode(raw, bitlen):
    if raw & (1 << bitlen):
        return -(raw & ~(1 << bitlen))
    return raw


def sign_magnitude_encode(value, bitlen):
    if value < 0:
        return (-value) | (1 << bitlen)
    return value


class ProtocolPacketHandler:
    def __init__(self, port_handler, gate=None):
        self.port_handler = port_handler
        # Runstop gate (qbi.runstop.guard.RunstopGuard), or None for an
        # ungated bus. Asked before EVERY packet; False drops it. This is the
        # lowest layer every script shares, so nothing gets a position write
        # past a runstop.
        self.gate = gate

    def _gate_allows(self, instruction, params):
        return self.gate is None or self.gate.check(instruction, params)

    @staticmethod
    def checksum(data):
        return (~(sum(data) & 0xFF)) & 0xFF

    def _send_instruction(self, servo_id, instruction, params):
        if not self._gate_allows(instruction, params):
            return False
        length = len(params) + 2
        packet = [0xFF, 0xFF, servo_id, length, instruction] + list(params)
        packet.append(self.checksum(packet[2:]))
        self.port_handler.write_bytes(packet)
        return True

    def _read_reply(self, expected_id, data_len, extra_read=6):
        """Data bytes of the reply, or None. See _read_reply_with_error()."""
        reply = self._read_reply_with_error(expected_id, data_len, extra_read)
        return None if reply is None else reply[1]

    def _read_reply_with_error(self, expected_id, data_len, extra_read=6):
        """Read one status packet as (error_byte, data), or None.

        Reads exactly 6 + data_len bytes first, so pyserial returns as soon
        as they arrive instead of waiting out the port timeout. Only if that
        does not parse (noise ahead of the header) does it read a little more.
        """
        exact_len = 6 + data_len
        raw = self.port_handler.read_bytes(exact_len)
        packet = self._parse_reply(raw, expected_id, data_len)
        if packet is not None or len(raw) < exact_len:
            return packet
        raw += self.port_handler.read_bytes(extra_read)
        return self._parse_reply(raw, expected_id, data_len)

    def _parse_reply(self, raw, expected_id, data_len):
        """First valid status packet from expected_id in raw, as
        (error_byte, data), or None."""
        replies = self.parse_status_packets(raw, data_len, {expected_id})
        return replies.get(expected_id)

    @classmethod
    def parse_status_packets(cls, raw, data_len, wanted_ids):
        """Every valid status packet in `raw` from an id in `wanted_ids`.

        Returns {id: (error_byte, data)}. Matched by header, id, length and
        checksum, never by position, so a missing servo, a corrupt reply or a
        stray byte costs only the packet it touches. First valid packet per
        id wins.
        """
        exact_len = 6 + data_len
        found = {}
        i = 0
        while i + exact_len <= len(raw):
            if raw[i] == 0xFF and raw[i + 1] == 0xFF:
                packet = raw[i : i + exact_len]
                servo_id = packet[2]
                if (servo_id in wanted_ids and packet[3] == data_len + 2
                        and cls.checksum(packet[2:-1]) == packet[-1]):
                    if servo_id not in found:
                        found[servo_id] = (packet[4], bytes(packet[5 : 5 + data_len]))
                    i += exact_len
                    continue
            i += 1
        return found

    def ping(self, servo_id):
        """True if the servo answers a PING."""
        with self.port_handler.lock:
            self._send_instruction(servo_id, INST_PING, [])
            reply = self._read_reply(servo_id, 0)
        return reply is not None

    def read(self, servo_id, address, size):
        """Reads `size` raw bytes starting at `address`. Returns None on failure."""
        reply = self.read_with_error(servo_id, address, size)
        return None if reply is None else reply[1]

    def read_with_error(self, servo_id, address, size):
        """Like read(), but returns (error_byte, data): the reply header's
        error flags."""
        with self.port_handler.lock:
            self._send_instruction(servo_id, INST_READ, [address, size])
            return self._read_reply_with_error(servo_id, size)

    def sync_read(self, servo_ids, address, size):
        """One SYNC READ: each servo in servo_ids replies, in order, with
        `size` bytes from `address`.

        Returns {id: (error_byte, data)} for the servos that answered; a
        silent one is simply absent (the servos after it still reply).

        Waits the replies' wire time plus SYNC_READ_GAP_S per servo, not the
        port timeout (params.BUS_READ_TIMEOUT_S), which is shorter than a
        12-servo reply train.
        """
        servo_ids = list(servo_ids)
        if not servo_ids:
            return {}
        request = [address, size] + servo_ids
        expected = len(servo_ids) * (6 + size)
        baud = getattr(self.port_handler, "baud", None) or 1_000_000
        budget = (expected * 10.0 / baud
                  + len(servo_ids) * SYNC_READ_GAP_S + SYNC_READ_SLACK_S)
        wanted = set(servo_ids)
        with self.port_handler.lock:
            self._send_instruction(BROADCAST_ID, INST_SYNC_READ, request)
            raw = self.port_handler.read_bytes_within(expected, budget)
            replies = self.parse_status_packets(raw, size, wanted)
            missing = len(wanted) - len(replies)
            if missing and len(raw) >= expected:
                # The byte count was reached but not every reply parsed: noise
                # ahead of the train pushed the tail past the count. Read on
                # only in this case, so a silent servo costs one wait, not two.
                extra = missing * (6 + size)
                raw += self.port_handler.read_bytes_within(
                    extra, extra * 10.0 / baud + SYNC_READ_SLACK_S)
                replies = self.parse_status_packets(raw, size, wanted)
        return replies

    def write(self, servo_id, address, data):
        """Write raw bytes at `address`. Fire-and-forget: the servos do not
        ack WRITE on this bus."""
        with self.port_handler.lock:
            self._send_instruction(servo_id, INST_WRITE, [address] + list(data))

    def sync_write(self, servo_ids, start_address, per_servo_data):
        """One SYNC WRITE: the same address range on several servos in one
        packet. per_servo_data is one equal-length byte list per servo_id."""
        data_len = len(per_servo_data[0])
        total_len = (data_len + 1) * len(servo_ids) + 4
        packet = [0xFF, 0xFF, BROADCAST_ID, total_len, INST_SYNC_WRITE, start_address, data_len]
        for servo_id, data in zip(servo_ids, per_servo_data):
            packet.append(servo_id)
            packet.extend(data)
        packet.append(self.checksum(packet[2:]))
        with self.port_handler.lock:
            if not self._gate_allows(INST_SYNC_WRITE, packet[5:-1]):
                return
            self.port_handler.write_bytes(packet)

    @staticmethod
    def pack_u16(value):
        return list(struct.pack("<H", value & 0xFFFF))

    @staticmethod
    def unpack_u16(data):
        return struct.unpack("<H", data)[0]
