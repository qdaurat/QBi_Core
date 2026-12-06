"""The FeeTech SMS/STS wire protocol.

Packet framing (0xFF 0xFF ID LEN INST ... CHECKSUM), checksum, and the
sign-magnitude encoding FeeTech uses for signed registers (a sign-flag bit
over an N-bit magnitude, NOT two's complement -- the flag bit position
varies per register, see table.STS_SMS_SERIES_ENCODINGS_TABLE).

ProtocolPacketHandler takes a PortHandler and does full send+receive for
each instruction -- it's the layer that "speaks FeeTech" over a port. It
knows nothing about what a register *means* (that's servo_bus.py, driven by
table.py); it only knows how to phrase read/write/sync-write instructions
and parse the replies.
"""

import struct

BROADCAST_ID = 0xFE

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

# Per-servo allowance on top of the pure wire time when waiting for a SYNC
# READ's replies. Measured on QBi_PHAT V0 at 250k (2026-12-05): each servo
# leaves ~130us before its turn, and a servo that is MISSING from the bus
# costs the ones after it ~300us more while they wait out its slot. 500us
# covers both with margin.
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
        # Runstop gate (qbi_runstop_daemon.runstop_guard.RunstopGuard), or
        # None for an ungated bus. Asked before EVERY packet; a False answer
        # drops the packet. This is the lowest layer every script shares, so
        # nothing above it can get a position write past a runstop.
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
        """Read a status packet reply.

        A well-formed reply is always exactly 6 + data_len bytes, so read
        exactly that many first -- pyserial returns as soon as they arrive
        (sub-millisecond at this baud rate) instead of blocking for the full
        port timeout waiting for bytes that will never come. Only fall back
        to reading (and re-scanning for) extra bytes if that exact-size read
        didn't parse, e.g. stray noise ahead of the real header.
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

        Returns {id: (error_byte, data)}. Matched by header, id, LENGTH and
        checksum -- never by position in the stream -- so a missing servo, a
        corrupt reply or a stray byte ahead of the first header costs only the
        packet it touches, not every reply after it. The first valid packet
        per id wins.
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
        """Sends PING and returns True if the servo acked, False otherwise.

        The reply itself carries no parameters (just an ack + checksum) --
        unlike some other instructions, there's no data to return here.
        """
        with self.port_handler.lock:
            self._send_instruction(servo_id, INST_PING, [])
            reply = self._read_reply(servo_id, 0)
        return reply is not None

    def read(self, servo_id, address, size):
        """Reads `size` raw bytes starting at `address`. Returns None on failure."""
        reply = self.read_with_error(servo_id, address, size)
        return None if reply is None else reply[1]

    def read_with_error(self, servo_id, address, size):
        """Like read(), but returns (error_byte, data) so the servo's own
        error flags from the reply header are not thrown away."""
        with self.port_handler.lock:
            self._send_instruction(servo_id, INST_READ, [address, size])
            return self._read_reply_with_error(servo_id, size)

    def sync_read(self, servo_ids, address, size):
        """One SYNC READ: every servo in servo_ids replies, in list order,
        with `size` bytes from `address`.

        Returns {id: (error_byte, data)} for the servos that answered. A
        servo that did not answer is simply ABSENT -- measured on the real
        bus, the servos after a missing one still reply (a little later), so
        one dead servo or connector costs exactly its own entry.

        Bounded wait: the replies' wire time plus a per-servo allowance (see
        SYNC_READ_GAP_S). A plain read would stop at the port's own timeout
        (params.BUS_READ_TIMEOUT_S, 5ms), which is shorter than a full
        12-servo reply train and would silently truncate it.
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
                # The byte count was reached but not every reply parsed:
                # something ahead of the train (noise, a stray byte) pushed
                # the tail past the count. Read on for the missing replies'
                # worth -- only in this case, so a genuinely silent servo
                # still costs one wait, not two.
                extra = missing * (6 + size)
                raw += self.port_handler.read_bytes_within(
                    extra, extra * 10.0 / baud + SYNC_READ_SLACK_S)
                replies = self.parse_status_packets(raw, size, wanted)
        return replies

    def write(self, servo_id, address, data):
        """Writes raw bytes starting at `address`. Fire-and-forget: servos on
        this bus aren't configured to ack WRITE instructions, so there's
        nothing to confirm."""
        with self.port_handler.lock:
            self._send_instruction(servo_id, INST_WRITE, [address] + list(data))

    def sync_write(self, servo_ids, start_address, per_servo_data):
        """One SYNC WRITE instruction, writing the same address range on
        multiple servos in a single bus transaction. per_servo_data is a
        list of byte-lists, one per servo_id, all the same length."""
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
