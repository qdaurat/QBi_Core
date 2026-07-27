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
INST_SYNC_WRITE = 0x83


def sign_magnitude_decode(raw, bitlen):
    if raw & (1 << bitlen):
        return -(raw & ~(1 << bitlen))
    return raw


def sign_magnitude_encode(value, bitlen):
    if value < 0:
        return (-value) | (1 << bitlen)
    return value


class ProtocolPacketHandler:
    def __init__(self, port_handler):
        self.port_handler = port_handler

    @staticmethod
    def checksum(data):
        return (~(sum(data) & 0xFF)) & 0xFF

    def _send_instruction(self, servo_id, instruction, params):
        length = len(params) + 2
        packet = [0xFF, 0xFF, servo_id, length, instruction] + list(params)
        packet.append(self.checksum(packet[2:]))
        self.port_handler.write_bytes(packet)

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
        raw = self.port_handler.read_bytes(exact_len)
        packet = self._parse_reply(raw, expected_id, data_len)
        if packet is not None or len(raw) < exact_len:
            return packet
        raw += self.port_handler.read_bytes(extra_read)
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
                if self.checksum(packet[2:-1]) != packet[-1]:
                    continue
                return bytes(packet[5 : 5 + data_len])
        return None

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
        with self.port_handler.lock:
            self._send_instruction(servo_id, INST_READ, [address, size])
            return self._read_reply(servo_id, size)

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
            self.port_handler.write_bytes(packet)

    @staticmethod
    def pack_u16(value):
        return list(struct.pack("<H", value & 0xFFFF))

    @staticmethod
    def unpack_u16(data):
        return struct.unpack("<H", data)[0]
