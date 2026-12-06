"""RPLidar C1 wire protocol: packets out, revolutions in. Pure, no I/O.

Written from SLAMTEC's official SDK (github.com/Slamtec/rplidar_sdk, v2.1.0,
sl_lidar_cmd.h and handler_capsules.cpp). The C1's typical mode, DenseBoost,
streams 84-byte "dense capsules":

    byte 0     0xA_ | checksum low nibble
    byte 1     0x5_ | checksum high nibble
    bytes 2-3  start angle, degrees * 64; bit 15 = "scan restarted"
    bytes 4-83 40 distances, uint16 mm (0 = no return)

A capsule only states where it STARTED, so its 40 angles are interpolated
towards the start of the NEXT one -- each capsule is held until its successor
arrives. Decoding is done on whole batches with numpy, because per-sample
Python at 5000 samples/s would cost more than everything else here.
"""

import struct

import numpy as np

SYNC = 0xA5
CMD_STOP = 0x25
CMD_GET_INFO = 0x50
CMD_GET_HEALTH = 0x52
CMD_EXPRESS_SCAN = 0x82

DESCRIPTOR_SIZE = 7
ANSWER_DENSE_CAPSULE = 0x85
CAPSULE_SIZE = 84
SAMPLES_PER_CAPSULE = 40

# The SDK's sanity limit: a capsule spanning more than this is a glitch.
MAX_CAPSULE_SPAN_DEG = 288.0

_CAPSULE = np.dtype([("sync1", "u1"), ("sync2", "u1"), ("angle", "<u2"),
                     ("dist", "<u2", (SAMPLES_PER_CAPSULE,))])
_FRACTIONS = np.arange(SAMPLES_PER_CAPSULE) / SAMPLES_PER_CAPSULE


def packet(command, payload=b""):
    """A command, with the length and XOR checksum if it carries a payload."""
    if not payload:
        return bytes((SYNC, command))
    body = bytes((SYNC, command, len(payload))) + payload
    checksum = 0
    for byte in body:
        checksum ^= byte
    return body + bytes((checksum,))


def express_scan(mode):
    return packet(CMD_EXPRESS_SCAN, struct.pack("<BHH", mode, 0, 0))


def parse_descriptor(raw):
    """(payload length, answer type) of a response descriptor, or None."""
    if len(raw) != DESCRIPTOR_SIZE or raw[0] != 0xA5 or raw[1] != 0x5A:
        return None
    return struct.unpack("<I", raw[2:6])[0] & 0x3FFFFFFF, raw[6]


class CapsuleDecoder:
    """Feed it raw bytes; it returns finished revolutions.

    Each revolution is (angles_deg, distances_mm), in the lidar's own frame:
    angle grows CLOCKWISE seen from above. The first partial turn is dropped.
    """

    def __init__(self):
        self._buffer = bytearray()
        self._held = None            # (start_deg, distances) awaiting its successor
        self._angles = np.empty(0)
        self._dists = np.empty(0, dtype=np.uint16)
        self._seen_wrap = False
        self.capsules = 0
        self.bad_capsules = 0

    def feed(self, data):
        self._buffer += data
        turns = []
        while len(self._buffer) >= CAPSULE_SIZE:
            good, used = self._take_valid_run()
            if good is not None:
                turns += self._accept(good)
            del self._buffer[:used]
        return turns

    def _take_valid_run(self):
        """(capsules, bytes consumed) from the head of the buffer."""
        count = len(self._buffer) // CAPSULE_SIZE
        raw = np.frombuffer(self._buffer, np.uint8, count * CAPSULE_SIZE)
        rows = raw.reshape(count, CAPSULE_SIZE).copy()
        checksum = np.bitwise_xor.reduce(rows[:, 2:], axis=1)
        del raw                      # release the view so the buffer can shrink
        ok = ((rows[:, 0] >> 4 == 0xA) & (rows[:, 1] >> 4 == 0x5)
              & (checksum == ((rows[:, 0] & 0xF) | (rows[:, 1] << 4))))
        run = count if ok.all() else int(np.argmin(ok))
        if run:
            return rows[:run].view(_CAPSULE).reshape(run), run * CAPSULE_SIZE
        # Out of step: skip to the next byte that could start a capsule.
        self.bad_capsules += 1
        self._held = None
        skip = next((i for i in range(1, len(self._buffer))
                     if self._buffer[i] >> 4 == 0xA), len(self._buffer))
        return None, skip

    def _accept(self, capsules):
        self.capsules += len(capsules)
        starts = (capsules["angle"] & 0x7FFF) / 64.0
        restarted = (capsules["angle"] & 0x8000) != 0
        dists = capsules["dist"]
        if self._held is not None:
            starts = np.concatenate(([self._held[0]], starts))
            dists = np.concatenate((self._held[1][None], dists))
            restarted = np.concatenate(([False], restarted))
        self._held = (float(starts[-1]), dists[-1].copy())
        if len(starts) < 2:
            return []

        span = (starts[1:] - starts[:-1]) % 360.0
        keep = (span > 0) & (span <= MAX_CAPSULE_SPAN_DEG) & ~restarted[1:]
        angles = (starts[:-1][keep, None]
                  + span[keep, None] * _FRACTIONS) % 360.0
        return self._split_turns(angles.ravel(), dists[:-1][keep].ravel())

    def _split_turns(self, angles, dists):
        self._angles = np.concatenate((self._angles, angles))
        self._dists = np.concatenate((self._dists, dists))
        wraps = np.flatnonzero(np.diff(self._angles) < -180.0) + 1
        turns = []
        begin = 0
        for end in wraps:
            if self._seen_wrap:
                turns.append((self._angles[begin:end], self._dists[begin:end]))
            self._seen_wrap = True
            begin = end
        self._angles, self._dists = self._angles[begin:], self._dists[begin:]
        return turns
