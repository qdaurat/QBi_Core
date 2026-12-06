#!/usr/bin/env python3
"""RPLidar C1 decoder and map checks. No lidar needed.

    python3 qbi_dev_tests/test_lidar.py

Capsules are built by hand from the byte layout in SLAMTEC's SDK, so these pin
the protocol itself: a wrong checksum nibble or angle scale would otherwise
just look like a noisy room.
"""

import math
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_hardware.lidar.occupancy_map import OccupancyMap  # noqa: E402
from qbi_hardware.lidar.protocol import (  # noqa: E402
    CAPSULE_SIZE, CapsuleDecoder, express_scan, packet, parse_descriptor)
from qbi_hardware.lidar.rplidar_c1 import LidarScan  # noqa: E402


def capsule(start_deg, dists, restart=False):
    angle = int(round(start_deg * 64)) & 0x7FFF
    if restart:
        angle |= 0x8000
    body = struct.pack("<H40H", angle, *dists)
    checksum = 0
    for byte in body:
        checksum ^= byte
    return bytes((0xA0 | (checksum & 0xF), 0x50 | (checksum >> 4))) + body


def stream(turns=3, per_turn=12, dist=1000):
    """Whole revolutions of capsules, each `360 / per_turn` degrees wide."""
    step = 360.0 / per_turn
    return b"".join(capsule((i * step) % 360, [dist] * 40)
                    for i in range(turns * per_turn + 1))


def test_commands_match_the_sdk_framing():
    assert packet(0x25) == b"\xA5\x25"
    # 0xA5 ^ 0x82 ^ 5 ^ 1 ^ 0 ^ 0 ^ 0 ^ 0 = 0x23
    assert express_scan(1) == bytes((0xA5, 0x82, 5, 1, 0, 0, 0, 0, 0x23))


def test_the_descriptor_gives_length_and_type():
    assert parse_descriptor(bytes((0xA5, 0x5A, 84, 0, 0, 0x40, 0x85))) == (84, 0x85)
    assert parse_descriptor(b"\x00" * 7) is None
    assert parse_descriptor(b"\xA5") is None


def test_a_capsule_is_84_bytes():
    assert len(capsule(0.0, [0] * 40)) == CAPSULE_SIZE


def test_angles_interpolate_towards_the_next_capsule():
    d = CapsuleDecoder()
    turns = d.feed(stream())
    assert len(turns) >= 1, "no revolution came out"
    angles, dists = turns[0]
    assert len(angles) == 12 * 40, len(angles)
    assert np.allclose(np.diff(angles), 360 / (12 * 40), atol=0.02)
    assert np.all(dists == 1000)


def test_the_first_partial_turn_is_dropped():
    data = b"".join(capsule(180 + i * 30, [500] * 40) for i in range(5))
    assert CapsuleDecoder().feed(data) == []


def test_bytes_split_at_any_point_decode_the_same():
    data = stream()
    whole = CapsuleDecoder().feed(data)
    d, split = CapsuleDecoder(), []
    for i in range(0, len(data), 37):
        split += d.feed(data[i:i + 37])
    assert len(split) == len(whole)
    assert all(np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])
               for a, b in zip(whole, split))


def test_a_corrupt_capsule_is_rejected_and_the_stream_recovers():
    data = bytearray(stream(turns=4))
    data[CAPSULE_SIZE * 20 + 10] ^= 0xFF
    d = CapsuleDecoder()
    turns = d.feed(bytes(data))
    assert d.bad_capsules >= 1, "the checksum did not catch it"
    assert len(turns) >= 2, "never recovered"
    assert all(np.all(t[1] == 1000) for t in turns), "corrupt distance leaked out"


def test_garbage_before_the_stream_is_skipped():
    d = CapsuleDecoder()
    assert len(d.feed(b"\x11\xA3\x07garbage" + stream())) >= 1


def test_a_scan_restart_does_not_interpolate_across_the_gap():
    d = CapsuleDecoder()
    data = stream(turns=2) + capsule(5.0, [700] * 40, restart=True) + stream(turns=2)
    for angles, _ in d.feed(data):
        assert np.all(np.diff(angles) < 40), "interpolated across the restart"


def scan_at(angles_deg, range_m):
    a = np.radians(np.asarray(angles_deg, dtype=float))
    return LidarScan(a, np.full(len(a), range_m), len(a), 10.0, 0.0, 0)


def test_points_follow_the_robot_frame():
    x, y = scan_at([0.0, 90.0], 2.0).points().T
    assert math.isclose(x[0], 2.0) and abs(y[0]) < 1e-9, "0 rad is forward"
    assert abs(x[1]) < 1e-9 and math.isclose(y[1], 2.0), "+90 deg is LEFT"


def test_a_wall_ahead_marks_the_hit_and_clears_the_way():
    m = OccupancyMap(size_m=8.0, cell_m=0.05)
    for _ in range(5):
        m.integrate(np.array([0.0]), np.array([2.0]))
    hit = m.world_to_cell(np.array([2.0]), np.array([0.0]))
    mid = m.world_to_cell(np.array([1.0]), np.array([0.0]))
    assert m.grid[hit[0][0], hit[1][0]] > 1.0, "the wall did not register"
    assert m.grid[mid[0][0], mid[1][0]] < -1.0, "the free path did not clear"


def test_a_person_who_leaves_fades_from_the_map():
    m = OccupancyMap(size_m=8.0, cell_m=0.05)
    m.integrate(np.array([0.0]), np.array([1.0]))
    r, c = m.world_to_cell(np.array([1.0]), np.array([0.0]))
    assert m.grid[r[0], c[0]] > 0
    for _ in range(8):
        m.integrate(np.array([0.0]), np.array([3.0]))
    assert m.grid[r[0], c[0]] < 0, "the old hit never cleared"


def test_beams_past_the_edge_of_the_map_do_not_crash():
    m = OccupancyMap(size_m=4.0, cell_m=0.05)
    m.integrate(np.radians([0.0, 45.0, 170.0]), np.array([30.0, 12.0, 25.0]))
    assert m.scans == 1


def test_forward_is_up_and_left_is_left_in_the_picture():
    m = OccupancyMap(size_m=8.0, cell_m=0.05)
    image = m.render(scan_at([0.0, 90.0], 2.0), size_px=400)
    red = (image[:, :, 2] > 200) & (image[:, :, 0] < 80)
    rows, cols = np.nonzero(red)
    assert rows.min() < 120, "the forward point should be near the top"
    assert cols.min() < 120, "the left point should be on the left"


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    passed = 0
    for test in tests:
        try:
            test()
        except AssertionError as exc:
            print(f"  FAIL  {test.__name__}\n        {exc}")
        except Exception as exc:  # noqa: BLE001 - report, don't hide
            print(f"  ERROR {test.__name__}\n        {type(exc).__name__}: {exc}")
        else:
            print(f"  PASS  {test.__name__}")
            passed += 1
    print(f"\n{passed}/{len(tests)} passed.")
    return 0 if passed == len(tests) else 1


if __name__ == "__main__":
    sys.exit(main())
