#!/usr/bin/env python3
"""Sync-read and servo telemetry tests. No serial port, no robot.

    python3 qbi_dev_tests/test_sync_read.py

Covers the path from bytes on the wire to a row in the CSV:
  - ProtocolPacketHandler.sync_read: the request it sends, and parsing the
    reply train when every servo answers, when one is missing (first,
    middle, last), when one is corrupt, with noise ahead of it, and when the
    tail is cut off. Replies are matched by id and checksum, never by
    position, so one bad reply must cost only itself.
  - PortHandler.read_bytes_within: returns early when everything is in, and
    returns what it has when it is not.
  - FeetechQBi.read_states / read_state: decoding, including the reply
    header's error byte, which used to be thrown away.
  - ServoDriver.poll_group / read_all_states: chain rotation, the cache, a
    bus error coming back as "all missing" instead of an exception.
  - ServoLog and the qbi_servo_status table.

The reply bytes used for decoding are a real reply from servo 11 on the
PHAT (2026-12-05): position 2030, 7.3 V, 26 C, no faults.
"""

import csv
import sys
import tempfile
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_hardware.feetech.protocol_packet_handler import (  # noqa: E402
    BROADCAST_ID, INST_SYNC_READ, ProtocolPacketHandler)
from qbi_hardware.feetech.port_handler import PortHandler  # noqa: E402
from qbi_hardware.feetech.bus_direction import NullDirection  # noqa: E402
from qbi_hardware.feetech.servo_bus import FeetechQBi, ServoState  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

# Real 15-byte state block from servo 11 (addr 56..70).
SERVO_11_BLOCK = bytes.fromhex("ee07000000004 91a000000ee070000".replace(" ", ""))
STATE_ADDR, STATE_LEN = 56, 15


def status_packet(servo_id, data, error=0):
    """A servo's reply: FF FF ID LEN ERR DATA... CHK."""
    body = [servo_id, len(data) + 2, error] + list(data)
    return bytes([0xFF, 0xFF] + body + [ProtocolPacketHandler.checksum(body)])


class FakePort:
    """Stands in for PortHandler: records what is written, plays back a
    scripted reply train."""

    def __init__(self, reply=b"", baud=250_000):
        self.lock = threading.RLock()
        self.baud = baud
        self.reply = reply
        self.written = []
        self.budgets = []

    def write_bytes(self, packet):
        self.written.append(bytes(packet))

    def read_bytes(self, n):
        chunk, self.reply = self.reply[:n], self.reply[n:]
        return chunk

    def read_bytes_within(self, n, budget_s):
        self.budgets.append((n, budget_s))
        return self.read_bytes(n)


def block_for(servo_id):
    """A distinct but valid state block per servo: position = id * 10."""
    block = bytearray(SERVO_11_BLOCK)
    block[0:2] = (servo_id * 10).to_bytes(2, "little")
    return bytes(block)


def train(ids, skip=(), corrupt=(), errors=None):
    errors = errors or {}
    out = b""
    for sid in ids:
        if sid in skip:
            continue
        packet = bytearray(status_packet(sid, block_for(sid), errors.get(sid, 0)))
        if sid in corrupt:
            packet[-1] ^= 0xFF
        out += bytes(packet)
    return out


IDS = [11, 12, 13]


def sync_read(reply, ids=IDS):
    port = FakePort(reply)
    result = ProtocolPacketHandler(port).sync_read(ids, STATE_ADDR, STATE_LEN)
    return result, port


# -- the request --------------------------------------------------------------

def test_request_is_one_broadcast_sync_read_listing_every_id():
    _, port = sync_read(train(IDS))
    assert len(port.written) == 1, "a sync-read is ONE request"
    pkt = port.written[0]
    assert list(pkt[:5]) == [0xFF, 0xFF, BROADCAST_ID, len(IDS) + 4, INST_SYNC_READ]
    assert list(pkt[5:7]) == [STATE_ADDR, STATE_LEN]
    assert list(pkt[7:-1]) == IDS
    assert pkt[-1] == ProtocolPacketHandler.checksum(list(pkt[2:-1]))


def test_empty_id_list_sends_nothing():
    result, port = sync_read(b"", ids=[])
    assert result == {} and port.written == []


def test_wait_budget_covers_the_reply_train_but_not_the_tick():
    _, port = sync_read(train(IDS))
    n, budget = port.budgets[0]
    assert n == len(IDS) * (6 + STATE_LEN)
    wire = n * 10 / 250_000
    assert budget > wire, f"budget {budget*1e3:.1f}ms < wire time {wire*1e3:.1f}ms"
    assert budget < 0.010, (f"a 3-servo poll may wait {budget*1e3:.1f}ms -- too "
                            f"much of a 20ms tick")


# -- parsing the reply train --------------------------------------------------

def test_all_replies_parse():
    result, _ = sync_read(train(IDS))
    assert sorted(result) == IDS
    for sid in IDS:
        err, data = result[sid]
        assert err == 0 and data == block_for(sid)


def test_a_missing_servo_costs_only_itself():
    for missing in IDS:
        result, _ = sync_read(train(IDS, skip={missing}))
        assert sorted(result) == [s for s in IDS if s != missing], (
            f"with {missing} missing got {sorted(result)}")


def test_a_corrupt_reply_costs_only_itself():
    result, _ = sync_read(train(IDS, corrupt={12}))
    assert sorted(result) == [11, 13]
    assert result[13][1] == block_for(13), "the reply after a bad one shifted"


def test_noise_before_the_first_reply_is_skipped():
    result, _ = sync_read(b"\x00\xff\x12" + train(IDS))
    assert sorted(result) == IDS


def test_a_truncated_tail_keeps_the_complete_replies():
    full = train(IDS)
    result, _ = sync_read(full[:-5])
    assert sorted(result) == [11, 12]


def test_unrequested_ids_and_wrong_lengths_are_ignored():
    stray = status_packet(99, block_for(99))
    short = status_packet(13, block_for(13)[:4])     # wrong LEN for this read
    result, _ = sync_read(stray + train([11, 12]) + short)
    assert sorted(result) == [11, 12]


def test_reply_error_byte_is_kept():
    result, _ = sync_read(train(IDS, errors={12: 0x20}))
    assert result[12][0] == 0x20 and result[11][0] == 0


# -- PortHandler's bounded read -----------------------------------------------

class TrickleSerial:
    """A serial port with no file descriptor that hands out `chunks` one per
    read. Exercises read_bytes_within's fallback path."""

    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.in_waiting = 0

    def read(self, n):
        return self.chunks.pop(0)[:n] if self.chunks else b""

    def fileno(self):
        raise AttributeError("no fd")


def port_with(serial):
    ph = PortHandler(port="fake", direction=NullDirection())
    ph.ser = serial
    return ph


def test_bounded_read_returns_once_everything_is_in():
    ph = port_with(TrickleSerial([b"abc", b"def", b"never-read"]))
    assert ph.read_bytes_within(6, 0.05) == b"abcdef"


def test_bounded_read_returns_what_arrived_on_timeout():
    ph = port_with(TrickleSerial([b"abc"]))
    assert ph.read_bytes_within(10, 0.02) == b"abc"


# -- decoding into ServoState -------------------------------------------------

def bus_with(reply):
    bus = FeetechQBi(port="fake", direction=NullDirection())
    bus._protocol = ProtocolPacketHandler(FakePort(reply))
    return bus


def test_real_servo_block_decodes():
    bus = bus_with(status_packet(11, SERVO_11_BLOCK))
    (state,) = bus.read_states([11])
    assert state.position == 2030
    assert state.voltage == 7.3
    assert state.temperature == 26
    assert state.status == 0 and state.reply_error == 0 and state.faults == []


def test_read_states_aligns_with_ids_and_marks_missing_none():
    bus = bus_with(train(IDS, skip={12}))
    states = bus.read_states(IDS)
    assert [s is None for s in states] == [False, True, False]
    assert states[2].position == 130


def test_reply_error_shows_up_as_a_fault():
    bus = bus_with(train(IDS, errors={13: 0x04}))
    states = bus.read_states(IDS)
    assert states[2].faults == ["overtemperature"], states[2].faults
    assert states[0].faults == []


def test_single_read_state_keeps_the_reply_error_too():
    bus = bus_with(status_packet(11, SERVO_11_BLOCK, error=0x08))
    state = bus.read_state(11)
    assert state.reply_error == 0x08 and "overcurrent" in state.faults


# -- ServoDriver --------------------------------------------------------------

def make_state(position=2048, temperature=30):
    return ServoState(position=position, velocity=0, load=0, voltage=7.4,
                      temperature=temperature)


class FakeBus:
    def __init__(self, silent=(), explode=False):
        self.silent = set(silent)
        self.explode = explode
        self.sync_calls = []
        self.single_calls = []

    def read_states(self, ids):
        self.sync_calls.append(list(ids))
        if self.explode:
            raise OSError("bus gone")
        return [None if sid in self.silent else make_state(sid) for sid in ids]

    def read_state(self, sid):
        self.single_calls.append(sid)
        return None if sid in self.silent else make_state(sid)


def driver_with(bus):
    from qbi_hardware.servo_driver import ServoDriver
    driver = ServoDriver(port="/dev/null-fake", verbose=False)
    driver.bus = bus
    return driver


def test_poll_group_rotates_through_the_chains():
    bus = FakeBus()
    driver = driver_with(bus)
    seen = []
    for _ in range(len(params.SERVO_CHAINS) * 2):
        seen.append([i for i, _ in driver.poll_group()])
    chains = [list(c) for c in params.SERVO_CHAINS.values()]
    assert seen == chains * 2, seen
    assert bus.sync_calls[0] == [params.SERVO_IDS[i] for i in chains[0]]


def test_poll_group_returns_fresh_none_but_keeps_the_cache():
    bus = FakeBus()
    driver = driver_with(bus)
    driver.poll_group()                          # FL answers, cache filled
    bus.silent = {params.SERVO_IDS[0]}
    for _ in range(len(params.SERVO_CHAINS) - 1):
        driver.poll_group()
    samples = dict(driver.poll_group())          # FL again, first servo silent
    assert samples[0] is None, "a missed read must come back None, not stale"
    assert driver.cached_states()[0] is not None, "cache kept last-known-good"


def test_poll_group_turns_a_bus_error_into_all_missing():
    driver = driver_with(FakeBus(explode=True))
    samples = driver.poll_group()
    assert samples and all(state is None for _, state in samples)


def test_read_all_states_retries_only_the_missing_servos():
    silent = params.SERVO_IDS[4]
    bus = FakeBus(silent={silent})
    driver = driver_with(bus)
    states = driver.read_all_states()
    assert len(bus.sync_calls) == 1, "all twelve in ONE sync-read"
    assert bus.single_calls == [silent]
    assert states[4] is None and all(s is not None for i, s in enumerate(states) if i != 4)


def test_read_all_states_without_retry_reports_the_raw_result():
    bus = FakeBus(silent={params.SERVO_IDS[0]})
    driver = driver_with(bus)
    driver.read_all_states(retry_missing=False)
    assert bus.single_calls == []


# -- ServoLog -----------------------------------------------------------------

def test_servo_log_writes_ok_and_failed_rows():
    from qbi_monitor.servo_log import COLUMNS, ServoLog
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "servos.csv"
        log = ServoLog(path, params.JOINT_NAMES, params.SERVO_IDS,
                       to_degrees=lambda i, steps: steps / 10.0)
        log.write(0, make_state(position=200), tick=4, commanded_deg=25.0)
        log.write(1, None, tick=4, commanded_deg=10.0)
        log.close()
        rows = list(csv.DictReader(open(path)))
    assert list(rows[0]) == COLUMNS
    good, bad = rows
    assert good["ok"] == "1" and good["id"] == str(params.SERVO_IDS[0])
    assert float(good["measured_deg"]) == 20.0
    assert float(good["error_deg"]) == 5.0, "commanded - measured"
    assert bad["ok"] == "0" and bad["temperature_c"] == "" and bad["joint"] == params.JOINT_NAMES[1]


# -- the status table ---------------------------------------------------------

def test_status_table_flags_a_silent_chain():
    from qbi_monitor.qbi_servo_status import StatusTable
    table = StatusTable(params.JOINT_NAMES, params.SERVO_IDS,
                        lambda i, steps: 0.0, chains=params.SERVO_CHAINS,
                        color=False)
    fl = set(params.SERVO_CHAINS["FL"])
    for t in range(40):
        table.update([None if i in fl else make_state() for i in range(12)],
                     now=float(t))
    text = table.render(now=40.0)
    assert "whole FL chain" in text, text
    assert text.count("<- no reply") == 3, text
    assert "9/12 answered" in text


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
