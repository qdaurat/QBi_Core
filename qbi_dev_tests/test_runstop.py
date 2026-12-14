#!/usr/bin/env python3
"""Runstop tests: the button daemon and the bus-side guard. No GPIO, no
serial port, no robot, no process gets killed.

    python3 qbi_dev_tests/test_runstop.py

Covers:
  - runstop_link: the mmap state file (seqlock, restart keeps state and seq,
    a zero-filled file is never RUN) and the LEASE rule -- a missing or
    stale daemon reads as a runstop. The bus-owner record.
  - runstop_gate: what may reach the wire while stopped (reads and
    torque-off only; position writes would re-enable torque on an STS3215).
  - RunstopGuard: latch on stop or lease lapse, the torque-off broadcast and
    its read-back, the ack, and that the gate does NOT reopen until resume().
  - ButtonLogic: stop on press-down, resume on a short re-press, nothing
    between 1 and 2 s, shutdown at 2 s, a button held at boot ignored.
  - StopSupervisor: ack -> confirmed; silent owner -> kill -> broadcast;
    no owner -> broadcast at once.
  - RunstopDaemon: state file, LED patterns (1 Hz only once confirmed),
    poweroff, software trigger/clear.
  - RobotController: limp while stopped (telemetry continues), resume
    restores the previous task (stays standing), a fault blocks the resume.
"""

import os
import struct
import sys
import tempfile
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

TMP = tempfile.mkdtemp(prefix="qbi_runstop_test_")
os.environ["QBI_RUNSTOP_DIR"] = TMP          # before anything reads it

import qbi_robot_parameters as params  # noqa: E402
from qbi_runstop_daemon import runstop_params as rp  # noqa: E402
from qbi_runstop_daemon.bus_backstop import (  # noqa: E402
    BROADCAST, CONFIRMED, KILLING, WAIT_ACK, StopSupervisor)
from qbi_runstop_daemon.button_io import PRESS, RELEASE  # noqa: E402
from qbi_runstop_daemon.button_logic import (  # noqa: E402
    RESUME, SHUTDOWN, STOP, ButtonLogic)
from qbi_runstop_daemon.runstop_gate import allowed_while_stopped  # noqa: E402
from qbi_runstop_daemon.runstop_guard import RunstopGuard  # noqa: E402
from qbi_runstop_daemon.runstop_link import (  # noqa: E402
    SIZE, STATE_RUN, STATE_SHUTDOWN, STATE_STOPPED, RunstopStateReader,
    RunstopStateWriter, read_owner_record, remove_owner_record, state_path,
    write_owner_record)
from qbi_hardware.feetech.protocol_packet_handler import (  # noqa: E402
    ProtocolPacketHandler)


def fresh_dir():
    return tempfile.mkdtemp(dir=TMP)


class FakeClock:
    """Shared monotonic clock for writer and reader, in ns and s."""

    def __init__(self, t=1000.0):
        self.t = t

    def ns(self):
        return int(self.t * 1e9)

    def s(self):
        return self.t


# -- runstop_link -------------------------------------------------------------------

def test_reader_sees_what_the_writer_publishes():
    d, clock = fresh_dir(), FakeClock()
    writer = RunstopStateWriter(d, clock_ns=clock.ns)
    reader = RunstopStateReader(d, clock_ns=clock.ns)
    assert reader.permits() == (True, "")
    seq = writer.set_state(STATE_STOPPED)
    snap = reader.snapshot()
    assert snap.state == STATE_STOPPED and snap.seq == seq
    ok, why = reader.permits()
    assert not ok and "stopped" in why


def test_a_writer_paused_mid_write_is_waited_for_not_called_dead():
    """The daemon can stall a few ms between the two halves of a write
    (a thread switch); the reader must wait, not report "not running"."""
    import struct
    import threading
    d = fresh_dir()
    writer = RunstopStateWriter(d)
    reader = RunstopStateReader(d)
    assert reader.permits()[0]
    gen = struct.unpack_from("<I", writer._mm, 8)[0]
    struct.pack_into("<I", writer._mm, 8, gen + 1)          # mid-write: odd
    finish = threading.Timer(0.005, lambda: struct.pack_into("<I", writer._mm, 8, gen + 2))
    finish.start()
    ok, why = reader.permits()
    finish.join()
    assert ok, why


def test_no_daemon_means_no_torque():
    reader = RunstopStateReader(fresh_dir())
    ok, why = reader.permits()
    assert not ok and "not running" in why


def test_stale_heartbeat_means_no_torque():
    d, clock = fresh_dir(), FakeClock()
    writer = RunstopStateWriter(d, clock_ns=clock.ns)
    reader = RunstopStateReader(d, clock_ns=clock.ns)
    clock.t += rp.LEASE_S * 0.9
    assert reader.permits()[0], "inside the lease"
    clock.t += rp.LEASE_S * 0.2
    ok, why = reader.permits()
    assert not ok and "stale" in why
    writer.heartbeat()
    assert reader.permits()[0], "a renewed heartbeat restores the permit"


def test_daemon_restart_keeps_state_and_seq():
    d, clock = fresh_dir(), FakeClock()
    first = RunstopStateWriter(d, clock_ns=clock.ns)
    seq = first.set_state(STATE_STOPPED)
    first.close()
    second = RunstopStateWriter(d, clock_ns=clock.ns)
    assert second.state == STATE_STOPPED and second.seq == seq


def test_a_zero_filled_file_is_never_run():
    d = fresh_dir()
    Path(state_path(d)).write_bytes(b"\0" * SIZE)
    reader = RunstopStateReader(d)
    assert reader.snapshot() is None
    assert not reader.permits()[0]


def test_owner_record_round_trip_and_only_the_owner_removes_it():
    d = fresh_dir()
    assert write_owner_record({"pid": 4242, "acked_seq": 3}, d)
    assert read_owner_record(d)["acked_seq"] == 3
    remove_owner_record(1, d)
    assert read_owner_record(d) is not None, "someone else's pid: kept"
    remove_owner_record(4242, d)
    assert read_owner_record(d) is None


# -- runstop_gate ---------------------------------------------------------------------

def test_gate_lets_reads_and_torque_off_through():
    assert allowed_while_stopped(0x01, [])                    # ping
    assert allowed_while_stopped(0x02, [56, 15])              # read
    assert allowed_while_stopped(0x82, [56, 15, 11, 12])      # sync read
    assert allowed_while_stopped(0x03, [40, 0])               # torque off
    assert allowed_while_stopped(0x83, [40, 1, 11, 0, 12, 0])


def test_gate_blocks_anything_that_could_move_or_energise():
    assert not allowed_while_stopped(0x03, [40, 1]), "torque on"
    assert not allowed_while_stopped(0x03, [42, 0, 8]), "goal position"
    assert not allowed_while_stopped(0x03, [40, 0, 0]), "torque 0 + accel"
    assert not allowed_while_stopped(0x83, [40, 1, 11, 0, 12, 1])
    assert not allowed_while_stopped(0x83, [42, 6, 11, 0, 8, 0, 0, 0, 0])
    assert not allowed_while_stopped(0x83, [41, 7, 11, 0, 0, 8, 0, 0, 0, 0])
    for inst in (0x04, 0x05, 0x06):                            # reg/action/reset
        assert not allowed_while_stopped(inst, [40, 0])


def test_a_gated_instruction_never_reaches_the_port():
    port = FakePort()

    class Shut:
        def check(self, instruction, params):
            return False

    proto = ProtocolPacketHandler(port, gate=Shut())
    proto.write(11, 42, [0, 8])
    proto.sync_write([11], 42, [[0, 8]])
    assert port.packets == []


# -- RunstopGuard ----------------------------------------------------------------------

class FakePort:
    """Stands in for PortHandler: records packets, answers torque reads."""

    def __init__(self, torque=None, silent=()):
        self.lock = threading.RLock()
        self.baud = 250_000
        self.packets = []
        self.torque = dict(torque or {})   # id -> Torque_Enable value
        self.silent = set(silent)
        self._pending = b""

    def write_bytes(self, packet):
        packet = list(packet)
        self.packets.append(packet)
        inst, sid = packet[4], packet[2]
        if inst == 0x03 and packet[5] == 40:       # torque write
            if sid == 0xFE:
                for k in self.torque:
                    self.torque[k] = packet[6]
        if inst == 0x82:                           # sync read
            addr, size, ids = packet[5], packet[6], packet[7:-1]
            out = b""
            for i in ids:
                if i in self.silent:
                    continue
                body = [i, 3, 0, self.torque.get(i, 0)]
                out += bytes([0xFF, 0xFF] + body
                             + [ProtocolPacketHandler.checksum(body)])
            self._pending = out

    def read_bytes(self, n):
        out, self._pending = self._pending[:n], self._pending[n:]
        return out

    def read_bytes_within(self, n, budget):
        return self.read_bytes(n)


IDS = [11, 12, 13]
TORQUE_OFF_BROADCAST = [0xFF, 0xFF, 0xFE, 0x04, 0x03, 40, 0,
                        ProtocolPacketHandler.checksum([0xFE, 4, 3, 40, 0])]


def guard_rig(daemon=True, silent=()):
    d, clock = fresh_dir(), FakeClock()
    writer = RunstopStateWriter(d, clock_ns=clock.ns) if daemon else None
    port = FakePort(torque={i: 1 for i in IDS}, silent=silent)
    proto = ProtocolPacketHandler(port)
    reader = RunstopStateReader(d, clock_ns=clock.ns)
    guard = RunstopGuard(proto, "/dev/fake", servo_ids=IDS, directory=d,
                         reader=reader, verbose=False)
    proto.gate = guard
    guard.start(watch=False)
    return guard, proto, port, writer, clock, d


def positions(proto):
    proto.sync_write(IDS, 42, [[0, 8, 0, 0, 0, 0]] * 3)


def test_guard_opens_when_the_daemon_says_run():
    guard, proto, port, _w, _c, d = guard_rig()
    assert not guard.latched
    positions(proto)
    assert port.packets and port.packets[-1][4] == 0x83
    assert read_owner_record(d)["pid"] == os.getpid()


def test_guard_without_a_daemon_refuses_torque_and_makes_servos_limp():
    guard, proto, port, _w, _c, _d = guard_rig(daemon=False)
    assert guard.latched and "not running" in guard.reason
    assert TORQUE_OFF_BROADCAST in port.packets
    port.packets.clear()
    positions(proto)
    assert not any(p[4] == 0x83 for p in port.packets)


def test_stop_latches_on_the_next_write_and_sends_torque_off():
    guard, proto, port, writer, _c, _d = guard_rig()
    writer.set_state(STATE_STOPPED)
    port.packets.clear()
    positions(proto)
    assert guard.latched
    assert TORQUE_OFF_BROADCAST in port.packets
    assert not any(p[4] == 0x83 for p in port.packets), "position dropped"
    assert all(v == 0 for v in port.torque.values())
    assert guard.last_torque_off_verified is True


def test_watcher_acks_the_stop_even_when_nothing_writes():
    guard, _proto, port, writer, _c, d = guard_rig()
    seq = writer.set_state(STATE_STOPPED)
    guard.poll_once()
    record = read_owner_record(d)
    assert record["acked_seq"] == seq and record["verified"] is True
    assert TORQUE_OFF_BROADCAST in port.packets


def test_a_second_stop_is_acked_again():
    guard, _proto, _port, writer, _c, d = guard_rig()
    writer.set_state(STATE_STOPPED)
    guard.poll_once()
    writer.set_state(STATE_RUN)
    seq = writer.set_state(STATE_STOPPED)   # pressed again before resuming
    guard.poll_once()
    assert read_owner_record(d)["acked_seq"] == seq


def test_run_again_does_not_reopen_the_gate_by_itself():
    guard, proto, port, writer, _c, _d = guard_rig()
    writer.set_state(STATE_STOPPED)
    guard.poll_once()
    writer.set_state(STATE_RUN)
    guard.poll_once()
    assert guard.latched and guard.clear_to_resume
    port.packets.clear()
    positions(proto)
    assert port.packets == [], "still shut until the application resumes"
    assert guard.resume()
    positions(proto)
    assert port.packets[-1][4] == 0x83


def test_resume_is_refused_while_still_stopped():
    guard, _proto, _port, writer, _c, _d = guard_rig()
    writer.set_state(STATE_STOPPED)
    guard.poll_once()
    assert not guard.resume() and guard.latched


def test_lease_lapse_latches_the_guard():
    guard, _proto, port, _writer, clock, _d = guard_rig()
    clock.t += rp.LEASE_S + 0.1
    guard.poll_once()
    assert guard.latched and "stale" in guard.reason
    assert TORQUE_OFF_BROADCAST in port.packets


def test_a_silent_servo_still_gets_an_ack_so_nobody_is_killed():
    guard, _proto, _port, writer, _c, d = guard_rig(silent={12})
    seq = writer.set_state(STATE_STOPPED)
    guard.poll_once()
    record = read_owner_record(d)
    assert record["acked_seq"] == seq and record["verified"] is False


def test_shutdown_state_also_stops():
    guard, _proto, _port, writer, _c, _d = guard_rig()
    writer.set_state(STATE_SHUTDOWN)
    guard.poll_once()
    assert guard.latched


# -- ButtonLogic -----------------------------------------------------------------------

def logic():
    return ButtonLogic(rp.SHUTDOWN_HOLD_S, rp.RESUME_MAX_PRESS_S)


def test_press_stops_immediately():
    b = logic()
    assert b.press(10.0) == [STOP]
    assert b.release(10.2) == [], "the release of the stopping press is idle"
    assert b.stopped


def test_short_second_press_resumes_on_release():
    b = logic()
    b.press(10.0); b.release(10.2)
    assert b.press(20.0) == []
    assert b.release(20.3) == [RESUME]
    assert not b.stopped


def test_release_between_one_and_two_seconds_does_nothing():
    b = logic()
    b.press(10.0); b.release(10.2)
    b.press(20.0)
    assert b.tick(21.5) == []
    assert b.release(21.5) == []
    assert b.stopped


def test_hold_two_seconds_shuts_down_while_still_held():
    b = logic()
    assert b.press(10.0) == [STOP]
    assert b.tick(11.9) == []
    assert b.tick(12.0) == [SHUTDOWN]
    assert b.tick(12.5) == [] and b.release(13.0) == []
    assert b.press(14.0) == [], "nothing after a shutdown has started"


def test_shutdown_from_stopped_too():
    b = logic()
    b.press(10.0); b.release(10.2)
    b.press(20.0)
    assert b.tick(22.0) == [SHUTDOWN]


def test_a_missed_tick_is_settled_on_release():
    b = logic()
    b.press(10.0)
    assert b.release(12.5) == [SHUTDOWN]


def test_button_held_at_startup_is_ignored():
    b = logic()
    b.start(held=True)
    assert b.tick(100.0) == []
    assert b.release(101.0) == []
    assert b.press(110.0) == [STOP], "works normally once released"


def test_software_stop_and_clear():
    b = logic()
    assert b.software_stop() == [STOP]
    assert b.software_stop() == []
    assert b.software_clear() == [RESUME]
    assert b.software_clear() == []


# -- StopSupervisor ----------------------------------------------------------------------

class World:
    """Everything StopSupervisor touches, faked."""

    def __init__(self, record=None, alive=True, holds=True, sent=True):
        self.record = record
        self.alive_pids = {record["pid"]} if (record and alive) else set()
        self.holds = holds
        self.sent = sent
        self.killed = []
        self.torque_offs = []
        self.clock = FakeClock()

    def supervisor(self):
        return StopSupervisor(
            default_port="/dev/default", servo_ids=IDS, log=lambda m: None,
            read_owner=lambda: self.record,
            alive=lambda pid: pid in self.alive_pids,
            holds_port=lambda pid, port: self.holds,
            kill=self._kill, torque_off=self._torque_off, clock=self.clock.s)

    def _kill(self, pid):
        self.killed.append(pid)
        self.alive_pids.discard(pid)
        return True

    def _torque_off(self, port, ids):
        self.torque_offs.append(port)
        return (self.sent, True, "" if self.sent else "port busy")


def test_supervisor_confirms_on_the_owners_ack():
    w = World(record={"pid": 77, "port": "/dev/owner", "acked_seq": None})
    sup = w.supervisor()
    sup.begin(5)
    assert not sup.poll() and sup.state == WAIT_ACK
    w.record = dict(w.record, acked_seq=5, verified=True)
    assert sup.poll() and sup.state == CONFIRMED
    assert w.killed == [] and w.torque_offs == []


def test_supervisor_kills_a_silent_owner_then_broadcasts_on_its_port():
    w = World(record={"pid": 77, "port": "/dev/owner", "acked_seq": None})
    sup = w.supervisor()
    sup.begin(5)
    w.clock.t += rp.ACK_TIMEOUT_S - 0.01
    assert not sup.poll() and w.killed == []
    w.clock.t += 0.02
    sup.poll()
    assert w.killed == [77] and sup.state == KILLING
    assert sup.poll() and w.torque_offs == ["/dev/owner"]


def test_supervisor_broadcasts_at_once_with_no_owner():
    w = World(record=None)
    sup = w.supervisor()
    sup.begin(5)
    assert sup.poll() and w.torque_offs == ["/dev/default"]


def test_a_reused_pid_not_on_the_port_is_not_the_owner():
    w = World(record={"pid": 77, "port": "/dev/owner"}, holds=False)
    sup = w.supervisor()
    sup.begin(5)
    assert sup.poll() and w.killed == [], "never kill a stranger"


def test_supervisor_retries_until_a_new_owner_acks():
    w = World(record=None, sent=False)
    sup = w.supervisor()
    sup.begin(5)
    assert not sup.poll() and sup.state == BROADCAST
    w.record = {"pid": 88, "port": "/dev/owner", "acked_seq": None}
    w.alive_pids.add(88)
    assert not sup.poll() and sup.state == WAIT_ACK
    w.record = dict(w.record, acked_seq=5)
    assert sup.poll()


# -- RunstopDaemon -------------------------------------------------------------------------

class FakeLed:
    def __init__(self):
        self.pattern = None

    def solid(self):
        self.pattern = "solid"

    def blink(self, hz):
        self.pattern = f"blink {hz:g}Hz"


class FakeSupervisor:
    def __init__(self):
        self.state = "idle"
        self.how = ""
        self.confirmed = False
        self.begun = []

    def begin(self, seq):
        self.state, self.confirmed = "waiting", False
        self.begun.append(seq)

    def cancel(self):
        self.state, self.confirmed = "idle", False

    def poll(self):
        return self.confirmed


def daemon_rig():
    from qbi_runstop_daemon.qbi_runstop import RunstopDaemon
    clock = FakeClock()
    led, sup, offs = FakeLed(), FakeSupervisor(), []
    d = fresh_dir()
    daemon = RunstopDaemon(led=led, supervisor=sup, directory=d,
                           poweroff=lambda: offs.append(True),
                           clock=clock.s, logger=lambda m: None)
    reader = RunstopStateReader(d)
    return daemon, led, sup, offs, clock, reader


def test_daemon_press_publishes_stop_and_blinks_only_once_confirmed():
    daemon, led, sup, _offs, clock, reader = daemon_rig()
    daemon.step()
    assert led.pattern == "solid" and reader.permits()[0]
    daemon.events.put((PRESS, clock.t))
    daemon.step()
    assert reader.snapshot().state == STATE_STOPPED
    assert sup.begun == [daemon.writer.seq]
    assert led.pattern == "solid", "not confirmed yet: no blink"
    sup.confirmed = True
    daemon.step()
    assert led.pattern == f"blink {rp.RUNSTOP_BLINK_HZ:g}Hz"


def test_daemon_short_re_press_resumes():
    daemon, led, _sup, _offs, clock, reader = daemon_rig()
    for kind, dt in ((PRESS, 0.0), (RELEASE, 0.2), (PRESS, 3.0),
                     (RELEASE, 3.3)):
        daemon.events.put((kind, clock.t + dt))
    daemon.step()
    assert reader.snapshot().state == STATE_RUN
    assert led.pattern == "solid"


def test_daemon_hold_shuts_down_with_the_fast_blink():
    daemon, led, _sup, offs, clock, reader = daemon_rig()
    daemon.events.put((PRESS, clock.t))
    daemon.step()
    clock.t += rp.SHUTDOWN_HOLD_S
    daemon.step()
    assert offs == [True]
    assert reader.snapshot().state == STATE_SHUTDOWN
    assert led.pattern == f"blink {rp.SHUTDOWN_BLINK_HZ:g}Hz"


def test_daemon_software_trigger_and_clear():
    daemon, _led, _sup, _offs, _clock, reader = daemon_rig()
    assert daemon.request("trigger")["state"] == "stopped"
    assert reader.snapshot().state == STATE_STOPPED
    assert daemon.request("clear")["state"] == "run"
    assert "error" in daemon.request("bogus")


def test_daemon_heartbeat_keeps_the_lease():
    daemon, _led, _sup, _offs, _clock, _reader = daemon_rig()
    hb0 = struct.unpack_from("<Q", daemon.writer._mm, 16)[0]
    import time
    time.sleep(rp.HEARTBEAT_S * 1.2)
    daemon.step()
    assert struct.unpack_from("<Q", daemon.writer._mm, 16)[0] > hb0


# -- RobotController -----------------------------------------------------------------------

class RunstopDriver:
    """A fake driver with the ServoDriver runstop surface."""

    def __init__(self):
        self.servo_ids = list(params.SERVO_IDS)
        self.joint_names = params.JOINT_NAMES
        self.speed = params.SERVO_SPEED
        self.commands = []
        self.polls = 0
        self.runstopped = False
        self.runstop_clear = True
        self.runstop_reason = ""
        self.resumes = 0

    def measured_degrees(self):
        return [0.0] * 12

    def command(self, joint_degrees, speed=None, sync_time=None):
        self.commands.append(list(joint_degrees))

    def poll_group(self):
        self.polls += 1
        return []

    def relax(self):
        pass

    def sync_baseline(self, steps=None):
        return True

    def resume_after_runstop(self, measured_first=True):
        self.resumes += 1
        self.runstopped = False
        return True

    def latch_runstop(self, why):
        self.runstopped = True


def controller_with(driver):
    from qbi_behavior.qbi_controller_teleop import RobotController
    return RobotController(driver=driver, ramp_seconds=0.0, verbose=False)


def test_controller_is_limp_but_keeps_polling_while_stopped():
    driver = RunstopDriver()
    c = controller_with(driver)
    driver.runstopped, driver.runstop_clear = True, False
    for _ in range(params.SERVO_POLL_EVERY_N_TICKS * 2):
        c.step()
    assert c.runstopped and driver.commands == []
    assert driver.polls >= 2, "telemetry continues during a runstop"


def test_controller_resume_restores_the_previous_task():
    driver = RunstopDriver()
    c = controller_with(driver)
    c.gait.set_stand(True)
    driver.runstopped, driver.runstop_clear = True, False
    c.step()
    driver.runstop_clear = True
    c.step()
    assert driver.resumes == 1 and not c.runstopped
    assert c.gait.standing, "comes back standing, as it was"
    c.step()
    assert driver.commands, "commanding again"


def test_a_fault_blocks_the_runstop_resume():
    driver = RunstopDriver()
    c = controller_with(driver)
    driver.runstopped, driver.runstop_clear = True, False
    c.step()
    c.relaxed = True
    driver.runstop_clear = True
    c.step()
    assert driver.resumes == 0 and c.runstopped


def test_controller_without_runstop_support_still_runs():
    """Old fakes / a bypassed driver have no runstop attributes."""
    driver = RunstopDriver()
    for name in ("runstopped", "runstop_clear", "runstop_reason"):
        delattr(driver, name)
    c = controller_with(driver)
    c.step()
    assert driver.commands and not c.runstopped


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
