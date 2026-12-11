#!/usr/bin/env python3
"""qbi_feetech_id_and_zero_set against a simulated servo. No bus, no servo.

    python3 qbi_dev_tests/test_factory_id_setup.py

What is pinned: the bus is scanned at 250k AND the factory 1M, with no flag
to remember; a factory-fresh servo (ID 1, 1M) is moved to its ID and 250k
with writes only -- replies at 1M are flaky over the PHAT, and a check ping
that missed there once reported a failed ID write that had in fact worked
(2026-12-10) -- then everything is checked at 250k; at 1M over the PHAT the
release margin moves into 1M's window; the ID and baud are always written
again at 250k after unlocking, so a value that only lived until power-off
gets saved; more than one servo across both bauds is refused.
"""

import builtins
import contextlib
import io
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import qbi_factory_setup.qbi_feetech_id_and_zero_set as setup  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402
from qbi_hardware.feetech import table  # noqa: E402
from qbi_hardware.feetech.port_handler import PortHandler  # noqa: E402

CODES = table.STS_SMS_SERIES_BAUDRATE_TABLE
BAUD_OF_CODE = {code: baud for baud, code in CODES.items()}
BUS = params.BAUD_RATE
FACTORY = 1_000_000
KNEE_ID = params.SERVO_IDS[params.JOINT_NAMES.index("fl_knee")]


class Servo:
    """One physical servo. `id`/`baud` are live; `saved_*` survive power-off
    and only follow a write made while the EEPROM is unlocked."""

    def __init__(self, servo_id=1, baud=FACTORY, locked=False,
                 ignores_baud_write=False, flaky_1m=True):
        self.id = self.saved_id = servo_id
        self.baud = self.saved_baud = baud
        self.locked = locked
        self.ignores_baud_write = ignores_baud_write
        self.flaky_1m = flaky_1m
        self.goals, self.torque = [], None
        self._replies_1m = 0

    def power_cycle(self):
        self.id, self.baud = self.saved_id, self.saved_baud


class FakeDriver:
    servos = []                     # everything on the bus
    opened = []                     # (baud, margin) per open()

    class _Direction:
        echoes = True               # the PHAT

    def __init__(self, port, baud):
        self.baud = baud
        self.port = type("Port", (), {})()
        self.port.direction = self._Direction()
        self.port.TIMED_RELEASE_MARGIN_US = PortHandler.TIMED_RELEASE_MARGIN_US
        self.is_open = False

    def open(self):
        self.is_open = True
        FakeDriver.opened.append((self.baud, self.port.TIMED_RELEASE_MARGIN_US))

    def close(self):
        self.is_open = False

    def _target(self, servo_id):
        """The servo a packet to servo_id reaches, if any (writes)."""
        if not self.is_open:
            return None
        if self.baud == FACTORY and self.port.direction.echoes:
            if not -15 <= self.port.TIMED_RELEASE_MARGIN_US <= 0:
                return None         # the measured 1M window over the PHAT
        for s in self.servos:
            if s.id == servo_id and s.baud == self.baud:
                return s
        return None

    def _replies(self, servo_id):
        """The servo whose REPLY we get back, if any (pings, reads)."""
        s = self._target(servo_id)
        if s is not None and self.baud == FACTORY and s.flaky_1m:
            s._replies_1m += 1
            if s._replies_1m % 3 == 0:   # every third reply at 1M is lost
                return None
        return s

    def ping(self, servo_id):
        return 777 if self._replies(servo_id) else None

    def scan(self, id_range):
        return [i for i in id_range if self._replies(i)]

    def write_reg(self, servo_id, name, value):
        s = self._target(servo_id)
        if s is None:
            return
        if name == "ID":
            s.id = value
            if not s.locked:
                s.saved_id = value
        elif name == "Baud_Rate" and not s.ignores_baud_write:
            s.baud = BAUD_OF_CODE[value]
            if not s.locked:
                s.saved_baud = s.baud
        elif name == "Lock":
            s.locked = bool(value)
        elif name == "Torque_Enable":
            s.torque = value

    def set_eeprom_lock(self, servo_id, locked):
        self.write_reg(servo_id, "Lock", 1 if locked else 0)

    def get_position_limits(self, servo_id):
        return (0, 4095) if self._replies(servo_id) else (None, None)

    def sync_write_positions(self, ids, steps, speed=0):
        s = self._target(ids[0])
        if s is not None:
            s.goals.append(steps[0])

    def read_state(self, servo_id):
        s = self._replies(servo_id)
        return None if s is None else type("State", (), {"position": s.goals[-1]})()

    def sync_write_torque(self, servo_id, enabled):
        self.write_reg(servo_id, "Torque_Enable", 1 if enabled else 0)


def run(argv, *servos, echoes=True):
    FakeDriver.servos, FakeDriver.opened = list(servos), []
    FakeDriver._Direction.echoes = echoes
    real = setup.FeetechQBi, builtins.input, setup.time.sleep
    setup.FeetechQBi = FakeDriver
    builtins.input = lambda prompt="": "y"        # smooth sweep; horn attached
    setup.time.sleep = lambda s: None
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            code = setup.main(argv)
    finally:
        setup.FeetechQBi, builtins.input, setup.time.sleep = real
        FakeDriver._Direction.echoes = True
    return code, out.getvalue()


def assert_done(servo, code, out, want_id=KNEE_ID):
    assert code == 0, out
    servo.power_cycle()
    assert (servo.id, servo.baud) == (want_id, BUS), \
        f"after power-off: id {servo.id} baud {servo.baud}\n{out}"
    assert servo.locked, "EEPROM must be locked at the end"
    assert servo.goals[-1] == 2048, servo.goals
    assert servo.torque == 0, "torque released on the way out"


def test_a_new_servo_needs_no_flag():
    servo = Servo()                                  # factory: ID 1 at 1M
    code, out = run(["--joint", "fl_knee"], servo)
    assert_done(servo, code, out)


def test_flaky_1m_replies_do_not_fail_a_move_that_worked():
    """The 2026-12-10 run: the ID write took, the check ping at 1M missed.
    Every third reply at 1M is lost here; nothing may depend on one."""
    for offset in range(3):                          # lose a different reply each time
        servo = Servo()
        servo._replies_1m = offset
        code, out = run(["--joint", "fl_knee"], servo)
        assert_done(servo, code, out)


def test_the_servo_left_at_id_12_on_1m_is_finished_off():
    """Where the 2026-12-10 run left fl_hip_fe: ID written, still at 1M."""
    servo = Servo(servo_id=12)
    code, out = run(["--joint", "fl_hip_fe"], servo)
    assert_done(servo, code, out, want_id=12)


def test_1m_over_the_phat_uses_the_1m_margin_and_250k_the_normal_one():
    run(["--joint", "fl_knee"], Servo())
    margins = {baud: m for baud, m in FakeDriver.opened}
    assert margins[FACTORY] == PortHandler.MARGIN_AT_1M_US, FakeDriver.opened
    assert margins[BUS] == PortHandler.TIMED_RELEASE_MARGIN_US, FakeDriver.opened


def test_the_usb_adapter_keeps_its_margin_at_1m():
    servo = Servo()
    code, out = run(["--joint", "fl_knee"], servo, echoes=False)
    assert code == 0, out
    assert all(m == PortHandler.TIMED_RELEASE_MARGIN_US for _, m in FakeDriver.opened)


def test_an_id_write_that_misses_at_1m_still_lands_the_servo_on_250k():
    """The baud write goes to the old ID too, so the servo always moves; the
    ID is then written at 250k, where it can be checked."""
    servo = Servo()
    real_write = FakeDriver.write_reg

    def drop_first_id_write(self, servo_id, name, value):
        if name == "ID" and self.baud == FACTORY:
            return                                   # lost on the wire
        real_write(self, servo_id, name, value)

    FakeDriver.write_reg = drop_first_id_write
    try:
        code, out = run(["--joint", "fl_knee"], servo)
    finally:
        FakeDriver.write_reg = real_write
    assert_done(servo, code, out)


def test_a_value_written_while_locked_is_saved_at_250k():
    """A servo at the right ID and baud, but only live (written while its
    EEPROM was locked): the run must save both, not skip them."""
    servo = Servo(servo_id=KNEE_ID, baud=BUS, flaky_1m=False)
    servo.saved_id, servo.saved_baud = 1, FACTORY    # what power-off brings back
    code, out = run(["--joint", "fl_knee"], servo)
    assert_done(servo, code, out)


def test_a_servo_already_on_the_bus_baud_just_works():
    servo = Servo(servo_id=KNEE_ID, baud=BUS)
    code, out = run(["--joint", "fl_knee"], servo)
    assert_done(servo, code, out)


def test_a_servo_that_will_not_change_baud_stops_before_the_sweep():
    servo = Servo(ignores_baud_write=True)
    code, out = run(["--joint", "fl_knee"], servo)
    assert code == 1
    assert "Power-cycle" in out, out
    assert servo.goals == [], "no sweep, no centring"


def test_one_servo_at_each_baud_is_two_servos():
    old, new = Servo(servo_id=KNEE_ID, baud=BUS), Servo()
    code, out = run(["--joint", "fl_knee"], old, new)
    assert code == 1 and "MORE than one" in out, out
    assert (new.id, new.baud) == (1, FACTORY), "nothing may be written"


def test_nothing_on_the_bus_says_so():
    code, out = run(["--joint", "fl_knee"])
    assert code == 1 and "No servos found" in out, out


def test_an_unsupported_baud_is_refused_before_opening():
    code, out = run(["--joint", "fl_knee", "--baud", "123456"], Servo())
    assert code == 1 and "not a baud" in out, out
    assert FakeDriver.opened == []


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
