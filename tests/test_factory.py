"""Factory tools against simulated servos. No bus, no servo, no camera.

servo_id: the bus is scanned at 250k AND the factory 1M; a factory-fresh
servo (ID 1, 1M) is moved to its ID and 250k with writes only (replies at 1M
are flaky over the PHAT), then everything is checked at 250k; at 1M over the
PHAT the release margin moves into 1M's window; ID and baud are always
written again at 250k after unlocking, so a value that only lived until
power-off gets saved; more than one servo across both bauds is refused.
"""

import pytest

from qbi import params
from qbi.factory import bus_bringup, calibrate_camera, servo_id as setup
from qbi.factory import servo_registers as regs
from qbi.hardware.feetech import table
from qbi.hardware.feetech.port_handler import PortHandler
from qbi.monitor import check_battery
from qbi.vision.camera import load_intrinsics

CODES = table.STS_SMS_SERIES_BAUDRATE_TABLE
BAUD_OF_CODE = {code: baud for baud, code in CODES.items()}
BUS = params.BAUD_RATE
FACTORY = 1_000_000
KNEE_ID = params.SERVO_IDS[params.JOINT_NAMES.index("fl_knee")]


# -- servo_id -----------------------------------------------------------------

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

    def sync_write_positions(self, ids, steps, speed):
        s = self._target(ids[0])
        if s is not None:
            s.goals.append(steps[0])

    def read_state(self, servo_id):
        s = self._replies(servo_id)
        return None if s is None else type("State", (), {"position": s.goals[-1]})()

    def sync_write_torque(self, servo_id, enabled):
        self.write_reg(servo_id, "Torque_Enable", 1 if enabled else 0)


@pytest.fixture
def run(monkeypatch, capsys):
    """run(argv, *servos, echoes=True) -> (exit code, stdout)."""
    monkeypatch.setattr(setup, "FeetechQBi", FakeDriver)
    monkeypatch.setattr("builtins.input", lambda prompt="": "y")  # smooth; horn on
    monkeypatch.setattr(setup.time, "sleep", lambda s: None)

    def _run(argv, *servos, echoes=True):
        FakeDriver.servos, FakeDriver.opened = list(servos), []
        monkeypatch.setattr(FakeDriver._Direction, "echoes", echoes)
        code = setup.main(argv)
        return code, capsys.readouterr().out
    return _run


def assert_done(servo, code, out, want_id=KNEE_ID):
    assert code == 0, out
    servo.power_cycle()
    assert (servo.id, servo.baud) == (want_id, BUS), \
        f"after power-off: id {servo.id} baud {servo.baud}\n{out}"
    assert servo.locked, "EEPROM must be locked at the end"
    assert servo.goals[-1] == 2048, servo.goals
    assert servo.torque == 0, "torque released on the way out"


def test_a_new_servo_needs_no_flag(run):
    servo = Servo()                                  # factory: ID 1 at 1M
    code, out = run(["--joint", "fl_knee"], servo)
    assert_done(servo, code, out)


@pytest.mark.parametrize("offset", range(3))        # lose a different reply each time
def test_flaky_1m_replies_do_not_fail_a_move_that_worked(run, offset):
    """Every third reply at 1M is lost here; nothing may depend on one."""
    servo = Servo()
    servo._replies_1m = offset
    code, out = run(["--joint", "fl_knee"], servo)
    assert_done(servo, code, out)


def test_a_servo_left_at_its_id_on_1m_is_finished_off(run):
    servo = Servo(servo_id=12)
    code, out = run(["--joint", "fl_hip_fe"], servo)
    assert_done(servo, code, out, want_id=12)


def test_1m_over_the_phat_uses_the_1m_margin_and_250k_the_normal_one(run):
    run(["--joint", "fl_knee"], Servo())
    margins = {baud: m for baud, m in FakeDriver.opened}
    assert margins[FACTORY] == PortHandler.MARGIN_AT_1M_US, FakeDriver.opened
    assert margins[BUS] == PortHandler.TIMED_RELEASE_MARGIN_US, FakeDriver.opened


def test_the_usb_adapter_keeps_its_margin_at_1m(run):
    code, out = run(["--joint", "fl_knee"], Servo(), echoes=False)
    assert code == 0, out
    assert all(m == PortHandler.TIMED_RELEASE_MARGIN_US for _, m in FakeDriver.opened)


def test_an_id_write_that_misses_at_1m_still_lands_the_servo_on_250k(run, monkeypatch):
    """The baud write goes to the old ID too, so the servo always moves; the
    ID is then written at 250k, where it can be checked."""
    servo = Servo()
    real_write = FakeDriver.write_reg

    def drop_first_id_write(self, servo_id, name, value):
        if name == "ID" and self.baud == FACTORY:
            return                                   # lost on the wire
        real_write(self, servo_id, name, value)

    monkeypatch.setattr(FakeDriver, "write_reg", drop_first_id_write)
    code, out = run(["--joint", "fl_knee"], servo)
    assert_done(servo, code, out)


def test_a_value_written_while_locked_is_saved_at_250k(run):
    """Right ID and baud, but only live (written while locked): the run must
    save both, not skip them."""
    servo = Servo(servo_id=KNEE_ID, baud=BUS, flaky_1m=False)
    servo.saved_id, servo.saved_baud = 1, FACTORY    # what power-off brings back
    code, out = run(["--joint", "fl_knee"], servo)
    assert_done(servo, code, out)


def test_a_servo_already_on_the_bus_baud_just_works(run):
    servo = Servo(servo_id=KNEE_ID, baud=BUS)
    code, out = run(["--joint", "fl_knee"], servo)
    assert_done(servo, code, out)


def test_a_servo_that_will_not_change_baud_stops_before_the_sweep(run):
    servo = Servo(ignores_baud_write=True)
    code, out = run(["--joint", "fl_knee"], servo)
    assert code == 1
    assert "Power-cycle" in out, out
    assert servo.goals == [], "no sweep, no centring"


def test_one_servo_at_each_baud_is_two_servos(run):
    old, new = Servo(servo_id=KNEE_ID, baud=BUS), Servo()
    code, out = run(["--joint", "fl_knee"], old, new)
    assert code == 1 and "MORE than one" in out, out
    assert (new.id, new.baud) == (1, FACTORY), "nothing may be written"


def test_nothing_on_the_bus_says_so(run):
    code, out = run(["--joint", "fl_knee"])
    assert code == 1 and "No servos found" in out, out


def test_an_unsupported_baud_is_refused_before_opening(run):
    code, out = run(["--joint", "fl_knee", "--baud", "123456"], Servo())
    assert code == 1 and "not a baud" in out, out
    assert FakeDriver.opened == []


def test_a_rough_sweep_aborts_before_centring_or_locking(run, monkeypatch):
    monkeypatch.setattr("builtins.input", lambda prompt="": "n")
    servo = Servo(servo_id=KNEE_ID, baud=BUS)
    code, out = run(["--joint", "fl_knee"], servo)
    assert code == 1 and "Aborting" in out
    assert 2048 not in servo.goals and not servo.locked
    assert servo.torque == 0


# -- servo_registers ----------------------------------------------------------

class RegisterBus:
    """Registers per servo; Lock gates nothing here, but is recorded."""

    def __init__(self, ids, values, refuse=(), clamp=None):
        self.regs = {sid: dict(values) for sid in ids}
        self.refuse = set(refuse)
        self.clamp = clamp or {}
        self.locks = []

    def read_reg(self, sid, name):
        return self.regs[sid].get(name)

    def write_reg(self, sid, name, value):
        if name in self.refuse:
            return
        self.regs[sid][name] = min(value, self.clamp.get(name, value))

    def set_eeprom_lock(self, sid, locked):
        self.locks.append((sid, locked))


def test_parse_assignments():
    assert regs.parse_assignments(["Maximum_Acceleration=120"]) == [
        ("Maximum_Acceleration", 120)]
    with pytest.raises(ValueError):
        regs.parse_assignments(["Maximum_Acceleration"])
    with pytest.raises(ValueError):
        regs.parse_assignments(["No_Such_Register=1"])


def test_plan_writes_drops_values_already_there_and_builds_the_restore():
    values = {"Maximum_Acceleration": {11: 50, 12: 50},
              "Maximum_Velocity_Limit": {11: 80, 12: 80},
              "Acceleration": {11: 0, 12: 5}}
    to_write, restore, already = regs.plan_writes(
        [("Maximum_Acceleration", 120), ("Maximum_Velocity_Limit", 80),
         ("Acceleration", 10)], values)
    assert to_write == [("Maximum_Acceleration", 120), ("Acceleration", 10)]
    assert restore == ["Maximum_Acceleration=50"], "no restore when servos disagree"
    assert already == ["Maximum_Velocity_Limit"]


def test_check_tuned_flags_a_servo_at_factory(capsys):
    want, factory = params.SERVO_TUNED_REGISTERS["Maximum_Acceleration"]
    values = {"Maximum_Acceleration": {11: want, 12: factory}}
    assert not regs.check_tuned(values, [11, 12], {11: "a", 12: "b"})
    assert "looks like a fresh servo" in capsys.readouterr().out
    values = {"Maximum_Acceleration": {11: want, 12: want}}
    assert regs.check_tuned(values, [11, 12], {})


def test_the_default_read_covers_every_tuned_register():
    assert set(params.SERVO_TUNED_REGISTERS) <= set(regs.MOTION_REGISTERS)
    assert set(params.SERVO_TUNED_REGISTERS) <= set(regs.audit_registers())


def test_audit_skips_registers_that_differ_by_design():
    names = regs.audit_registers()
    assert "ID" not in names and "Phase" in names


def test_apply_writes_unlocks_factory_registers_and_relocks(monkeypatch):
    monkeypatch.setattr(regs.time, "sleep", lambda s: None)
    bus = RegisterBus([11, 12], {"Maximum_Acceleration": 50})
    assert regs.apply_writes(bus, [11, 12], [("Maximum_Acceleration", 120)], {})
    assert all(bus.regs[s]["Maximum_Acceleration"] == 120 for s in (11, 12))
    assert bus.locks == [(11, False), (11, True), (12, False), (12, True)]


def test_apply_writes_does_not_unlock_for_sram(monkeypatch):
    monkeypatch.setattr(regs.time, "sleep", lambda s: None)
    bus = RegisterBus([11], {"Acceleration": 0})
    assert regs.apply_writes(bus, [11], [("Acceleration", 20)], {})
    assert bus.locks == []


def test_apply_writes_reports_refused_and_clamped(monkeypatch, capsys):
    monkeypatch.setattr(regs.time, "sleep", lambda s: None)
    bus = RegisterBus([11], {"Maximum_Acceleration": 50, "Acceleration": 0},
                      refuse={"Acceleration"}, clamp={"Maximum_Acceleration": 100})
    assert not regs.apply_writes(
        bus, [11], [("Maximum_Acceleration", 120), ("Acceleration", 5)], {})
    out = capsys.readouterr().out
    assert "CLAMPED" in out and "REFUSED" in out
    assert "took" not in out
    assert out.count("NON-UNIFORM") == 1


# -- bus_bringup --------------------------------------------------------------

def test_ctsrts_on_the_uart0_overlay_is_caught():
    text = "dtparam=i2c_arm=on\ndtoverlay=uart0-pi5,ctsrts\ndtoverlay=uart4-pi5\n"
    overlays, bad = bus_bringup.ctsrts_overlays(text)
    assert bad and overlays == ["dtoverlay=uart0-pi5,ctsrts"]
    overlays, bad = bus_bringup.ctsrts_overlays("dtoverlay=uart0-pi5\n")
    assert not bad and overlays == ["dtoverlay=uart0-pi5"]


def test_ping_packet_checksum():
    assert bus_bringup.ping_packet(1) == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])


# -- calibrate_camera ---------------------------------------------------------

def test_a_saved_calibration_is_what_the_camera_loads(tmp_path):
    import numpy as np
    K = np.array([[900.0, 0, 640], [0, 900.0, 360], [0, 0, 1]])
    result = {"K": K, "D": np.zeros((1, 5)), "rms": 0.3,
              "reprojection_error_px": 0.25, "frames": 12,
              "image_size": (1280, 720)}
    path = tmp_path / "intrinsics.yaml"
    calibrate_camera.Calibrator().save(result, path)
    data = load_intrinsics(path)
    assert data is not None, "load_intrinsics needs calibrated_at"
    assert data["camera_matrix"] == K.tolist()
    assert (data["image_width"], data["image_height"]) == (1280, 720)
    assert len(data["distortion_coefficients"]) == 5


def test_calibration_needs_enough_views():
    assert calibrate_camera.Calibrator().solve() is None


# -- check_battery ------------------------------------------------------------

def test_battery_exit_codes():
    from qbi.monitor.battery import BatteryLevel
    assert check_battery.exit_code(5.0) == check_battery.EXIT_CRITICAL
    assert check_battery.exit_code(15.0) == check_battery.EXIT_LOW
    assert check_battery.exit_code(50.0) == check_battery.EXIT_OK
    assert check_battery.level_for(8.2) == BatteryLevel.GOOD
    assert check_battery.level_for(7.2) == BatteryLevel.OK
    assert check_battery.level_for(6.1) == BatteryLevel.CRITICAL
