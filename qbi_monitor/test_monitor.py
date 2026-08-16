#!/usr/bin/env python3
"""Safety monitor tests. No servos, no IMU, no speaker.

    python3 qbi_monitor/test_monitor.py

Every detector takes plain numbers, so the whole safety system can be driven
from synthetic samples. That matters more here than anywhere else in the
repo: the alternative way to test fall detection is to actually throw the
robot on the floor.

The tests that matter most, in order:
  - a flat battery NEVER auto-retries (retrying deep-discharges the pack)
  - torque re-enables only when upright, still, and cool
  - retries are finite
  - a single tilt spike mid-gait does not trip a fall
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_monitor.battery import (  # noqa: E402
    BatteryLevel, BatteryMonitor, percent_from_voltage, voltage_from_percent,
    CRITICAL_PERCENT, LOW_PERCENT)
from qbi_monitor.fall_detector import (  # noqa: E402
    FallDetector, FallState, StillnessDetector, total_tilt_deg)
from qbi_monitor.safety import Action, SafetyMonitor, SafetyState  # noqa: E402
from qbi_monitor.servo_health import ServoHealthMonitor  # noqa: E402
from qbi_monitor.stuck_detector import StuckDetector  # noqa: E402

G = 9.81
LEVEL = (0.0, 0.0, -G)      # accelerometer at rest, upright


# -- stubs ----------------------------------------------------------------

class StubServoState:
    def __init__(self, temperature=35, load=100, status=0, position=2048,
                 voltage=7.8):
        self.temperature = temperature
        self.load = load
        self.status = status
        self.position = position
        self.voltage = voltage

    @property
    def faults(self):
        from qbi_hardware.Feetech import describe_hardware_error
        return describe_hardware_error(self.status)


class StubIMU:
    """Reports whatever attitude the test dictates."""

    def __init__(self):
        self.roll = self.pitch = self.yaw = 0.0
        self.accel = LEVEL
        self.gyro = (0.0, 0.0, 0.0)

    def lie_on_side(self):
        self.roll, self.pitch = 90.0, 0.0
        self.accel = (-G, 0.0, 0.0)

    def stand_up(self):
        self.roll = self.pitch = 0.0
        self.accel = LEVEL

    def be_handled(self):
        self.gyro = (0.5, 0.5, 0.5)

    def be_still(self):
        self.gyro = (0.0, 0.0, 0.0)

    def sample(self):
        return self


class StubDriver:
    def __init__(self, voltage=7.8):
        self.voltage = voltage
        self.relaxed = False
        self.servo_ids = list(range(12))
        self.joint_names = [f"j{i}" for i in range(12)]
        self.bus = self

    def battery_voltage(self):
        return self.voltage

    def relax(self):
        self.relaxed = True

    def read_reg(self, servo_id, name):
        return 70 if name == "Max_Temperature_Limit" else 0


class StubVoice:
    def __init__(self):
        self.said = []

    def say(self, name, force=False):
        self.said.append(name)
        return True

    def say_and_wait(self, name, timeout=10.0):
        self.said.append(name)
        return True

    def bark(self, force=False):
        self.said.append("bark")
        return True


class StubGait:
    def __init__(self, stride_mm=0.0, turn_mm=0.0):
        self.stride_mm = stride_mm
        self.turn_mm = turn_mm
        self.max_stride_mm = 60.0
        self.max_turn_mm = 40.0


# -- tilt geometry --------------------------------------------------------

def test_tilt_combines_roll_and_pitch():
    """45 of roll AND 45 of pitch is a corner, not 45 degrees."""
    assert abs(total_tilt_deg(0, 0)) < 1e-9
    assert abs(total_tilt_deg(30, 0) - 30) < 1e-6
    assert abs(total_tilt_deg(0, 30) - 30) < 1e-6
    combined = total_tilt_deg(45, 45)
    assert combined > 55, f"combined tilt {combined:.1f} understates the danger"


# -- fall detection -------------------------------------------------------

def test_upright_robot_is_upright():
    detector = FallDetector()
    reading = detector.update(0.0, 0.0, accel=LEVEL, now=0.0)
    assert reading.state is FallState.UPRIGHT


def test_fall_requires_the_tilt_to_persist():
    """One spike mid-bound must not relax the servos."""
    detector = FallDetector(hold_s=0.3)
    detector.update(0.0, 0.0, accel=LEVEL, now=0.0)
    # A single frame past threshold, then immediately back.
    assert detector.update(89.0, 0.0, accel=LEVEL, now=0.02).state is not FallState.FALLEN
    assert detector.update(0.0, 0.0, accel=LEVEL, now=0.04).state is FallState.UPRIGHT


def test_sustained_tilt_is_a_fall():
    detector = FallDetector(hold_s=0.3)
    now = 0.0
    for _ in range(30):
        reading = detector.update(90.0, 0.0, accel=(-G, 0, 0), now=now)
        now += 0.02
    assert reading.state is FallState.FALLEN
    assert reading.is_emergency


def test_free_fall_reads_as_airborne():
    """Picked up or dropped: near-zero proper acceleration."""
    detector = FallDetector()
    now = 0.0
    for _ in range(20):
        reading = detector.update(0.0, 0.0, accel=(0.1, 0.1, 0.1), now=now)
        now += 0.02
    assert reading.state is FallState.AIRBORNE
    assert reading.is_emergency


def test_impact_is_flagged():
    detector = FallDetector(impact_accel=25.0)
    reading = detector.update(0.0, 0.0, accel=(0.0, 0.0, -40.0), now=0.0)
    assert reading.impact


def test_recovery_needs_margin_not_just_threshold():
    """Hovering at the boundary must not flap between states."""
    detector = FallDetector(tilt_fallen_deg=60.0, recover_margin_deg=5.0, hold_s=0.1)
    now = 0.0
    for _ in range(20):
        detector.update(70.0, 0.0, accel=(-G, 0, 0), now=now)
        now += 0.02
    assert detector.state is FallState.FALLEN
    # Just under 60 is NOT enough to clear it -- needs to reach 55.
    for _ in range(20):
        detector.update(58.0, 0.0, accel=(-G, 0, 0), now=now)
        now += 0.02
    assert detector.state is FallState.FALLEN, "cleared without the margin"


def test_stillness_needs_a_quiet_period():
    detector = StillnessDetector(quiet_s=1.0)
    assert detector.update(gyro=(0.5, 0, 0), accel=LEVEL, now=0.0) is False
    assert detector.update(gyro=(0, 0, 0), accel=LEVEL, now=0.5) is False
    assert detector.update(gyro=(0, 0, 0), accel=LEVEL, now=1.6) is True


# -- stuck detection ------------------------------------------------------

def test_not_stuck_when_no_motion_commanded():
    """Standing still is not being stuck."""
    detector = StuckDetector()
    reading = detector.update(0.0, 0.0, yaw_rate=0.0, body_motion=0.0, now=0.0)
    assert reading.stuck is False


def test_commanded_turn_without_rotation_is_stuck():
    detector = StuckDetector(confirm_s=1.0)
    now = 0.0
    for _ in range(80):
        reading = detector.update(0.0, 0.8, yaw_rate=0.0, body_motion=1.0, now=now)
        now += 0.02
    assert reading.stuck, reading.reason


def test_rotating_normally_is_not_stuck():
    detector = StuckDetector(confirm_s=1.0)
    now = 0.0
    for _ in range(80):
        reading = detector.update(0.0, 0.8, yaw_rate=0.9, body_motion=2.0, now=now)
        now += 0.02
    assert not reading.stuck


def test_servo_overload_trips_faster_than_imu_evidence():
    """The servo saying 'overload' is authoritative -- don't wait 1.5s."""
    detector = StuckDetector(confirm_s=1.5, overload_confirm_s=0.5)
    detector.note_servo(0, StubServoState(status=0x20))   # overload
    now = 0.0
    tripped_at = None
    for _ in range(100):
        reading = detector.update(0.8, 0.0, yaw_rate=0.0, body_motion=0.0, now=now)
        if reading.stuck and tripped_at is None:
            tripped_at = now
        now += 0.02
    assert tripped_at is not None
    assert tripped_at < 1.4, f"overload took {tripped_at:.2f}s to trip"


def test_healthy_servos_clear_the_strain_signal():
    detector = StuckDetector()
    detector.note_servo(0, StubServoState(status=0x20))
    assert detector._straining()
    detector.note_servo(0, StubServoState(status=0))
    assert not detector._straining()


# -- servo health ---------------------------------------------------------

def hot_monitor(**kwargs):
    health = ServoHealthMonitor(joint_names=[f"j{i}" for i in range(3)],
                               **kwargs)
    health.max_temp_c, health.warn_temp_c, health.stop_temp_c = 70, 55, 65
    return health


def test_a_temperature_spike_is_not_a_fault():
    """The reason the sustain exists. These servos spike under load -- a
    hard step, a leg catching on carpet -- and killing torque on a transient
    drops the robot on the floor for nothing."""
    health = hot_monitor()
    health.note(0, StubServoState(temperature=68), now=0.0)

    report = health.check(now=1.0)
    assert report.ok, f"faulted on a 1s spike: {report.reason}"
    assert "j0" in report.hot, "a spike should still warn"

    # ...and it cools back down before the sustain window elapses.
    health.note(0, StubServoState(temperature=50), now=30.0)
    assert health.check(now=200.0).ok, "faulted after it had already cooled"


def test_sustained_overheating_still_kills():
    """Relaxed, not removed: hold at the threshold and torque still dies."""
    health = hot_monitor()
    health.note(0, StubServoState(temperature=68), now=0.0)
    health.check(now=0.0)                     # starts the clock

    just_under = health.overheat_sustain_s - 1.0
    assert health.check(now=just_under).ok, "tripped early"

    report = health.check(now=health.overheat_sustain_s + 0.1)
    assert not report.ok
    assert "j0" in report.overheating
    assert "min over" in report.reason, report.reason


def test_flickering_at_the_threshold_still_trips():
    """The failure mode a naive sustain rule introduces: a servo parked
    exactly on the limit wobbles a degree either side, resets its countdown
    every time, and cooks indefinitely without ever faulting."""
    health = hot_monitor()
    now = 0.0
    while now < health.overheat_sustain_s + 5.0:
        # 65 is the threshold; 64 dips under it but is within sensor noise.
        health.note(0, StubServoState(temperature=65 if int(now) % 2 else 64),
                    now=now)
        report = health.check(now=now)
        now += 1.0
    assert not report.ok, "flickering on the threshold never tripped"
    assert "j0" in report.overheating


def test_real_cooling_clears_the_countdown():
    """The flip side of the hysteresis: a servo that genuinely cools must
    get its full window back, not stay armed from an earlier spike."""
    health = hot_monitor()

    def run_until(end, temperature, now):
        """Poll the way the control loop does, once a second."""
        report = None
        while now < end:
            health.note(0, StubServoState(temperature=temperature), now=now)
            report = health.check(now=now)
            now += 1.0
        return report, now

    # Hot for a while, genuinely cools, then goes hot again.
    _, now = run_until(60.0, 68, 0.0)
    _, now = run_until(now + 30.0, 58, now)
    reheated_at = now
    report, now = run_until(reheated_at + health.overheat_sustain_s - 5.0,
                            68, now)
    assert report.ok, (
        "the countdown did not restart after the servo actually cooled -- "
        "it is still armed from the earlier spike")

    report, _ = run_until(reheated_at + health.overheat_sustain_s + 5.0,
                          68, now)
    assert not report.ok, "a full sustained window after reheating did not trip"


def test_fault_flags_are_surfaced():
    health = ServoHealthMonitor(joint_names=["j0"])
    health.note(0, StubServoState(status=0x08))   # overcurrent
    report = health.check()
    assert not report.ok
    assert "overcurrent" in report.reason


def test_silent_servo_detected_only_after_grace():
    """At startup everyone has missed every read -- don't cry wolf."""
    health = ServoHealthMonitor(joint_names=["j0"], dropout_grace_s=5.0)
    for i in range(10):
        health.note(0, None, now=i * 0.1)
    assert health.check(now=1.0).silent == [], "flagged during the grace period"
    assert health.check(now=10.0).silent == ["j0"]


def test_cooled_below_warn_gates_recovery():
    health = ServoHealthMonitor(joint_names=["j0"])
    health.max_temp_c, health.warn_temp_c, health.stop_temp_c = 70, 55, 65
    health.note(0, StubServoState(temperature=68))
    assert not health.cooled_below_warn()
    health.note(0, StubServoState(temperature=40))
    assert health.cooled_below_warn()


# -- battery --------------------------------------------------------------

def test_percent_tracks_voltage_monotonically():
    assert percent_from_voltage(8.4) == 100.0
    assert percent_from_voltage(6.0) == 0.0
    assert percent_from_voltage(7.2) > percent_from_voltage(6.8)


def test_low_needs_confirmation_so_a_trot_cannot_fake_it():
    """Voltage sags under load; one dip must not trigger a warning."""
    monitor = BatteryMonitor(confirmations=3)
    monitor.submit(7.8, now=0.0)
    sagged = voltage_from_percent(LOW_PERCENT) - 0.05
    assert monitor.submit(sagged, now=1.0).level is not BatteryLevel.LOW
    assert monitor.submit(sagged, now=2.0).level is not BatteryLevel.LOW
    assert monitor.submit(sagged, now=3.0).level is BatteryLevel.LOW


def test_recovery_needs_no_confirmation():
    """Good news is always safe to believe immediately."""
    monitor = BatteryMonitor(confirmations=3)
    for i in range(4):
        monitor.submit(voltage_from_percent(LOW_PERCENT) - 0.05, now=float(i))
    assert monitor.level is BatteryLevel.LOW
    monitor.submit(8.2, now=10.0)
    assert monitor.level is not BatteryLevel.LOW


def test_critical_threshold_matches_ten_percent():
    monitor = BatteryMonitor(confirmations=1)
    monitor.submit(voltage_from_percent(CRITICAL_PERCENT) - 0.05, now=0.0)
    assert monitor.is_critical


# -- the safety state machine ---------------------------------------------

def build_monitor(**kwargs):
    driver = StubDriver()
    imu = StubIMU()
    voice = StubVoice()
    monitor = SafetyMonitor(driver=driver, imu=imu, voice=voice,
                            retry_after_s=60.0, verbose=False, **kwargs)
    monitor.start()
    return monitor, driver, imu, voice


def test_healthy_robot_keeps_running():
    monitor, _, _, _ = build_monitor()
    verdict = monitor.update(gait=StubGait(), now=1.0)
    assert verdict.action is Action.CONTINUE
    assert verdict.ok


def test_fall_relaxes_immediately_and_announces():
    monitor, _, imu, voice = build_monitor()
    imu.lie_on_side()
    now = 1.0
    for _ in range(40):
        verdict = monitor.update(gait=StubGait(), now=now)
        now += 0.02
    assert verdict.action is Action.RELAX
    assert monitor.state is SafetyState.RELAXED
    assert "critical_fault" in voice.said


def test_battery_critical_halts_and_NEVER_retries():
    """The most important test in this file.

    Retrying on a flat pack browns out, restarts, and browns out again --
    a loop that drags a 2S LiPo below 6.0V and damages the cells.
    """
    monitor, driver, _, voice = build_monitor()
    driver.voltage = voltage_from_percent(CRITICAL_PERCENT) - 0.2
    monitor.battery.confirmations = 1
    monitor.battery._last_poll = None

    verdict = monitor.update(gait=StubGait(), now=1.0)
    assert verdict.action is Action.HALT, "flat battery must halt, not relax"
    assert monitor.state is SafetyState.HALTED
    assert "battery_critical" in voice.said

    # Even long past the retry window, it stays halted forever.
    for now in (100.0, 1000.0, 100000.0):
        assert monitor.update(gait=StubGait(), now=now).action is Action.HALT


def test_refuses_to_start_on_a_flat_battery():
    driver = StubDriver(voltage=voltage_from_percent(CRITICAL_PERCENT) - 0.2)
    monitor = SafetyMonitor(driver=driver, imu=StubIMU(), voice=StubVoice(),
                            verbose=False)
    monitor.battery.confirmations = 1
    assert monitor.start() is False
    assert monitor.state is SafetyState.HALTED


def test_retry_blocked_while_still_fallen():
    """A robot on its side must not flail every 60 seconds."""
    monitor, _, imu, _ = build_monitor()
    imu.lie_on_side()
    now = 1.0
    for _ in range(40):
        monitor.update(gait=StubGait(), now=now)
        now += 0.02
    assert monitor.state is SafetyState.RELAXED

    verdict = monitor.update(gait=StubGait(), now=now + 120.0)
    assert verdict.action is Action.RELAX, "retried while still on its side"
    assert "not upright" in verdict.reason


def test_retry_blocked_while_being_handled():
    """Torque coming back while someone holds the robot would pinch."""
    monitor, _, imu, _ = build_monitor()
    imu.lie_on_side()
    now = 1.0
    for _ in range(40):
        monitor.update(gait=StubGait(), now=now)
        now += 0.02

    imu.stand_up()
    imu.be_handled()
    verdict = monitor.update(gait=StubGait(), now=now + 120.0)
    assert verdict.action is Action.RELAX
    assert "being moved" in verdict.reason


def test_retry_blocked_while_servos_are_hot():
    """60 seconds does not cool a servo that tripped at its limit."""
    monitor, _, imu, _ = build_monitor()
    monitor.servos.warn_temp_c, monitor.servos.stop_temp_c = 55, 65
    monitor.servos.note(0, StubServoState(temperature=68))

    now = 1.0
    monitor.update(gait=StubGait(), now=now)
    assert monitor.state is not SafetyState.RELAXED, (
        "torque died on the first hot reading -- the sustain window is "
        "supposed to ride out spikes")

    now += monitor.servos.overheat_sustain_s + 1.0
    monitor.update(gait=StubGait(), now=now)
    assert monitor.state is SafetyState.RELAXED

    verdict = monitor.update(gait=StubGait(), now=now + 120.0)
    assert "hot" in verdict.reason, verdict.reason


def test_recovers_once_upright_still_and_cool():
    monitor, _, imu, voice = build_monitor()
    imu.lie_on_side()
    now = 1.0
    for _ in range(40):
        monitor.update(gait=StubGait(), now=now)
        now += 0.02
    assert monitor.state is SafetyState.RELAXED

    imu.stand_up()
    imu.be_still()
    # Let the stillness timer accumulate past its quiet window.
    now += 120.0
    for _ in range(200):
        verdict = monitor.update(gait=StubGait(), now=now)
        now += 0.02
        if verdict.action is Action.CONTINUE:
            break
    assert verdict.action is Action.CONTINUE, "never recovered"
    assert verdict.resume
    assert monitor.state is SafetyState.RUNNING
    assert "restarting" in voice.said


def test_retries_are_finite():
    """A robot wedged under the sofa shouldn't cycle all night."""
    monitor, _, imu, voice = build_monitor(max_retries=2)
    now = 1.0
    for _ in range(4):
        imu.lie_on_side()
        for _ in range(40):
            verdict = monitor.update(gait=StubGait(), now=now)
            now += 0.02
        if verdict.action is Action.HALT:
            break
        imu.stand_up()
        imu.be_still()
        now += 120.0
        for _ in range(200):
            if monitor.update(gait=StubGait(), now=now).action is Action.CONTINUE:
                break
            now += 0.02
    assert monitor.state is SafetyState.HALTED, "retried past the limit"
    assert "giving_up" in voice.said


def test_low_battery_warns_without_stopping():
    """20% is a warning, not a fault -- the robot keeps working."""
    monitor, driver, _, voice = build_monitor()
    driver.voltage = voltage_from_percent(LOW_PERCENT) - 0.05
    monitor.battery.confirmations = 1
    monitor.battery._last_poll = None

    verdict = monitor.update(gait=StubGait(), now=1.0)
    assert verdict.action is Action.CONTINUE, "low battery must not stop the robot"
    assert "battery_low" in voice.said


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
