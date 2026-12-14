#!/usr/bin/env python3
"""Safety monitor tests. No servos, no speaker.

    python3 qbi_dev_tests/test_monitor.py

Every detector takes plain numbers, so the whole safety system can be driven
from synthetic samples instead of by cooking a real servo.

The tests that matter most, in order:
  - a flat battery NEVER auto-retries (retrying deep-discharges the pack)
  - torque re-enables only once the servos have actually cooled
  - retries are finite
  - a temperature spike mid-gait does not trip a fault

Scope: falls, tip-overs and stuck detection are deliberately not part of the
monitor, so there is nothing here about tilt or yaw rate.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_monitor.battery import (  # noqa: E402
    BatteryLevel, BatteryMonitor, percent_from_voltage, voltage_from_percent,
    CRITICAL_PERCENT, LOW_PERCENT)
from qbi_monitor.safety import Action, SafetyMonitor, SafetyState  # noqa: E402
from qbi_monitor.servo_health import ServoHealthMonitor  # noqa: E402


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
        from qbi_hardware.feetech import describe_hardware_error
        return describe_hardware_error(self.status)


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


def test_overvoltage_from_a_full_battery_only_warns():
    """A fresh 2S pack (8.3 V) trips the servos' factory 8.0 V flag."""
    health = ServoHealthMonitor(joint_names=["j0", "j1"])
    health.note(0, StubServoState(status=0x01, voltage=8.3))
    report = health.check()
    assert report.ok, report.reason
    assert report.high_voltage == [health.label(0)]
    health.note(0, StubServoState(status=0x01 | 0x08, voltage=8.3))
    report = health.check()
    assert not report.ok and "overcurrent" in report.reason
    assert "overvoltage" not in report.reason


def test_overvoltage_above_the_warning_band_is_a_fault():
    health = ServoHealthMonitor(joint_names=["j0"])
    health.note(0, StubServoState(status=0x01, voltage=9.0))
    report = health.check()
    assert not report.ok and "overvoltage" in report.reason
    assert report.high_voltage == []


def test_silent_servo_detected_only_after_grace():
    """At startup everyone has missed every read -- don't cry wolf."""
    health = ServoHealthMonitor(joint_names=["j0"], dropout_grace_s=5.0)
    for i in range(10):
        health.note(0, None, now=i * 0.1)
    assert health.check(now=1.0).silent == [], "flagged during the grace period"
    assert health.check(now=10.0).silent == ["j0"]


SIX = [f"j{i}" for i in range(6)]
SIX_IDS = [11, 12, 13, 21, 22, 23]
TWO_CHAINS = {"FL": [0, 1, 2], "FR": [3, 4, 5]}


def feed(health, silent, until=10.0, step=0.25):
    """Poll every servo every `step` s; those in `silent` never answer."""
    t = 0.0
    while t <= until:
        for i in range(len(health.joint_names)):
            health.note(i, None if i in silent else StubServoState(), now=t)
        t += step
    return health.check(now=until)


def test_a_whole_silent_chain_is_reported_as_its_cable():
    """Three servos going quiet together is one cable or header, and the
    report should say so rather than leave the reader to spot it."""
    health = ServoHealthMonitor(joint_names=SIX, servo_ids=SIX_IDS,
                                chains=TWO_CHAINS)
    report = feed(health, silent={0, 1, 2})
    assert report.silent_chains == ["FL"], report.silent_chains
    assert report.silent == ["j0", "j1", "j2"]
    assert "whole FL chain" in report.reason and "cable" in report.reason
    assert "j3" not in report.reason


def test_one_silent_servo_is_named_with_its_id_and_how_long():
    health = ServoHealthMonitor(joint_names=SIX, servo_ids=SIX_IDS,
                                chains=TWO_CHAINS)
    feed(health, silent=set(), until=2.0)           # everyone answers first
    t = 2.25
    while t <= 12.0:                                 # then j4 drops out
        for i in range(6):
            health.note(i, None if i == 4 else StubServoState(), now=t)
        t += 0.25
    report = health.check(now=12.0)
    assert report.silent_chains == [], "one servo is not a chain fault"
    assert "j4 (id 22)" in report.reason, report.reason
    assert "last reply" in report.reason and "misses in a row" in report.reason


def test_partly_silent_chain_lists_servos_not_the_chain():
    health = ServoHealthMonitor(joint_names=SIX, servo_ids=SIX_IDS,
                                chains=TWO_CHAINS)
    report = feed(health, silent={3, 4})
    assert report.silent_chains == []
    assert "j3 (id 21)" in report.reason and "j4 (id 22)" in report.reason


def test_hottest_servo_is_named():
    health = ServoHealthMonitor(joint_names=SIX, servo_ids=SIX_IDS)
    for i in range(6):
        health.note(i, StubServoState(temperature=60 if i == 5 else 35))
    report = health.check()
    assert report.hottest == "j5 (id 23)" and report.hottest_c == 60
    assert "j5 (id 23)" in health.summary()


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
    voice = StubVoice()
    monitor = SafetyMonitor(driver=driver, voice=voice,
                            retry_after_s=60.0, verbose=False, **kwargs)
    monitor.start()
    monitor.servos.warn_temp_c, monitor.servos.stop_temp_c = 55, 65
    return monitor, driver, voice


def cook(monitor, now, temperature=68):
    """Hold one servo over its limit long enough to actually fault.

    The countdown starts on the first check() that SEES it hot, not on the
    note() -- so this has to tick the monitor once at temperature before
    jumping past the sustain window.
    """
    monitor.servos.note(0, StubServoState(temperature=temperature), now=now)
    monitor.update(now=now)
    now += monitor.servos.overheat_sustain_s + 1.0
    monitor.servos.note(0, StubServoState(temperature=temperature), now=now)
    return monitor.update(now=now), now


def test_healthy_robot_keeps_running():
    monitor, _, _ = build_monitor()
    verdict = monitor.update(now=1.0)
    assert verdict.action is Action.CONTINUE
    assert verdict.ok


def test_servo_fault_relaxes_immediately_and_announces():
    """A servo fault flag is authoritative -- no sustain window, torque off."""
    monitor, _, voice = build_monitor()
    monitor.servos.note(0, StubServoState(status=0x08))   # overcurrent
    verdict = monitor.update(now=1.0)
    assert verdict.action is Action.RELAX
    assert monitor.state is SafetyState.RELAXED
    assert "overcurrent" in verdict.reason
    assert "critical_fault" in voice.said


def test_battery_critical_halts_and_NEVER_retries():
    """The most important test in this file.

    Retrying on a flat pack browns out, restarts, and browns out again --
    a loop that drags a 2S LiPo below 6.0V and damages the cells.
    """
    monitor, driver, voice = build_monitor()
    driver.voltage = voltage_from_percent(CRITICAL_PERCENT) - 0.2
    monitor.battery.confirmations = 1
    monitor.battery._last_poll = None

    verdict = monitor.update(now=1.0)
    assert verdict.action is Action.HALT, "flat battery must halt, not relax"
    assert monitor.state is SafetyState.HALTED
    assert "battery_critical" in voice.said

    # Even long past the retry window, it stays halted forever.
    for now in (100.0, 1000.0, 100000.0):
        assert monitor.update(now=now).action is Action.HALT


def test_refuses_to_start_on_a_flat_battery():
    driver = StubDriver(voltage=voltage_from_percent(CRITICAL_PERCENT) - 0.2)
    monitor = SafetyMonitor(driver=driver, voice=StubVoice(), verbose=False)
    monitor.battery.confirmations = 1
    assert monitor.start() is False
    assert monitor.state is SafetyState.HALTED


def test_retry_blocked_while_servos_are_hot():
    """60 seconds does not cool a servo that tripped at its limit."""
    monitor, _, _ = build_monitor()
    monitor.servos.note(0, StubServoState(temperature=68))

    now = 1.0
    monitor.update(now=now)
    assert monitor.state is not SafetyState.RELAXED, (
        "torque died on the first hot reading -- the sustain window is "
        "supposed to ride out spikes")

    now += monitor.servos.overheat_sustain_s + 1.0
    monitor.update(now=now)
    assert monitor.state is SafetyState.RELAXED

    verdict = monitor.update(now=now + 120.0)
    assert verdict.action is Action.RELAX, "retried while still hot"
    assert "hot" in verdict.reason, verdict.reason


def test_recovers_once_servos_are_cool():
    monitor, _, voice = build_monitor()
    verdict, now = cook(monitor, now=1.0)
    assert monitor.state is SafetyState.RELAXED

    monitor.servos.note(0, StubServoState(temperature=40), now=now)
    verdict = monitor.update(now=now + 120.0)
    assert verdict.action is Action.CONTINUE, f"never recovered: {verdict.reason}"
    assert verdict.resume
    assert monitor.state is SafetyState.RUNNING
    assert "restarting" in voice.said


def test_retries_are_finite():
    """A servo with a real mechanical problem shouldn't cycle all night."""
    monitor, _, voice = build_monitor(max_retries=2)
    now = 1.0
    for _ in range(4):
        verdict, now = cook(monitor, now)
        if verdict.action is Action.HALT:
            break
        # It cools off, torque comes back, and then it cooks again.
        monitor.servos.note(0, StubServoState(temperature=40), now=now)
        now += 120.0
        monitor.update(now=now)
    assert monitor.state is SafetyState.HALTED, "retried past the limit"
    assert "giving_up" in voice.said


def test_low_battery_warns_without_stopping():
    """20% is a warning, not a fault -- the robot keeps working."""
    monitor, driver, voice = build_monitor()
    driver.voltage = voltage_from_percent(LOW_PERCENT) - 0.05
    monitor.battery.confirmations = 1
    monitor.battery._last_poll = None

    verdict = monitor.update(now=1.0)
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
