"""The safety supervisor: watches the servos and the pack, kills torque on
a fault.

Policy, as specified:

  Any fault -> relax the servos IMMEDIATELY. No crouching, no backing off,
  no attempt to recover posture. The robot drops where it stands and the
  operator can pick it up. Announce over the speaker, wait 60 seconds,
  then restart.

Two hard-won exceptions to "wait 60 seconds and restart":

**Battery critical never retries.** Restarting on a flat pack browns out and
shuts down again, cycling until the cells are damaged. It is terminal.

**Restart is guarded, not automatic.** Re-enabling torque flips 12 servos
back to whatever goal they last held, so the retry waits until the servos
have actually cooled below their warn threshold -- 60 seconds does not cool
a servo that tripped at its limit. The re-enable itself goes through
ServoDriver at the servos' *current measured positions* rather than the
stale goal, so nothing snaps.

What this does NOT watch: falls, tip-overs, being picked up, and getting
stuck. Those detectors were removed as overkill for the robot's current
use. The IMU is still read for telemetry (see `qbi.hardware.imu`), but
nothing here acts on attitude, so a robot on its side will keep trying to
walk until a servo overheats or the operator stops it.
"""

import time
from dataclasses import dataclass, field
from enum import Enum

from qbi.monitor.battery import BatteryLevel, BatteryMonitor
from qbi.monitor.servo_health import ServoHealthMonitor
from qbi.monitor.voice import Voice


class Action(Enum):
    CONTINUE = "continue"
    RELAX = "relax"        # kill torque now, retry later
    HALT = "halt"          # kill torque, do not retry, exit


class SafetyState(Enum):
    RUNNING = "running"
    RELAXED = "relaxed"    # torque off, waiting out the retry timer
    RECOVERING = "recovering"
    HALTED = "halted"


@dataclass
class Verdict:
    action: Action = Action.CONTINUE
    state: SafetyState = SafetyState.RUNNING
    reason: str = ""
    # Set when the supervisor wants the caller to re-enable and resume.
    resume: bool = False
    faults: list = field(default_factory=list)

    @property
    def ok(self):
        return self.action is Action.CONTINUE


# Faults that are never recoverable by waiting.
TERMINAL_FAULTS = ("battery critical",)


class SafetyMonitor:
    """Composes the detectors and runs the fault state machine.

    Lives inside the controller process and is called once per control tick.
    Everything it needs is passed in, so it can be driven entirely from
    synthetic data in tests.
    """

    def __init__(self, driver=None, voice=None,
                 retry_after_s=60.0, max_retries=3,
                 battery_interval_s=180.0,
                 enable_servo_health=True, enable_battery=True,
                 verbose=True):
        self.driver = driver
        self.voice = voice if voice is not None else Voice(verbose=verbose)
        self.verbose = verbose

        self.retry_after_s = retry_after_s
        self.max_retries = max_retries

        self.servos = (ServoHealthMonitor(
            joint_names=getattr(driver, "joint_names", None),
            servo_ids=getattr(driver, "servo_ids", None),
            chains=self._chains_for(driver))
            if enable_servo_health else None)
        self.battery = BatteryMonitor(interval_s=battery_interval_s) if enable_battery else None

        self.state = SafetyState.RUNNING
        self.retries = 0
        self.last_reason = ""
        self._relaxed_at = None
        self._last_guard_note = 0.0

    # -- setup -------------------------------------------------------------

    def start(self):
        """Read servo limits and take a first battery reading. Call once,
        before the control loop, while blocking reads are still cheap."""
        if self.servos and self.driver:
            limit = self.servos.adopt_servo_limits(self.driver)
            if self.verbose:
                print(f"SafetyMonitor: servo temperature limit {limit:.0f}C "
                      f"(warn {self.servos.warn_temp_c:.0f}, "
                      f"stop {self.servos.stop_temp_c:.0f})")
        if self.battery and self.driver:
            reading = self.battery.submit(self.driver.battery_voltage())
            if self.verbose and reading.voltage:
                print(f"SafetyMonitor: {self.battery.summary()}")
            # Refuse to start on an already-flat pack rather than standing
            # the robot up just to drop it a second later.
            if self.battery.is_critical:
                self._halt("battery critical at startup")
                return False
        return True

    # -- per-tick ----------------------------------------------------------

    @staticmethod
    def _chains_for(driver):
        """params.SERVO_CHAINS, but only when the driver has the full robot's
        servos -- the chain indices mean nothing for a bench subset."""
        from qbi import params
        ids = getattr(driver, "servo_ids", None)
        if ids is not None and list(ids) == list(params.SERVO_IDS):
            return params.SERVO_CHAINS
        return None

    def note_servo(self, index, state):
        """Hand over one round-robin servo sample from the control loop."""
        if self.servos:
            self.servos.note(index, state)

    def update(self, now=None):
        """One control tick. Returns a Verdict telling the caller what to do."""
        now = now if now is not None else time.monotonic()

        if self.state is SafetyState.HALTED:
            return Verdict(Action.HALT, self.state, self.last_reason)

        if self.state is SafetyState.RELAXED:
            return self._try_recover(now)

        faults = self._collect_faults(now)
        if not faults:
            return Verdict(Action.CONTINUE, self.state)

        reason = "; ".join(faults)
        if any(t in reason for t in TERMINAL_FAULTS):
            return self._halt(reason, faults)
        return self._relax(reason, now, faults)

    def _collect_faults(self, now):
        """Everything currently wrong, worst first."""
        faults = []

        if self.battery and self.driver:
            reading = self.battery.poll(self.driver, now)
            if reading and reading.changed:
                if reading.level is BatteryLevel.CRITICAL:
                    faults.append("battery critical")
                elif reading.level is BatteryLevel.LOW:
                    # A warning, not a fault: announce and keep going.
                    self._announce("battery_low")
                    self._say(f"battery low: {reading.percent:.0f}% "
                              f"({reading.voltage:.2f}V)")
            elif self.battery.is_critical:
                faults.append("battery critical")

        if self.servos:
            report = self.servos.check(now)
            if not report.ok:
                faults.append(report.reason)

        return faults

    # -- state transitions -------------------------------------------------

    def _relax(self, reason, now, faults=()):
        """Fault: torque off immediately, announce, start the retry clock."""
        self.state = SafetyState.RELAXED
        self.last_reason = reason
        self._relaxed_at = now
        self.retries += 1

        self._say(f"FAULT: {reason}")
        if self.retries > self.max_retries:
            return self._halt(f"{reason} (retries exhausted)", faults)

        self._say(f"relaxing servos, retry {self.retries}/{self.max_retries} "
                  f"in {self.retry_after_s:.0f}s")
        self._announce("critical_fault", force=True)
        return Verdict(Action.RELAX, self.state, reason, faults=list(faults))

    def _halt(self, reason, faults=()):
        """Terminal: torque off, announce, no retry."""
        self.state = SafetyState.HALTED
        self.last_reason = reason
        self._say(f"HALT: {reason}")

        if "battery" in reason:
            self._announce("battery_critical", force=True, wait=True)
        else:
            self._announce("giving_up", force=True, wait=True)
        return Verdict(Action.HALT, self.state, reason, faults=list(faults))

    def _try_recover(self, now):
        """Waiting out a fault. Check the clock, then the guards."""
        waited = now - self._relaxed_at
        if waited < self.retry_after_s:
            return Verdict(Action.RELAX, self.state, self.last_reason)

        blocked = self._recovery_blockers(now)
        if blocked:
            # Re-check every tick but only mention it occasionally.
            if now - self._last_guard_note > 10.0:
                self._last_guard_note = now
                self._say(f"retry held off: {'; '.join(blocked)}")
            return Verdict(Action.RELAX, self.state, "; ".join(blocked))

        self.state = SafetyState.RECOVERING
        self._say("guards clear, restarting servos")
        self._announce("restarting", force=True)

        self.state = SafetyState.RUNNING
        return Verdict(Action.CONTINUE, self.state, "recovered", resume=True)

    def _recovery_blockers(self, now):
        """Why it isn't safe to re-enable torque yet."""
        blockers = []

        if self.servos and not self.servos.cooled_below_warn():
            blockers.append(f"servos still hot ({self.servos.check(now).hottest_c:.0f}C)")

        if self.battery and self.battery.is_critical:
            blockers.append("battery critical")

        return blockers

    # -- output ------------------------------------------------------------

    def _announce(self, line, force=False, wait=False):
        if self.voice is None:
            return
        if wait:
            self.voice.say_and_wait(line)
        else:
            self.voice.say(line, force=force)

    def _say(self, message):
        if self.verbose:
            print(f"  [safety] {message}")

    def status_line(self):
        parts = [f"state={self.state.value}"]
        if self.battery and self.battery.voltage:
            parts.append(f"{self.battery.voltage:.2f}V/{self.battery.percent:.0f}%")
        if self.servos and self.servos.temperatures:
            parts.append(f"hottest={max(self.servos.temperatures.values()):.0f}C")
        return "  ".join(parts)
