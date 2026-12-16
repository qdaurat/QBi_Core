"""The safety supervisor: watches the servos and the pack, kills torque on a
fault.

Any fault -> relax the servos IMMEDIATELY: no crouch, no posture recovery; the
robot drops where it stands. Announce it, wait 60 s, then restart. Two
exceptions:

- **Battery critical never retries.** Restarting on a flat pack browns out
  and shuts down again, cycling until the cells are damaged.
- **Restart is guarded.** 60 s does not cool a servo that tripped at its
  limit, so the retry also waits until every servo is below its warn
  temperature, and gives up after `max_retries`. The caller re-enables at
  the servos' MEASURED positions, not the stale goal, so nothing snaps.

Falls, tip-overs and getting stuck are not watched: a robot on its side keeps
trying to walk until a servo overheats or the operator stops it.
"""

import time
from dataclasses import dataclass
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
    HALTED = "halted"


@dataclass
class Verdict:
    action: Action = Action.CONTINUE
    state: SafetyState = SafetyState.RUNNING
    reason: str = ""
    # Set when the supervisor wants the caller to re-enable and resume.
    resume: bool = False

    @property
    def ok(self):
        return self.action is Action.CONTINUE


# Faults that are never recoverable by waiting.
TERMINAL_FAULTS = ("battery critical",)


class SafetyMonitor:
    """Composes the detectors and runs the fault state machine.

    Called once per control tick by the process that owns the servo bus.
    """

    def __init__(self, driver=None, voice=None,
                 retry_after_s=60.0, max_retries=3, verbose=True):
        self.driver = driver
        self.voice = voice if voice is not None else Voice(verbose=verbose)
        self.verbose = verbose

        self.retry_after_s = retry_after_s
        self.max_retries = max_retries

        self.servos = ServoHealthMonitor(
            joint_names=getattr(driver, "joint_names", None),
            servo_ids=getattr(driver, "servo_ids", None),
            chains=self._chains_for(driver))
        self.battery = BatteryMonitor()

        self.state = SafetyState.RUNNING
        self.retries = 0
        self.last_reason = ""
        self._relaxed_at = None
        self._last_guard_note = 0.0

    # -- setup -------------------------------------------------------------

    def start(self):
        """Read servo limits and take a first battery reading. Call once,
        before the control loop, while blocking reads are still cheap."""
        if self.driver:
            limit = self.servos.adopt_servo_limits(self.driver)
            if self.verbose:
                print(f"SafetyMonitor: servo temperature limit {limit:.0f}C "
                      f"(warn {self.servos.warn_temp_c:.0f}, "
                      f"stop {self.servos.stop_temp_c:.0f})")
            reading = self.battery.submit(self.driver.battery_voltage())
            if self.verbose and reading.voltage:
                print(f"SafetyMonitor: {self.battery.summary()}")
            # Refuse to start on a flat pack rather than stand up and drop.
            if self.battery.is_critical:
                self._halt("battery critical at startup")
                return False
        return True

    # -- per-tick ----------------------------------------------------------

    @staticmethod
    def _chains_for(driver):
        """params.SERVO_CHAINS, but only when the driver has the full robot's
        servos: the chain indices mean nothing for a subset."""
        from qbi import params
        ids = getattr(driver, "servo_ids", None)
        if ids is not None and list(ids) == list(params.SERVO_IDS):
            return params.SERVO_CHAINS
        return None

    def note_servo(self, index, state):
        """Hand over one round-robin servo sample from the control loop."""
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
            return self._halt(reason)
        return self._relax(reason, now)

    def _collect_faults(self, now):
        """Everything currently wrong, worst first."""
        faults = []

        if self.driver:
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

        report = self.servos.check(now)
        if not report.ok:
            faults.append(report.reason)

        return faults

    # -- state transitions -------------------------------------------------

    def _relax(self, reason, now):
        """Fault: torque off immediately, announce, start the retry clock."""
        self.state = SafetyState.RELAXED
        self.last_reason = reason
        self._relaxed_at = now
        self.retries += 1

        self._say(f"FAULT: {reason}")
        if self.retries > self.max_retries:
            return self._halt(f"{reason} (retries exhausted)")

        self._say(f"relaxing servos, retry {self.retries}/{self.max_retries} "
                  f"in {self.retry_after_s:.0f}s")
        self._announce("critical_fault", force=True)
        return Verdict(Action.RELAX, self.state, reason)

    def _halt(self, reason):
        """Terminal: torque off, announce, no retry."""
        self.state = SafetyState.HALTED
        self.last_reason = reason
        self._say(f"HALT: {reason}")

        if "battery" in reason:
            self._announce("battery_critical", force=True, wait=True)
        else:
            self._announce("giving_up", force=True, wait=True)
        return Verdict(Action.HALT, self.state, reason)

    def _try_recover(self, now):
        """Waiting out a fault. Check the clock, then the guards."""
        waited = now - self._relaxed_at
        if waited < self.retry_after_s:
            return Verdict(Action.RELAX, self.state, self.last_reason)

        blocked = self._recovery_blockers(now)
        if blocked:
            # Re-checked every tick, mentioned every 10 s.
            if now - self._last_guard_note > 10.0:
                self._last_guard_note = now
                self._say(f"retry held off: {'; '.join(blocked)}")
            return Verdict(Action.RELAX, self.state, "; ".join(blocked))

        self._say("guards clear, restarting servos")
        self._announce("restarting", force=True)
        self.state = SafetyState.RUNNING
        return Verdict(Action.CONTINUE, self.state, "recovered", resume=True)

    def _recovery_blockers(self, now):
        """Why it isn't safe to re-enable torque yet."""
        blockers = []

        if not self.servos.cooled_below_warn():
            blockers.append(f"servos still hot ({self.servos.check(now).hottest_c:.0f}C)")

        if self.battery.is_critical:
            blockers.append("battery critical")

        return blockers

    # -- output ------------------------------------------------------------

    def _announce(self, line, force=False, wait=False):
        if wait:
            self.voice.say_and_wait(line)
        else:
            self.voice.say(line, force=force)

    def _say(self, message):
        if self.verbose:
            print(f"  [safety] {message}")
