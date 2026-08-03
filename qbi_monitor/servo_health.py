"""Watch the servos for heat, faults, and a dying bus.

Fed from the controller's existing round-robin poll, so this costs no extra
serial traffic. Each servo is refreshed about 4x/second (50Hz / 12 servos) --
plenty for temperature, which moves slowly, and adequate for fault flags.

Three failure modes, all of which previously went unnoticed:

**Overheating.** An STS3215 stalled against furniture cooks itself. The
servo has its own Max_Temperature_Limit register, so we read that at startup
and derive thresholds from what this hardware actually believes rather than
from a number typed into a source file.

**Fault flags.** The servos self-report overload, overcurrent, overvoltage
and sensor faults. The Status byte was already inside the block being read
every tick; nothing decoded it until now.

**Bus dropouts.** ServoDriver.poll_one() swallows read exceptions so a
dropped packet can't stall the gait -- correct, but it means a servo whose
connector has shaken loose just quietly stops responding and one leg goes
dead with no error anywhere. Tracking per-servo success rate catches a
failing cable before it becomes a mystery.
"""

import time
from dataclasses import dataclass, field

# Fallback thresholds in Celsius, used when the servo's own limit can't be
# read. The STS3215's factory limit is typically 70.
DEFAULT_MAX_TEMP_C = 70.0
WARN_MARGIN_C = 15.0
BACKOFF_MARGIN_C = 5.0


@dataclass
class ServoHealthReport:
    ok: bool = True
    overheating: list = field(default_factory=list)
    hot: list = field(default_factory=list)
    faulted: list = field(default_factory=list)
    silent: list = field(default_factory=list)
    hottest_c: float = 0.0
    reason: str = ""


class ServoHealthMonitor:
    """Accumulates per-servo telemetry and judges whether the bus is healthy."""

    def __init__(self, joint_names=None, servo_ids=None,
                 max_temp_c=DEFAULT_MAX_TEMP_C,
                 dropout_ratio=0.5, dropout_grace_s=5.0):
        self.joint_names = joint_names or []
        self.servo_ids = servo_ids or []

        self.max_temp_c = max_temp_c
        self.warn_temp_c = max_temp_c - WARN_MARGIN_C
        self.stop_temp_c = max_temp_c - BACKOFF_MARGIN_C

        # A servo is "silent" if it misses this fraction of reads, but only
        # after grace time -- at startup everyone has missed everything.
        self.dropout_ratio = dropout_ratio
        self.dropout_grace_s = dropout_grace_s

        self.temperatures = {}
        self.loads = {}
        self.faults = {}
        self.attempts = {}
        self.successes = {}
        self._started = None

    def adopt_servo_limits(self, driver):
        """Read each servo's own Max_Temperature_Limit and use the lowest.

        Best-effort: on any read failure we keep the default. Call once at
        startup, before the control loop.
        """
        limits = []
        for servo_id in self.servo_ids or driver.servo_ids:
            try:
                value = driver.bus.read_reg(servo_id, "Max_Temperature_Limit")
                if value and 40 <= value <= 100:
                    limits.append(float(value))
            except Exception:
                continue
        if limits:
            self.max_temp_c = min(limits)
            self.warn_temp_c = self.max_temp_c - WARN_MARGIN_C
            self.stop_temp_c = self.max_temp_c - BACKOFF_MARGIN_C
        return self.max_temp_c

    def note(self, index, state, now=None):
        """Record one round-robin sample. `state` is None on a failed read."""
        now = now if now is not None else time.monotonic()
        if self._started is None:
            self._started = now

        self.attempts[index] = self.attempts.get(index, 0) + 1
        if state is None:
            return

        self.successes[index] = self.successes.get(index, 0) + 1
        self.temperatures[index] = state.temperature
        self.loads[index] = abs(state.load)
        faults = state.faults
        if faults:
            self.faults[index] = faults
        else:
            self.faults.pop(index, None)

    def check(self, now=None):
        """Judge current health. Cheap enough to call every tick."""
        now = now if now is not None else time.monotonic()
        report = ServoHealthReport()

        if self.temperatures:
            report.hottest_c = max(self.temperatures.values())

        for index, temperature in self.temperatures.items():
            if temperature >= self.stop_temp_c:
                report.overheating.append(self._name(index))
            elif temperature >= self.warn_temp_c:
                report.hot.append(self._name(index))

        for index, faults in self.faults.items():
            report.faulted.append(f"{self._name(index)}: {', '.join(faults)}")

        report.silent = self._silent_servos(now)

        reasons = []
        if report.overheating:
            reasons.append(f"overheating: {', '.join(report.overheating)} "
                           f"({report.hottest_c:.0f}C, limit {self.max_temp_c:.0f}C)")
        if report.faulted:
            reasons.append("servo faults: " + "; ".join(report.faulted))
        if report.silent:
            reasons.append(f"not responding: {', '.join(report.silent)}")

        report.ok = not reasons
        report.reason = " | ".join(reasons)
        return report

    def _silent_servos(self, now):
        """Servos missing most of their reads, once past the grace period."""
        if self._started is None or (now - self._started) < self.dropout_grace_s:
            return []
        silent = []
        for index, attempts in self.attempts.items():
            if attempts < 3:
                continue
            success_rate = self.successes.get(index, 0) / attempts
            if success_rate < (1.0 - self.dropout_ratio):
                silent.append(self._name(index))
        return silent

    def cooled_below_warn(self):
        """True when every servo has dropped back under the warn threshold.

        The recovery guard: 60 seconds does not cool a servo that tripped at
        its limit, so waiting on the clock alone would re-enable torque into
        a still-overheated joint.
        """
        if not self.temperatures:
            return True
        return max(self.temperatures.values()) < self.warn_temp_c

    def _name(self, index):
        if 0 <= index < len(self.joint_names):
            return self.joint_names[index]
        return f"servo[{index}]"

    def summary(self):
        """One-line status, for the preflight check and periodic logging."""
        if not self.temperatures:
            return "no servo telemetry yet"
        hottest = max(self.temperatures.values())
        heaviest = max(self.loads.values()) if self.loads else 0
        responding = len(self.successes)
        return (f"{responding}/{len(self.attempts) or len(self.servo_ids)} responding, "
                f"hottest {hottest:.0f}C (limit {self.max_temp_c:.0f}C), "
                f"peak load {heaviest}")
