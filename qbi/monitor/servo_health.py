"""Watch the servos for heat, fault flags, and a dying bus.

Fed from the controller's telemetry poll (one chain sync-read per poll, each
servo ~3 Hz), so it costs no extra bus traffic.

- **Overheating.** Thresholds derive from the servos' own
  Max_Temperature_Limit, read at startup. Crossing the stop threshold is not
  by itself a fault: these servos spike under load, so a servo must HOLD at
  or above it for OVERHEAT_SUSTAIN_S. The STS3215 firmware still shuts
  itself down at its own limit underneath this.
- **Fault flags** the servos self-report (overload, overcurrent, ...).
- **Bus dropouts.** The polls swallow read errors so a lost packet cannot
  stall the gait, which means a loose connector otherwise just makes one leg
  go quiet. Reports name the servo (joint and bus id) and how long it has
  been silent, and a chain whose servos are ALL silent as its cable/header.
"""

import time
from dataclasses import dataclass, field

# Celsius. The fallback limit is used when the servos' own can't be read
# (the STS3215 factory value is typically 70).
DEFAULT_MAX_TEMP_C = 70.0
WARN_MARGIN_C = 15.0
BACKOFF_MARGIN_C = 5.0

# How long a servo must stay at or above the stop threshold to be a fault.
OVERHEAT_SUSTAIN_S = 120.0

# The clock clears only after cooling this far below the threshold, so a
# servo flickering a degree either side of it cannot restart its countdown
# forever.
OVERHEAT_CLEAR_MARGIN_C = 2.0

# The servos flag "overvoltage" above their own Max_Voltage_Limit (factory
# 8.0 V), but a fully charged 2S LiPo is 8.4 V. Up to this pack voltage the
# flag is a printed warning, not a fault; above it, a fault as before.
OVERVOLTAGE_WARN_UP_TO_V = 8.6


@dataclass
class ServoHealthReport:
    ok: bool = True
    overheating: list = field(default_factory=list)
    hot: list = field(default_factory=list)
    faulted: list = field(default_factory=list)
    # Servos flagging overvoltage at a voltage that is only a full pack.
    high_voltage: list = field(default_factory=list)
    silent: list = field(default_factory=list)
    # Chains (params.SERVO_CHAINS names) whose servos are ALL silent: one
    # cable or header fault rather than several servo faults.
    silent_chains: list = field(default_factory=list)
    # One human-readable line per silent servo or chain, for the reason.
    silent_detail: list = field(default_factory=list)
    hottest_c: float = 0.0
    # Which servo is hottest, as "joint (id N)". Empty with no telemetry.
    hottest: str = ""
    # Longest any servo has currently been at or above the stop threshold.
    over_threshold_s: float = 0.0
    reason: str = ""


class ServoHealthMonitor:
    """Accumulates per-servo telemetry and judges whether the bus is healthy."""

    def __init__(self, joint_names=None, servo_ids=None,
                 dropout_grace_s=5.0, chains=None):
        self.joint_names = joint_names or []
        self.servo_ids = servo_ids or []
        # {chain name: [joint index, ...]} -- servos sharing one cable run.
        # None/empty disables the chain-level verdict.
        self.chains = dict(chains or {})

        self.max_temp_c = DEFAULT_MAX_TEMP_C
        self.warn_temp_c = self.max_temp_c - WARN_MARGIN_C
        self.stop_temp_c = self.max_temp_c - BACKOFF_MARGIN_C
        self.overheat_sustain_s = OVERHEAT_SUSTAIN_S
        # index -> when it first reached the stop threshold and stayed there
        self._over_since = {}

        # A servo is "silent" if it misses this fraction of reads, but only
        # after the grace time: at startup everyone has missed everything.
        self.dropout_ratio = 0.5
        self.dropout_grace_s = dropout_grace_s

        self.temperatures = {}
        self.faults = {}
        self.high_voltage = {}    # index -> volts, see OVERVOLTAGE_WARN_UP_TO_V
        self.attempts = {}
        self.successes = {}
        # index -> time of its last good reply, and failed attempts in a row
        # since: these tell a flaky connector from an unplugged one.
        self.last_seen = {}
        self.misses_in_row = {}
        self._started = None

    def adopt_servo_limits(self, driver):
        """Adopt the lowest of the servos' own Max_Temperature_Limit.

        Best-effort: unreadable servos are skipped, and with none read the
        default stays. Call once, before the control loop.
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
            self.misses_in_row[index] = self.misses_in_row.get(index, 0) + 1
            return

        self.misses_in_row[index] = 0
        self.last_seen[index] = now
        self.successes[index] = self.successes.get(index, 0) + 1
        self.temperatures[index] = state.temperature
        faults = list(state.faults)
        if "overvoltage" in faults and state.voltage <= OVERVOLTAGE_WARN_UP_TO_V:
            faults.remove("overvoltage")
            if index not in self.high_voltage:
                print(f"  [servo] warning: {self.label(index)} flags overvoltage "
                      f"at {state.voltage:.1f} V (full battery; not stopping "
                      f"below {OVERVOLTAGE_WARN_UP_TO_V} V)")
            self.high_voltage[index] = state.voltage
        else:
            self.high_voltage.pop(index, None)
        if faults:
            self.faults[index] = faults
        else:
            self.faults.pop(index, None)

    def check(self, now=None):
        """Judge current health. Cheap enough to call every tick."""
        now = now if now is not None else time.monotonic()
        report = ServoHealthReport()

        if self.temperatures:
            hottest_index = max(self.temperatures, key=self.temperatures.get)
            report.hottest_c = self.temperatures[hottest_index]
            report.hottest = self.label(hottest_index)

        for index, temperature in self.temperatures.items():
            elapsed = self._track_over_threshold(index, temperature, now)
            if elapsed is None:
                if temperature >= self.warn_temp_c:
                    report.hot.append(self._name(index))
                continue
            report.over_threshold_s = max(report.over_threshold_s, elapsed)
            if elapsed >= self.overheat_sustain_s:
                report.overheating.append(self._name(index))
            else:
                # Over the line, not yet for long: a warning (a load spike).
                report.hot.append(self._name(index))

        report.high_voltage = [self.label(i) for i in self.high_voltage]
        for index, faults in self.faults.items():
            report.faulted.append(f"{self.label(index)}: {', '.join(faults)}")

        silent_indices = self._silent_servos(now)
        report.silent = [self._name(i) for i in silent_indices]
        report.silent_chains, report.silent_detail = self._describe_silence(
            silent_indices, now)

        reasons = []
        if report.overheating:
            reasons.append(f"overheating: {', '.join(report.overheating)} "
                           f"(hottest {report.hottest} {report.hottest_c:.0f}C, "
                           f"limit {self.max_temp_c:.0f}C, "
                           f"{report.over_threshold_s / 60.0:.1f} min over)")
        if report.faulted:
            reasons.append("servo faults: " + "; ".join(report.faulted))
        if report.silent:
            reasons.append("not responding: " + "; ".join(report.silent_detail))

        report.ok = not reasons
        report.reason = " | ".join(reasons)
        return report

    def _track_over_threshold(self, index, temperature, now):
        """How long this servo has held at/above the stop threshold, or None
        if it is not over it. Clearing needs a drop of
        OVERHEAT_CLEAR_MARGIN_C, not just a dip under the line."""
        if temperature >= self.stop_temp_c:
            since = self._over_since.setdefault(index, now)
            return max(0.0, now - since)
        if temperature < self.stop_temp_c - OVERHEAT_CLEAR_MARGIN_C:
            self._over_since.pop(index, None)
            return None
        # Inside the hysteresis band: a running clock keeps running.
        since = self._over_since.get(index)
        return None if since is None else max(0.0, now - since)

    def _silent_servos(self, now):
        """Indices of servos missing most of their reads, past the grace period."""
        if self._started is None or (now - self._started) < self.dropout_grace_s:
            return []
        silent = []
        for index, attempts in sorted(self.attempts.items()):
            if attempts < 3:
                continue
            success_rate = self.successes.get(index, 0) / attempts
            if success_rate < (1.0 - self.dropout_ratio):
                silent.append(index)
        return silent

    def _describe_silence(self, silent_indices, now):
        """(chain names all silent, one line per silent chain or servo).

        A chain counts only when EVERY servo on it is silent: then the likely
        fault is the shared cable or its header.
        """
        silent = set(silent_indices)
        chains, lines, explained = [], [], set()
        for name, members in self.chains.items():
            if len(members) > 1 and silent.issuperset(members):
                chains.append(name)
                explained.update(members)
                joints = ", ".join(self._name(i) for i in members)
                lines.append(f"whole {name} chain ({joints}) -- check that "
                             f"chain's cable and its header on the board")
        for index in silent_indices:
            if index not in explained:
                lines.append(self.servo_silence(index, now))
        return chains, lines

    def servo_silence(self, index, now=None):
        """One line on how long this servo has been quiet."""
        now = now if now is not None else time.monotonic()
        misses = self.misses_in_row.get(index, 0)
        attempts = self.attempts.get(index, 0)
        ok = self.successes.get(index, 0)
        seen = self.last_seen.get(index)
        when = ("never replied" if seen is None
                else f"last reply {now - seen:.1f}s ago")
        return (f"{self.label(index)}: {when}, {misses} misses in a row, "
                f"{ok}/{attempts} reads ok")

    def label(self, index):
        """'joint (id N)' -- the name for humans, the id for the bus tools."""
        name = self._name(index)
        if 0 <= index < len(self.servo_ids):
            return f"{name} (id {self.servo_ids[index]})"
        return name

    def cooled_below_warn(self):
        """True when every servo is back under the warn threshold: the
        recovery guard, since the retry clock alone does not cool a servo."""
        if not self.temperatures:
            return True
        return max(self.temperatures.values()) < self.warn_temp_c

    def _name(self, index):
        if 0 <= index < len(self.joint_names):
            return self.joint_names[index]
        return f"servo[{index}]"
