"""Watch the servos for heat, faults, and a dying bus.

Fed from the controller's telemetry poll, so this costs no extra serial
traffic. Each poll sync-reads one chain of servos (params.SERVO_CHAINS), so
every servo is refreshed ~3x/second at the default poll rate -- plenty for
temperature, which moves slowly, and adequate for fault flags.

Three failure modes, all of which previously went unnoticed:

**Overheating.** An STS3215 stalled against furniture cooks itself. The
servo has its own Max_Temperature_Limit register, so we read that at startup
and derive thresholds from what this hardware actually believes rather than
from a number typed into a source file.

Crossing the temperature threshold is NOT by itself a fault. These servos
spike briefly under load -- a hard step, a leg catching on carpet -- and
killing torque on a transient drops the robot for no reason. A servo has to
hold at or above the threshold for OVERHEAT_SUSTAIN_S (2 minutes) before it
counts. That is a deliberate relaxation of a safety limit, so two things
guard it: the clock only clears on genuine cooling (see
OVERHEAT_CLEAR_MARGIN_C, which stops a 1-degree sensor flicker from
restarting a real 2-minute cook), and the servo's own firmware limit is
still underneath us -- the STS3215 shuts itself down at its own
Max_Temperature_Limit regardless of what this module decides.

**Fault flags.** The servos self-report overload, overcurrent, overvoltage
and sensor faults. The Status byte was already inside the block being read
every tick; nothing decoded it until now.

**Bus dropouts.** ServoDriver's polls swallow read errors so a dropped
packet can't stall the gait -- correct, but it means a servo whose connector
has shaken loose just quietly stops responding and one leg goes dead with no
error anywhere. Tracking per-servo success rate catches a failing cable
before it becomes a mystery. Reports say WHICH servo (joint and bus id), how
long since it last answered, and -- when every servo on one chain went silent
together -- that it is the chain's cable or header, not three servos.
"""

import time
from dataclasses import dataclass, field

# Fallback thresholds in Celsius, used when the servo's own limit can't be
# read. The STS3215's factory limit is typically 70.
DEFAULT_MAX_TEMP_C = 70.0
WARN_MARGIN_C = 15.0
BACKOFF_MARGIN_C = 5.0

# How long a servo must stay at or above the stop threshold before it counts
# as overheating. Transient spikes under load are normal; a sustained one is
# a servo cooking itself.
OVERHEAT_SUSTAIN_S = 120.0

# Cooling below the threshold clears the clock, but only by this margin.
# Without it a servo hovering exactly at the limit would flicker one degree
# either side and restart its 2-minute countdown forever, which is the one
# way a sustained-overheat rule can be worse than an instant one.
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
    # Longest any servo has currently been sitting at or above the stop
    # threshold. 0 when none is. Worth showing: it is the difference between
    # "warm" and "90 seconds from a shutdown".
    over_threshold_s: float = 0.0
    reason: str = ""


class ServoHealthMonitor:
    """Accumulates per-servo telemetry and judges whether the bus is healthy."""

    def __init__(self, joint_names=None, servo_ids=None,
                 max_temp_c=DEFAULT_MAX_TEMP_C,
                 dropout_ratio=0.5, dropout_grace_s=5.0,
                 overheat_sustain_s=OVERHEAT_SUSTAIN_S, chains=None):
        self.joint_names = joint_names or []
        self.servo_ids = servo_ids or []
        # {chain name: [joint index, ...]} -- servos sharing one cable run.
        # None/empty disables the chain-level verdict.
        self.chains = dict(chains or {})

        self.max_temp_c = max_temp_c
        self.warn_temp_c = max_temp_c - WARN_MARGIN_C
        self.stop_temp_c = max_temp_c - BACKOFF_MARGIN_C
        self.overheat_sustain_s = overheat_sustain_s
        # index -> when it first reached the stop threshold and stayed there
        self._over_since = {}

        # A servo is "silent" if it misses this fraction of reads, but only
        # after grace time -- at startup everyone has missed everything.
        self.dropout_ratio = dropout_ratio
        self.dropout_grace_s = dropout_grace_s

        self.temperatures = {}
        self.loads = {}
        self.faults = {}
        self.high_voltage = {}    # index -> volts, see OVERVOLTAGE_WARN_UP_TO_V
        self.attempts = {}
        self.successes = {}
        # index -> monotonic time of its last good reply, and how many
        # attempts in a row have failed since. The two numbers that tell "a
        # flaky connector" (misses scattered, recent reply) from "unplugged"
        # (long streak, last reply long ago).
        self.last_seen = {}
        self.misses_in_row = {}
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
            self.misses_in_row[index] = self.misses_in_row.get(index, 0) + 1
            return

        self.misses_in_row[index] = 0
        self.last_seen[index] = now
        self.successes[index] = self.successes.get(index, 0) + 1
        self.temperatures[index] = state.temperature
        self.loads[index] = abs(state.load)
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
                # Over the line but not for long enough to be a fault. Warn,
                # keep walking; this is the spike case the sustain exists for.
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
        if it is not over it.

        Clearing needs a real drop, not just dipping back under the line --
        otherwise a servo parked at exactly the threshold flickers a degree
        and restarts its countdown indefinitely, never faulting however long
        it cooks.
        """
        if temperature >= self.stop_temp_c:
            since = self._over_since.setdefault(index, now)
            return max(0.0, now - since)
        if temperature < self.stop_temp_c - OVERHEAT_CLEAR_MARGIN_C:
            self._over_since.pop(index, None)
            return None
        # Inside the hysteresis band, and within sensor noise of the
        # threshold: if the clock was already running it keeps running, so a
        # servo hovering on the line still trips. Only a real drop stops it.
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

        A chain counts only when EVERY servo on it is silent -- then the
        likely fault is the shared cable or its header, and saying so beats
        listing three servos and leaving the reader to spot the pattern.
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
        hottest_index = max(self.temperatures, key=self.temperatures.get)
        hottest = self.temperatures[hottest_index]
        heaviest = max(self.loads.values()) if self.loads else 0
        responding = len(self.successes)
        line = (f"{responding}/{len(self.attempts) or len(self.servo_ids)} responding, "
                f"hottest {hottest:.0f}C at {self.label(hottest_index)} "
                f"(limit {self.max_temp_c:.0f}C), peak load {heaviest}")
        over = self.check().over_threshold_s
        if over > 0:
            line += (f", over threshold {over:.0f}s of "
                     f"{self.overheat_sustain_s:.0f}s")
        return line
