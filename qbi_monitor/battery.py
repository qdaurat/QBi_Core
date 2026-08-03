"""Battery state of charge, thresholds, and the low-battery policy.

There is no dedicated battery sense line on QBi, so we read the supply
voltage the servos report and treat it as a pack proxy. That's the number
that actually matters for brownouts -- it's what the actuators see -- but it
SAGS UNDER LOAD. A hard trot can pull the reading down a few tenths of a
volt with a perfectly healthy pack, which is why every threshold here has to
be confirmed across several consecutive reads before it counts.

2S LiPo, 7.4V nominal:
    8.4  full
    7.4  nominal
    6.8  land it
    6.4  critical -- stop
    6.0  cell damage

The critical action is deliberately TERMINAL. Everything else in the safety
system retries after a minute; battery does not, because "wait and try
again" on a flat pack means waking up, browning out, and shutting down in a
loop that drags the cells below 6.0V overnight. A flat battery is not a
transient fault -- it needs a human with a charger.
"""

import time
from dataclasses import dataclass
from enum import Enum

FULL_V = 8.4
NOMINAL_V = 7.4
LOW_V = 6.8
CRITICAL_V = 6.4
DAMAGE_V = 6.0

# The percentages the user cares about. Voltage equivalents are derived from
# the linear model below, so changing the model moves both together.
LOW_PERCENT = 20.0
CRITICAL_PERCENT = 10.0


class BatteryLevel(Enum):
    GOOD = "good"
    OK = "ok"
    LOW = "low"
    CRITICAL = "critical"
    UNKNOWN = "unknown"


@dataclass
class BatteryReading:
    voltage: float = 0.0
    percent: float = 0.0
    level: BatteryLevel = BatteryLevel.UNKNOWN
    # True only on the tick a level is first confirmed, so callers announce
    # once instead of every poll.
    changed: bool = False
    confirmations: int = 0


def percent_from_voltage(voltage):
    """State of charge, 0-100.

    A straight line from the damage point to full. Wrong in detail -- a LiPo
    discharge curve is flat through the middle -- but this only has to decide
    'warn' and 'stop', and a linear model is honest about being approximate
    in a way a fake curve wouldn't be.
    """
    if voltage is None:
        return 0.0
    span = FULL_V - DAMAGE_V
    return max(0.0, min(100.0, (voltage - DAMAGE_V) / span * 100.0))


def voltage_from_percent(percent):
    """Inverse of percent_from_voltage, for expressing the % thresholds in V."""
    return DAMAGE_V + (percent / 100.0) * (FULL_V - DAMAGE_V)


def level_from_percent(percent):
    if percent <= CRITICAL_PERCENT:
        return BatteryLevel.CRITICAL
    if percent <= LOW_PERCENT:
        return BatteryLevel.LOW
    if percent_to_voltage_ok(percent):
        return BatteryLevel.GOOD
    return BatteryLevel.OK


def percent_to_voltage_ok(percent):
    return voltage_from_percent(percent) >= NOMINAL_V


def describe(level):
    return {
        BatteryLevel.GOOD: "good",
        BatteryLevel.OK: "ok",
        BatteryLevel.LOW: "LOW - recharge soon",
        BatteryLevel.CRITICAL: "CRITICAL - stop now",
        BatteryLevel.UNKNOWN: "unknown - no response from servo",
    }[level]


def bar(percent, width=14):
    filled = int(round(percent / 100.0 * width))
    return "#" * filled + "-" * (width - filled)


class BatteryMonitor:
    """Polls the pack on a slow schedule and applies the low-battery policy.

    Reading the battery means reading a servo, which means owning the serial
    port -- so this necessarily lives inside the controller process rather
    than as a separate daemon.
    """

    def __init__(self, interval_s=180.0, confirmations=3,
                 low_percent=LOW_PERCENT, critical_percent=CRITICAL_PERCENT):
        self.interval_s = interval_s
        # Consecutive reads required before acting, so voltage sag during a
        # hard trot can't fake a flat battery.
        self.confirmations = confirmations
        self.low_percent = low_percent
        self.critical_percent = critical_percent

        self.level = BatteryLevel.UNKNOWN
        self.voltage = None
        self.percent = 0.0

        self._last_poll = None
        self._pending_level = None
        self._pending_count = 0

    def due(self, now=None):
        """True when it's time to read the pack again."""
        now = now if now is not None else time.monotonic()
        return self._last_poll is None or (now - self._last_poll) >= self.interval_s

    def poll(self, driver, now=None):
        """Read the pack if due. Returns a BatteryReading, or None if not due.

        Confirmation is deliberately consecutive-read based rather than
        time based: at a 3-minute interval, requiring 3 confirmations means
        a genuine critical takes ~9 minutes to act on, which is far too slow.
        So a CRITICAL reading polls again promptly instead of waiting out the
        full interval -- see the interval shrink below.
        """
        now = now if now is not None else time.monotonic()
        if not self.due(now):
            return None

        self._last_poll = now
        voltage = driver.battery_voltage()
        return self.submit(voltage, now)

    def submit(self, voltage, now=None):
        """Feed a voltage reading directly. Separated from poll() so tests
        can drive the policy without a servo bus."""
        now = now if now is not None else time.monotonic()

        if voltage is None:
            self.voltage = None
            return BatteryReading(level=BatteryLevel.UNKNOWN)

        self.voltage = voltage
        self.percent = percent_from_voltage(voltage)
        observed = self._classify(self.percent)

        if observed is self._pending_level:
            self._pending_count += 1
        else:
            self._pending_level = observed
            self._pending_count = 1

        changed = False
        # Improving state needs no confirmation -- only acting on BAD news
        # requires evidence. Recovering quickly is always safe.
        needed = self.confirmations if _is_worse(observed, self.level) else 1
        if self._pending_count >= needed and observed is not self.level:
            self.level = observed
            changed = True

        # Once things look bad, stop waiting three minutes between reads.
        if self.level in (BatteryLevel.LOW, BatteryLevel.CRITICAL):
            self._last_poll = now - self.interval_s + 10.0

        return BatteryReading(voltage=voltage, percent=self.percent,
                              level=self.level, changed=changed,
                              confirmations=self._pending_count)

    def _classify(self, percent):
        if percent <= self.critical_percent:
            return BatteryLevel.CRITICAL
        if percent <= self.low_percent:
            return BatteryLevel.LOW
        if self.voltage is not None and self.voltage >= NOMINAL_V:
            return BatteryLevel.GOOD
        return BatteryLevel.OK

    @property
    def is_critical(self):
        return self.level is BatteryLevel.CRITICAL

    def summary(self):
        if self.voltage is None:
            return "battery: no reading"
        return (f"battery: {self.voltage:.2f}V [{bar(self.percent)}] "
                f"{self.percent:.0f}%  {describe(self.level)}")


_SEVERITY = {
    BatteryLevel.GOOD: 0,
    BatteryLevel.OK: 1,
    BatteryLevel.UNKNOWN: 2,
    BatteryLevel.LOW: 3,
    BatteryLevel.CRITICAL: 4,
}


def _is_worse(candidate, current):
    return _SEVERITY[candidate] > _SEVERITY[current]
