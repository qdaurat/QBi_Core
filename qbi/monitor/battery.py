"""Battery state of charge, thresholds, and the low-battery policy.

The pack voltage is read from a servo (its supply voltage), which is what the
actuators actually see but SAGS UNDER LOAD: a hard trot pulls it down a few
tenths of a volt on a healthy pack. So bad news must be confirmed over
several consecutive reads before it counts.

2S LiPo: 8.4 V full, 7.4 V nominal, 6.0 V cell damage. Warn at 20 %, halt
at 10 %. Critical is TERMINAL: retrying on a flat pack browns out and
restarts in a loop that drags the cells below 6.0 V.
"""

import time
from dataclasses import dataclass
from enum import Enum

FULL_V = 8.4
NOMINAL_V = 7.4
DAMAGE_V = 6.0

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
    # True only on the read that confirms a new level, so callers announce
    # it once.
    changed: bool = False


def percent_from_voltage(voltage):
    """State of charge, 0-100: a straight line from DAMAGE_V to FULL_V.

    Wrong in detail (a LiPo curve is flat in the middle), but it only has to
    decide 'warn' and 'stop'.
    """
    if voltage is None:
        return 0.0
    span = FULL_V - DAMAGE_V
    return max(0.0, min(100.0, (voltage - DAMAGE_V) / span * 100.0))


def voltage_from_percent(percent):
    """Inverse of percent_from_voltage, for expressing the % thresholds in V."""
    return DAMAGE_V + (percent / 100.0) * (FULL_V - DAMAGE_V)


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
    """Polls the pack every `interval_s` and applies the low-battery policy.

    Reading it means reading a servo, so this lives in the process that owns
    the bus.
    """

    def __init__(self, interval_s=180.0, confirmations=3):
        self.interval_s = interval_s
        # Consecutive bad reads required before acting.
        self.confirmations = confirmations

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
        """Read the pack if due. Returns a BatteryReading, or None if not due."""
        now = now if now is not None else time.monotonic()
        if not self.due(now):
            return None

        self._last_poll = now
        voltage = driver.battery_voltage()
        return self.submit(voltage, now)

    def submit(self, voltage, now=None):
        """Apply the policy to one voltage reading (None = no reply)."""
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
        # Only bad news needs confirming; believing an improvement is safe.
        needed = self.confirmations if _is_worse(observed, self.level) else 1
        if self._pending_count >= needed and observed is not self.level:
            self.level = observed
            changed = True

        # Once LOW or CRITICAL, re-read every 10 s rather than every
        # interval, so confirmations take seconds, not 3 x 3 minutes.
        if self.level in (BatteryLevel.LOW, BatteryLevel.CRITICAL):
            self._last_poll = now - self.interval_s + 10.0

        return BatteryReading(voltage=voltage, percent=self.percent,
                              level=self.level, changed=changed)

    def _classify(self, percent):
        if percent <= CRITICAL_PERCENT:
            return BatteryLevel.CRITICAL
        if percent <= LOW_PERCENT:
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
