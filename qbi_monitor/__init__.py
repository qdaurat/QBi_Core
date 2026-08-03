"""Safety supervision and health monitoring for QBi.

The detectors here are pure logic -- they take numbers in and return a
verdict -- so the whole safety system is testable with synthetic samples
instead of by throwing the robot on the floor. `SafetyMonitor` composes them
and runs the fault state machine; the controller calls it once per tick.

Policy in one line: **any fault kills servo torque immediately.** No crouch,
no controlled descent -- the robot drops where it stands so it can be picked
up. It announces itself over the speaker, waits a minute, and restarts if
(and only if) it's upright, still, and cool. A flat battery is the one fault
that never retries.
"""

from .battery import BatteryLevel, BatteryMonitor, percent_from_voltage
from .fall_detector import FallDetector, FallState, StillnessDetector
from .safety import Action, SafetyMonitor, SafetyState, Verdict
from .servo_health import ServoHealthMonitor
from .stuck_detector import StuckDetector
from .voice import Voice

__all__ = [
    "Action", "BatteryLevel", "BatteryMonitor", "FallDetector", "FallState",
    "SafetyMonitor", "SafetyState", "ServoHealthMonitor", "StillnessDetector",
    "StuckDetector", "Verdict", "Voice", "percent_from_voltage",
]
