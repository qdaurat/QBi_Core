"""Safety supervision and health monitoring for QBi.

The detectors here are pure logic -- they take numbers in and return a
verdict -- so the whole safety system is testable with synthetic samples
instead of by throwing the robot on the floor. `SafetyMonitor` composes them
and runs the fault state machine; the controller calls it once per tick.

Policy in one line: **any fault kills servo torque immediately.** No crouch,
no controlled descent -- the robot drops where it stands so it can be picked
up. It announces itself over the speaker, waits a minute, and restarts if
(and only if) the servos have cooled. A flat battery is the one fault that
never retries.

Scope note: this watches the *servos and the pack* -- temperature, fault
flags, bus dropouts, voltage. IMU-based fall detection and stuck detection
were removed deliberately as overkill for the robot's current use; the
attitude readout lives in `qbi.hardware.imu` and is telemetry only.
"""

from qbi.monitor.battery import BatteryLevel, BatteryMonitor, percent_from_voltage
from qbi.monitor.safety import Action, SafetyMonitor, SafetyState, Verdict
from qbi.monitor.servo_health import ServoHealthMonitor
from qbi.monitor.voice import Voice

__all__ = [
    "Action", "BatteryLevel", "BatteryMonitor", "SafetyMonitor",
    "SafetyState", "ServoHealthMonitor", "Verdict", "Voice",
    "percent_from_voltage",
]
