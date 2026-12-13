"""Safety supervision: servo health, battery, and spoken alerts.

The detectors are pure logic fed plain numbers, so the safety system is
testable without a robot. `SafetyMonitor` composes them and runs the fault
state machine; the controller calls it once per tick.

Policy: any fault kills servo torque immediately (no crouch, no controlled
descent), announces itself, waits 60 s and retries only once the servos have
cooled, at most 3 times. A critical battery never retries. Nothing here acts
on attitude: falls and stuck detection are deliberately out of scope.
"""
