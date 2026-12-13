"""FeeTech STS3215 servo bus driver.

    from qbi.hardware.feetech import FeetechQBi, ServoState, describe_hardware_error
"""

from qbi.hardware.feetech.servo_bus import FeetechQBi, ServoState, describe_hardware_error

__all__ = ["FeetechQBi", "ServoState", "describe_hardware_error"]
