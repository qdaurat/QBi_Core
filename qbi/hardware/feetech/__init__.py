"""FeeTech STS3215 driver package for QBi.

Public surface -- consumers should depend on these, not on which internal
file (port_handler/protocol_packet_handler/servo_bus) something lives in:

    from qbi.hardware.feetech import FeetechQBi, ServoState, BROADCAST_ID, describe_hardware_error
"""

from qbi.hardware.feetech.bus_direction import BusDirection, GpioDirection, NullDirection, for_port
from qbi.hardware.feetech.protocol_packet_handler import BROADCAST_ID
from qbi.hardware.feetech.servo_bus import FeetechQBi, ServoState, describe_hardware_error

__all__ = [
    "FeetechQBi", "ServoState", "BROADCAST_ID", "describe_hardware_error",
    "BusDirection", "GpioDirection", "NullDirection", "for_port",
]
