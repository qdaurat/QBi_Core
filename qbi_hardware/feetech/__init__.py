"""FeeTech STS3215 driver package for QBi.

Public surface -- consumers should depend on these, not on which internal
file (port_handler/protocol_packet_handler/servo_bus) something lives in:

    from qbi_hardware.feetech import FeetechQBi, ServoState, BROADCAST_ID, describe_hardware_error
"""

from .bus_direction import BusDirection, GpioDirection, NullDirection, for_port
from .protocol_packet_handler import BROADCAST_ID
from .servo_bus import FeetechQBi, ServoState, describe_hardware_error

__all__ = [
    "FeetechQBi", "ServoState", "BROADCAST_ID", "describe_hardware_error",
    "BusDirection", "GpioDirection", "NullDirection", "for_port",
]
