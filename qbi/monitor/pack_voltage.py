"""Battery pack voltage from the PHAT's INA226, over I2C.

Unlike the servo supply voltage battery.py reads, this needs nobody to own
the servo bus, so the app's percentage is there while the robot is idle.
Voltage only: the chip's current reading is not trusted.
"""

import fcntl
import os
import struct

from qbi import params

BUS_VOLTAGE_REGISTER = 0x02
VOLTS_PER_BIT = 1.25e-3     # INA226 datasheet, fixed
I2C_SLAVE = 0x0703          # ioctl: the address later reads/writes go to


class LinuxI2C:
    """Register reads over /dev/i2c-N with plain os + fcntl."""

    def __init__(self, bus):
        self._fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)

    def writeto_then_readfrom(self, address, out_buffer, in_buffer):
        fcntl.ioctl(self._fd, I2C_SLAVE, address)
        os.write(self._fd, bytes(out_buffer))
        data = os.read(self._fd, len(in_buffer))
        in_buffer[:len(data)] = data

    def deinit(self):
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None


class PackVoltage:
    """Reads the pack. `.available` is False with no PHAT on the bus."""

    def __init__(self, bus=params.PACK_MONITOR_I2C_BUS,
                 address=params.PACK_MONITOR_I2C_ADDRESS, i2c=None):
        self.address = address
        self._i2c = i2c
        if i2c is None:
            try:
                self._i2c = LinuxI2C(bus)
            except OSError:
                self._i2c = None
        self.available = self.read() is not None

    def read(self):
        """Volts, or None if the chip did not answer."""
        if self._i2c is None:
            return None
        raw = bytearray(2)
        try:
            self._i2c.writeto_then_readfrom(
                self.address, bytes([BUS_VOLTAGE_REGISTER]), raw)
        except OSError:
            return None
        return struct.unpack(">H", raw)[0] * VOLTS_PER_BIT

    def close(self):
        if self._i2c is not None:
            self._i2c.deinit()
            self._i2c = None
