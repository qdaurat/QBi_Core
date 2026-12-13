"""Minimal busio-style I2C over Linux's /dev/i2c-N, for adafruit_bno08x.

Adafruit's BNO08x library only needs an object with try_lock / unlock /
writeto / readfrom_into / writeto_then_readfrom. The usual source of one is
Blinka's `board` + `busio`, but on a Pi 5 under Ubuntu `import board` demands
libgpiod v2 Python bindings (Ubuntu ships v1.6) -- a whole GPIO stack pulled
in just to open an I2C bus. This is the same thing in ~40 lines of os+fcntl,
the way qbi.eyes/ssd1306.py already talks to its panels, and it can open any
bus number rather than only the one `board` calls SCL/SDA.
"""

import fcntl
import os
import threading

I2C_SLAVE = 0x0703


class LinuxI2C:
    def __init__(self, bus=1):
        self.bus = bus
        self._fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
        self._lock = threading.Lock()
        self._address = None

    # -- busio's locking protocol --------------------------------------------

    def try_lock(self):
        return self._lock.acquire(blocking=False)

    def unlock(self):
        self._lock.release()

    # -- transfers ---------------------------------------------------------

    def _select(self, address):
        if address != self._address:
            fcntl.ioctl(self._fd, I2C_SLAVE, address)
            self._address = address

    def writeto(self, address, buffer, *, start=0, end=None):
        data = bytes(buffer[start:end])
        if not data:
            # adafruit_bus_device probes with an empty write; i2c-dev can't
            # express a zero-length write, and the first real transfer
            # reports a missing device anyway.
            return
        self._select(address)
        os.write(self._fd, data)

    def readfrom_into(self, address, buffer, *, start=0, end=None):
        end = len(buffer) if end is None else end
        self._select(address)
        data = os.read(self._fd, end - start)
        buffer[start:start + len(data)] = data

    def writeto_then_readfrom(self, address, out_buffer, in_buffer, *,
                              out_start=0, out_end=None, in_start=0,
                              in_end=None):
        self.writeto(address, out_buffer, start=out_start, end=out_end)
        self.readfrom_into(address, in_buffer, start=in_start, end=in_end)

    def deinit(self):
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None
