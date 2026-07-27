"""Raw serial I/O for a FeeTech servo bus -- zero protocol knowledge.

PortHandler doesn't know what a checksum or an instruction byte is. Its only
job is opening/closing the port and moving bytes on and off the wire, so
protocol_packet_handler.py can be tested against a fake port with no real
hardware involved.
"""

import threading

import serial


class PortHandler:
    def __init__(self, port="/dev/ttyUSB0", baud=1_000_000, timeout=0.05):
        self.port_name = port
        self.baud = baud
        self.timeout = timeout
        self.ser = None
        self.lock = threading.RLock()

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def open(self):
        self.ser = serial.Serial(self.port_name, self.baud, timeout=self.timeout)

    def close(self):
        if self.ser is not None:
            self.ser.flush()  # wait for buffered writes (e.g. a torque-off) to actually go out before closing
            self.ser.close()
            self.ser = None

    def write_bytes(self, data):
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(bytearray(data))

    def read_bytes(self, n):
        return self.ser.read(n)
