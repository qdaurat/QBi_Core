"""Raw serial I/O for a FeeTech servo bus -- zero protocol knowledge.

PortHandler doesn't know what a checksum or an instruction byte is. Its only
job is opening/closing the port and moving bytes on and off the wire, so
protocol_packet_handler.py can be tested against a fake port with no real
hardware involved.

It DOES own one piece of electrical reality: who is currently allowed to
drive the half-duplex bus. See bus_direction.py -- over the USB adapter that
is nobody's problem, but over the custom PCB's UART link the turnaround and
the resulting self-echo are both handled here, once, so nothing above this
file has to know which cable is plugged in.
"""

import threading
import time

import serial

from .bus_direction import BusDirection, NullDirection, for_port
import qbi_robot_parameters as params


class PortHandler:
    """Opens the port and moves bytes, managing bus direction as it goes."""

    def __init__(self, port="/dev/ttyAMA0", baud=1_000_000,
                 timeout=params.BUS_READ_TIMEOUT_S,
                 direction=None, transport="auto", tx_tail_us=0.0,
                 verbose=False):
        self.port_name = port
        self.baud = baud
        self.timeout = timeout
        self.ser = None
        self.lock = threading.RLock()

        # How long to wait after tcdrain() before releasing the bus. Some
        # drivers report the FIFO empty while the shift register is still
        # clocking out the final stop bit; releasing then would truncate our
        # own last byte. Default 0 -- raise it only if measurement says so
        # (qbi_dev_tests/test_uart_bus.py sweeps this).
        self.tx_tail_us = tx_tail_us

        self.direction = direction if direction is not None else for_port(
            port, transport=transport, verbose=verbose)

        # Diagnostics, read by the bring-up tooling.
        self.echo_bytes_dropped = 0
        self.echo_timeouts = 0
        self.last_turnaround_s = 0.0

    # -- lifecycle ---------------------------------------------------------

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def open(self):
        self.ser = serial.Serial(self.port_name, self.baud, timeout=self.timeout)
        try:
            self.direction.open()
        except Exception:
            # Don't leave a half-open port behind if the GPIO claim fails.
            self.ser.close()
            self.ser = None
            raise
        return self

    def close(self):
        if self.ser is not None:
            try:
                # Wait for buffered writes (e.g. a torque-off) to actually go
                # out before closing -- dropping those would leave servos
                # energised after a deliberate shutdown.
                self.ser.flush()
            except Exception:
                pass
            self.ser.close()
            self.ser = None
        self.direction.close()

    @property
    def is_open(self):
        return self.ser is not None

    # -- moving bytes ------------------------------------------------------

    # Fixed safety margin added to the computed wire time before releasing
    # the bus. Covers the (small) lag between write() returning and the UART
    # actually starting to shift bits out. Releasing EARLY truncates our own
    # packet; the echo drain detects that (short echo -> echo_timeouts).
    TIMED_RELEASE_MARGIN_US = 80.0

    def write_bytes(self, data):
        """Send a packet, then hand the bus back to the servos.

        Ordering matters and is deliberate:
          1. clear stale RX      -- anything left over is not our reply
          2. take the bus
          3. write + wait out the wire time (see below)
          4. optional tail guard
          5. release the bus     -- as early as correctness allows
          6. swallow our echo    -- see bus_direction, half-duplex hears itself

        Step 3 deliberately does NOT use tcdrain on the half-duplex path.
        Measured on the Pi 5's PL011, tcdrain returns ~3ms after a 60us
        packet -- it sleeps in scheduler quanta, not bit times -- which kept
        the buffer driving the bus long after our last stop bit and crushed
        every servo reply that began inside that window. Instead: write()
        hands the bytes to the kernel (the UART starts draining immediately),
        and we busy-wait the packet's exact wire time plus a small margin.
        The timestamp is taken AFTER write() returns, so scheduling delays
        can only make the release later than the true end of transmission,
        never earlier.
        """
        payload = bytearray(data)
        with self.lock:
            started = time.monotonic()
            self.ser.reset_input_buffer()

            self.direction.begin_transmit()
            try:
                self.ser.write(payload)
                if self.direction.echoes:
                    # Half-duplex turnaround: timed release, not tcdrain.
                    wire_us = len(payload) * 10 * 1_000_000.0 / self.baud
                    _busy_wait_us(wire_us + self.TIMED_RELEASE_MARGIN_US
                                  + self.tx_tail_us)
                else:
                    # USB adapter: direction is handled in hardware, nothing
                    # is waiting on our release, so tcdrain's slack is fine.
                    self.ser.flush()
                    if self.tx_tail_us:
                        _busy_wait_us(self.tx_tail_us)
            finally:
                # Even if the write raised, the bus must go back to receive --
                # otherwise the buffer keeps driving the line and every
                # subsequent read on this bus fails for unrelated-looking
                # reasons.
                self.direction.end_transmit()

            if self.direction.echoes:
                self._drain_echo(len(payload))

            self.last_turnaround_s = time.monotonic() - started

    def _drain_echo(self, count):
        """Consume the `count` bytes we just heard ourselves transmit.

        Reading an exact count is deterministic; flushing the buffer and
        hoping would race against a fast servo reply and eat the answer.
        """
        if count <= 0:
            return
        echoed = self.ser.read(count)
        self.echo_bytes_dropped += len(echoed)
        if len(echoed) < count:
            # Short echo means the loopback isn't behaving as the schematic
            # implies. Counted rather than raised: one glitch shouldn't kill
            # a gait, but a rising count is a real signal during bring-up.
            self.echo_timeouts += 1

    def read_bytes(self, n):
        with self.lock:
            return self.ser.read(n)

    # -- diagnostics -------------------------------------------------------

    def describe(self):
        return (f"{self.port_name} @ {self.baud} baud, "
                f"{self.direction.describe()}"
                + (f", tx tail {self.tx_tail_us:.0f}us" if self.tx_tail_us else ""))

    @property
    def stats(self):
        return {
            "echo_bytes_dropped": self.echo_bytes_dropped,
            "echo_timeouts": self.echo_timeouts,
            "last_turnaround_ms": self.last_turnaround_s * 1000.0,
        }


def _busy_wait_us(microseconds):
    """Spin for a sub-millisecond delay.

    time.sleep() can't resolve tens of microseconds -- its floor is a
    scheduler tick, which would overshoot by more than the whole window we're
    trying to hit. Spinning is wasteful but this runs for well under 100us.
    """
    deadline = time.perf_counter() + microseconds / 1_000_000.0
    while time.perf_counter() < deadline:
        pass


__all__ = ["PortHandler", "BusDirection", "NullDirection", "for_port"]
