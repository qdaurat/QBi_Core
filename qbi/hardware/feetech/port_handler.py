"""Raw serial I/O for the servo bus: open, close, move bytes.

No protocol knowledge, so the protocol layer can be tested against a fake
port. It does own the half-duplex turnaround (see bus_direction.py): taking
and releasing the bus around each write and swallowing our own echo, so
nothing above it has to know whether the PHAT UART or a USB adapter is in.
"""

import select
import threading
import time

import serial

from qbi.hardware.feetech.bus_direction import for_port
from qbi import params


class PortHandler:
    """Opens the port and moves bytes, managing bus direction as it goes."""

    # Added to the packet's wire time before releasing the bus. Releasing
    # early truncates our own last byte (seen as a short echo); releasing
    # late is just as fatal, because the servo starts replying only ~40-80 us
    # after our last stop bit (Return_Delay_Time does not buy more) and U8
    # drowns whatever it sends while BUS_DIR is still high. Measured working
    # window at 250k: -20..+40 us.
    TIMED_RELEASE_MARGIN_US = 10.0

    # The same margin for a servo still at the factory 1 Mbaud (factory setup
    # only). There the working window is only -15..0 us, so the default
    # misses every reply; mid-window still drops the odd one, which is why
    # factory setup writes blind at 1M and checks at the bus baud. Set per
    # instance: port.TIMED_RELEASE_MARGIN_US = PortHandler.MARGIN_AT_1M_US
    MARGIN_AT_1M_US = -7.5

    def __init__(self, port=params.SERIAL_PORT, baud=params.BAUD_RATE,
                 timeout=params.BUS_READ_TIMEOUT_S,
                 direction=None, tx_tail_us=0.0, verbose=False):
        self.port_name = port
        self.baud = baud
        self.timeout = timeout
        self.ser = None
        self.lock = threading.RLock()
        # Extra wait before the release, on top of the margin above.
        self.tx_tail_us = tx_tail_us
        self.direction = (direction if direction is not None
                          else for_port(port, verbose=verbose))

        # Turnaround health, checked by the tests.
        self.echo_bytes_dropped = 0
        self.echo_timeouts = 0

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def open(self):
        # Exclusive (flock): one bus owner at a time. Two would collide on the
        # half-duplex wire, and it lets the runstop daemon see who owns it.
        try:
            self.ser = serial.Serial(self.port_name, self.baud,
                                     timeout=self.timeout, exclusive=True)
        except serial.SerialException as exc:
            if "lock" in str(exc).lower():
                raise serial.SerialException(
                    f"{self.port_name} is already owned by another process "
                    f"(the servo bus is exclusive). Stop the other script "
                    f"first; `fuser -v {self.port_name}` names it.") from exc
            raise
        try:
            self.direction.open()
        except Exception:
            self.ser.close()
            self.ser = None
            raise
        return self

    def close(self):
        if self.ser is not None:
            try:
                # Let buffered writes (a torque-off) go out before closing.
                self.ser.flush()
            except Exception:
                pass
            self.ser.close()
            self.ser = None
        self.direction.close()

    @property
    def is_open(self):
        return self.ser is not None

    def describe(self):
        if self.direction.echoes:
            how = (f"half-duplex, BUS_DIR on GPIO{self.direction.gpio} "
                   f"(gpiochip{self.direction.chip})")
        else:
            how = "direction handled by the adapter"
        tail = f", tx tail {self.tx_tail_us:.0f}us" if self.tx_tail_us else ""
        return f"{self.port_name} @ {self.baud} baud, {how}{tail}"

    def write_bytes(self, data):
        """Send a packet, then hand the bus back to the servos.

        Order: clear stale RX, take the bus, write, wait out the wire time,
        release, swallow the echo.

        The half-duplex path does NOT use tcdrain: on the Pi 5 it returns
        ~3 ms after a 60 us packet, long after the servo's reply has started
        and been drowned. Instead it busy-waits the packet's exact wire time
        plus a margin, timed from after write() returns, so scheduling delay
        can only make the release later, never earlier.
        """
        payload = bytearray(data)
        with self.lock:
            self.ser.reset_input_buffer()

            self.direction.begin_transmit()
            try:
                self.ser.write(payload)
                if self.direction.echoes:
                    wire_us = len(payload) * 10 * 1_000_000.0 / self.baud
                    _busy_wait_us(wire_us + self.TIMED_RELEASE_MARGIN_US
                                  + self.tx_tail_us)
                else:
                    # USB: the adapter turns the bus around, tcdrain is fine.
                    self.ser.flush()
                    if self.tx_tail_us:
                        _busy_wait_us(self.tx_tail_us)
            finally:
                # Always release, or U8 keeps driving the line and every later
                # read fails for unrelated-looking reasons.
                self.direction.end_transmit()

            if self.direction.echoes:
                self._drain_echo(len(payload))

    def _drain_echo(self, count):
        """Consume exactly the `count` bytes we just heard ourselves send.

        An exact read, not a flush: flushing would race a fast servo reply.
        """
        if count <= 0:
            return
        echoed = self.ser.read(count)
        self.echo_bytes_dropped += len(echoed)
        if len(echoed) < count:
            # Counted, not raised: one glitch must not kill a gait.
            self.echo_timeouts += 1

    def read_bytes(self, n):
        with self.lock:
            return self.ser.read(n)

    def read_bytes_within(self, n, budget_s):
        """Read up to n bytes, waiting at most budget_s in total.

        For replies longer than the port timeout covers (a sync-read's reply
        train). On timeout returns whatever arrived, so the servos that did
        answer are still usable.
        """
        deadline = time.monotonic() + budget_s
        buf = bytearray()
        with self.lock:
            while len(buf) < n:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                waiting = self.ser.in_waiting
                if waiting:
                    buf += self.ser.read(min(waiting, n - len(buf)))
                    continue
                try:
                    ready, _, _ = select.select([self.ser.fileno()], [], [],
                                                remaining)
                except (AttributeError, OSError, ValueError):
                    # Not a real file descriptor (a test double): fall back
                    # to a short blocking read.
                    chunk = self.ser.read(n - len(buf))
                    if not chunk:
                        break
                    buf += chunk
                    continue
                if not ready:
                    break
        return bytes(buf)


def _busy_wait_us(microseconds):
    """Spin for a sub-millisecond delay; time.sleep() cannot resolve tens
    of microseconds."""
    deadline = time.perf_counter() + microseconds / 1_000_000.0
    while time.perf_counter() < deadline:
        pass
