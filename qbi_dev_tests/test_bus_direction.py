#!/usr/bin/env python3
"""Half-duplex transport tests. No serial port, no GPIO, no robot.

    python3 qbi_dev_tests/test_bus_direction.py

The turnaround is pure sequencing -- take the bus, write, drain, release,
swallow the echo -- so a fake serial port that records the order of events
tests it completely. That matters because the real failure mode (releasing
the bus a few microseconds early) corrupts packets in a way that surfaces as
a dozen unrelated-looking read errors somewhere else entirely.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_hardware.feetech.bus_direction import (  # noqa: E402
    BusDirection, GpioDirection, NullDirection, RECEIVE, TRANSMIT, for_port)
from qbi_hardware.feetech.port_handler import PortHandler  # noqa: E402


class FakeSerial:
    """Records every operation in order, and echoes writes back like the
    real half-duplex wire does."""

    def __init__(self, echo=True, reply=b""):
        self.events = []
        self.written = bytearray()
        self._rx = bytearray()
        self._echo = echo
        self._pending_reply = bytearray(reply)

    def write(self, data):
        self.events.append(("write", bytes(data)))
        self.written += data
        if self._echo:
            # The physical bus feeds our own bytes straight back at us.
            self._rx += data
        # The servo's reply follows our transmission on the wire.
        self._rx += self._pending_reply
        self._pending_reply = bytearray()
        return len(data)

    def flush(self):
        self.events.append(("flush", None))

    def reset_input_buffer(self):
        self.events.append(("reset_input", None))
        self._rx.clear()

    def read(self, n):
        chunk = bytes(self._rx[:n])
        del self._rx[:n]
        self.events.append(("read", chunk))
        return chunk

    def close(self):
        self.events.append(("close", None))


class FakeDirection(BusDirection):
    """Direction strategy that logs its flips into a shared event list."""

    def __init__(self, events, echoes=True):
        self.events = events
        self.echoes = echoes
        self.level = RECEIVE
        self.closed = False

    def begin_transmit(self):
        self.level = TRANSMIT
        self.events.append(("direction", "transmit"))

    def end_transmit(self):
        self.level = RECEIVE
        self.events.append(("direction", "receive"))

    def close(self):
        self.closed = True
        self.events.append(("direction", "closed"))


def build(echo=True, reply=b"", tx_tail_us=0.0):
    """A PortHandler wired to fakes, sharing one event log."""
    serial_port = FakeSerial(echo=echo, reply=reply)
    direction = FakeDirection(serial_port.events, echoes=echo)
    handler = PortHandler(port="/dev/fake", direction=direction,
                          tx_tail_us=tx_tail_us)
    handler.ser = serial_port
    return handler, serial_port, direction


def order(events):
    """Just the event kinds, for asserting sequence."""
    out = []
    for kind, detail in events:
        out.append(f"{kind}:{detail}" if kind == "direction" else kind)
    return out


# -- strategy selection ---------------------------------------------------

def test_usb_port_gets_no_direction_control():
    """Plugging the old adapter back in must need no extra flags."""
    strategy = for_port("/dev/ttyUSB0")
    assert isinstance(strategy, NullDirection)
    assert strategy.echoes is False, "the USB adapter does not echo"


def test_uart_port_gets_gpio_direction():
    strategy = for_port("/dev/ttyAMA0", verbose=False)
    assert isinstance(strategy, GpioDirection)
    assert strategy.echoes is True, "half-duplex over the PCB hears itself"


def test_transport_can_be_forced_either_way():
    assert isinstance(for_port("/dev/ttyAMA0", transport="usb"), NullDirection)
    assert isinstance(for_port("/dev/ttyUSB0", transport="uart", verbose=False),
                      GpioDirection)


def test_unknown_transport_is_rejected():
    try:
        for_port("/dev/ttyAMA0", transport="carrier-pigeon")
    except ValueError:
        return
    raise AssertionError("an unknown transport should not be silently accepted")


def test_unrecognised_device_defaults_to_safe_option():
    """A pty or a test double must not try to claim a GPIO."""
    assert isinstance(for_port("/tmp/some-pty"), NullDirection)


# -- the write sequence ---------------------------------------------------

def test_bus_is_held_for_the_whole_write():
    handler, port, _ = build()
    handler.write_bytes(b"\xff\xff\x0b\x02\x01\xf1")
    steps = order(port.events)

    take = steps.index("direction:transmit")
    write = steps.index("write")
    release = steps.index("direction:receive")

    assert take < write < release, (
        f"bus must be taken before the write and released after it, "
        f"got {steps}")
    # The half-duplex path must NOT use tcdrain: measured on the Pi 5 it
    # returns ~3ms after a 60us packet, holding the bus so long that every
    # servo reply started inside the window and was crushed.
    assert "flush" not in steps, "tcdrain used on the half-duplex path"


def test_release_waits_out_the_wire_time():
    """The timed release must actually span the packet's wire time."""
    import time
    handler, port, _ = build()
    payload = bytes(100)   # 1000us on the wire at 1Mbaud
    started = time.perf_counter()
    handler.write_bytes(payload)
    elapsed_us = (time.perf_counter() - started) * 1e6
    assert elapsed_us >= 1000, (
        f"released after {elapsed_us:.0f}us -- before the 1000us packet "
        f"finished transmitting; our own tail would be truncated")


def test_usb_path_still_uses_tcdrain():
    """No direction pin to race on USB -- keep the kernel's own drain."""
    handler, port, _ = build(echo=False)
    handler.write_bytes(b"\x01\x02")
    assert "flush" in order(port.events)


def test_stale_rx_is_cleared_before_taking_the_bus():
    """Whatever is sitting in the buffer predates this packet."""
    handler, port, _ = build()
    handler.write_bytes(b"\x01\x02")
    steps = order(port.events)
    assert steps.index("reset_input") < steps.index("direction:transmit")


def test_echo_is_consumed_so_it_cannot_be_read_as_the_reply():
    """The load-bearing one. Our own bytes come back; if they aren't
    swallowed, the next read returns our packet instead of the servo's."""
    packet = b"\xff\xff\x0b\x04\x02\x38\x02\xb4"
    reply = b"\xff\xff\x0b\x04\x00\x11\x22\x33"
    handler, port, _ = build(echo=True, reply=reply)

    handler.write_bytes(packet)
    assert handler.echo_bytes_dropped == len(packet)

    got = handler.read_bytes(len(reply))
    assert got == reply, (
        f"read returned {got!r} -- the echo leaked through and was mistaken "
        f"for the servo's answer")


def test_usb_path_does_not_try_to_drain_an_echo():
    """The adapter doesn't echo; draining would eat the real reply."""
    reply = b"\xff\xff\x0b\x04\x00\x99"
    handler, port, _ = build(echo=False, reply=reply)

    handler.write_bytes(b"\x01\x02\x03")
    assert handler.echo_bytes_dropped == 0
    assert handler.read_bytes(len(reply)) == reply


def test_short_echo_is_counted_not_raised():
    """One glitch must not kill a gait, but it has to be visible."""
    handler, port, _ = build(echo=False)
    handler.direction.echoes = True   # claim an echo that never arrives
    handler.write_bytes(b"\x01\x02\x03\x04")
    assert handler.echo_timeouts == 1
    assert handler.echo_bytes_dropped == 0


def test_bus_is_released_even_when_the_write_explodes():
    """A bus stuck in transmit is a bus no servo can ever answer on, so
    every later read would fail for reasons pointing nowhere near here."""
    handler, port, direction = build()

    def boom(_data):
        raise OSError("cable yanked mid-packet")

    port.write = boom
    try:
        handler.write_bytes(b"\x01\x02")
    except OSError:
        pass
    else:
        raise AssertionError("the write error should propagate")

    assert direction.level == RECEIVE, "bus left stuck in transmit"


def test_tx_tail_guard_delays_the_release():
    """The guard must sit between the drain and the release, and actually
    take time -- it exists to cover the last stop bit."""
    import time
    handler, port, _ = build(tx_tail_us=500.0)

    started = time.perf_counter()
    handler.write_bytes(b"\x01\x02")
    elapsed_us = (time.perf_counter() - started) * 1e6

    assert elapsed_us >= 400, f"tail guard did not wait, took {elapsed_us:.0f}us"
    steps = order(port.events)
    assert steps.index("write") < steps.index("direction:receive")


def test_closing_releases_the_bus():
    handler, port, direction = build()
    handler.close()
    assert direction.closed, "direction pin left claimed after close"
    assert ("close", None) in port.events


# -- the real GPIO strategy, without hardware -----------------------------

def test_gpio_direction_constructs_without_lgpio():
    """Construction never raises -- matches every other driver here."""
    strategy = GpioDirection(gpio=4, chip=4, verbose=False)
    assert strategy.gpio == 4 and strategy.chip == 4
    assert strategy.is_open is False


def test_port_handler_uses_the_configured_direction_pin():
    """PortHandler must take the pin from params, not for_port's GPIO4
    default -- QBi_PHAT V0 moved BUS_DIR to GPIO17, and toggling the old pin
    leaves the bus driver off so no servo ever answers."""
    import qbi_robot_parameters as params
    handler = PortHandler(port="/dev/ttyAMA0", verbose=False)
    assert isinstance(handler.direction, GpioDirection)
    assert handler.direction.gpio == params.BUS_DIRECTION_GPIO, \
        f"direction on GPIO{handler.direction.gpio}, params says " \
        f"GPIO{params.BUS_DIRECTION_GPIO}"
    assert handler.direction.chip == params.BUS_DIRECTION_CHIP


def test_gpio_direction_open_raises_when_unavailable():
    """A bus with no direction control puts garbage on the wire. It has to
    fail loudly here rather than degrade into mystery read errors."""
    strategy = GpioDirection(verbose=False)
    strategy._lgpio = None
    strategy._import_error = ImportError("no lgpio")
    try:
        strategy.open()
    except RuntimeError as exc:
        assert "lgpio" in str(exc)
        return
    raise AssertionError("open() should refuse to run without direction control")


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    passed = 0
    for test in tests:
        try:
            test()
        except AssertionError as exc:
            print(f"  FAIL  {test.__name__}\n        {exc}")
        except Exception as exc:  # noqa: BLE001 - report, don't hide
            print(f"  ERROR {test.__name__}\n        {type(exc).__name__}: {exc}")
        else:
            print(f"  PASS  {test.__name__}")
            passed += 1
    print(f"\n{passed}/{len(tests)} passed.")
    return 0 if passed == len(tests) else 1


if __name__ == "__main__":
    sys.exit(main())
