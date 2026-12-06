"""Half-duplex direction control for the servo bus.

The STS3215 bus is a single wire that both ends take turns driving. Something
has to decide who is driving it right now:

**USB adapter** (`/dev/ttyUSB*`) -- the adapter chip does this itself in
hardware, and never echoes what we send back at us. Nothing to do:
`NullDirection`.

**QBi_PHAT over the Pi's UART** (`/dev/ttyAMA0`, GPIO14/15) -- the bus is
5 V, pulled up by R25 (10k) and clamped by D4. Two NXU0101 single-bit
translators sit between it and the Pi's 3.3 V pins:

    U8 (TX)  Pi TXD -> bus, output-enable on BUS_DIR
    U9 (RX)  bus -> Pi RXD, always enabled

BUS_DIR is GPIO17 (J1 pin 11; params.BUS_DIRECTION_GPIO). Software owns the
turnaround:

    BUS_DIR HIGH -> U8 drives the bus          (we transmit)
    BUS_DIR LOW  -> U8 output is high-Z        (a servo may reply)

R22 (100k) holds BUS_DIR low while the Pi boots, so the bus starts released.
Two consequences follow from the schematic and both are handled here:

1. The flip to LOW must land AFTER our last stop bit is physically on the
   wire and BEFORE the servo starts answering. PortHandler times the release
   from the packet's wire time; `Return_Delay_Time` on the servo buys room
   for the second half.

2. **We hear ourselves.** U9 passes the bus to the Pi's RX all the time, and
   U8 is driving the bus while we transmit -- so every byte we send lands
   back in our own RX buffer. It has to be consumed before the real reply is
   read, hence `echoes`.

V1 board history: an SN74AHCT126 with OE on GPIO4 and a 1k/2k RX divider,
whose marginal receive levels are what QBi_PHAT replaced.
"""

import qbi_robot_parameters as params

# GPIO level meanings, named so call sites don't read as magic numbers.
TRANSMIT = 1
RECEIVE = 0


class BusDirection:
    """No-op base: a bus that manages its own direction.

    Also the USB-adapter implementation, since there the adapter chip does
    everything and there is genuinely nothing for us to do.
    """

    #: True when transmitting feeds our own bytes back into RX.
    echoes = False
    name = "auto"

    @property
    def available(self):
        return True

    def open(self):
        return self

    def begin_transmit(self):
        """Take the bus. Called immediately before write()."""

    def end_transmit(self):
        """Release the bus. Called once our bytes are physically out."""

    def close(self):
        """Release any resources and leave the bus free."""

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def describe(self):
        return f"{self.name} (no direction control needed)"


class NullDirection(BusDirection):
    """Explicit alias for the USB path, so call sites read clearly."""

    name = "usb"


class GpioDirection(BusDirection):
    """Drives the bus driver's output-enable (U8 on QBi_PHAT) from a Pi GPIO.

    Idles in RECEIVE. That matters on both ends of the object's life: a bus
    left in TRANSMIT is a bus no servo can answer on, so a crash or a plain
    forgotten close() would silently wedge every read.
    """

    echoes = True
    name = "uart"

    def __init__(self, gpio=None, chip=None, verbose=True):
        self.gpio = params.BUS_DIRECTION_GPIO if gpio is None else gpio
        self.chip = params.BUS_DIRECTION_CHIP if chip is None else chip
        self.verbose = verbose
        self._handle = None
        self._import_error = None

        try:
            import lgpio
            self._lgpio = lgpio
        except ImportError as exc:
            # Constructing never raises -- callers check .available, matching
            # every other driver in this repo. open() is where it becomes fatal.
            self._lgpio = None
            self._import_error = exc

    @property
    def available(self):
        return self._lgpio is not None

    @property
    def is_open(self):
        return self._handle is not None

    def open(self):
        """Claim the pin as an output, idling in RECEIVE.

        Unlike most drivers here this DOES raise when it can't work. A servo
        bus with no direction control doesn't degrade gracefully -- it puts
        garbage on the wire and reports it as a dozen unrelated read errors.
        Failing loudly here is far cheaper to debug.
        """
        if self._handle is not None:
            return self

        if not self.available:
            raise RuntimeError(
                f"lgpio is required to drive the bus direction pin "
                f"({self._import_error}).\n"
                f"    sudo apt install python3-lgpio\n"
                f"Or use the USB adapter instead: --port /dev/ttyUSB0")

        try:
            self._handle = self._lgpio.gpiochip_open(self.chip)
            self._lgpio.gpio_claim_output(self._handle, self.gpio, RECEIVE)
        except Exception as exc:
            self._handle = None
            raise RuntimeError(
                f"could not claim GPIO{self.gpio} on gpiochip{self.chip}: {exc}\n"
                f"Check that you can open /dev/gpiochip{self.chip} (on this Ubuntu "
                f"image the header chip belongs to 'dialout') and that nothing "
                f"else holds the pin.") from exc

        if self.verbose:
            print(f"BusDirection: GPIO{self.gpio} on gpiochip{self.chip}, "
                  f"idling in receive")
        return self

    def begin_transmit(self):
        if self._handle is not None:
            self._lgpio.gpio_write(self._handle, self.gpio, TRANSMIT)

    def end_transmit(self):
        if self._handle is not None:
            self._lgpio.gpio_write(self._handle, self.gpio, RECEIVE)

    def read_level(self):
        """Current pin level -- for the bring-up diagnostic."""
        if self._handle is None:
            return None
        return self._lgpio.gpio_read(self._handle, self.gpio)

    def close(self):
        if self._handle is None:
            return
        try:
            # Hand the bus back before letting go of the pin.
            self._lgpio.gpio_write(self._handle, self.gpio, RECEIVE)
            self._lgpio.gpio_free(self._handle, self.gpio)
            self._lgpio.gpiochip_close(self._handle)
        except Exception:
            pass
        finally:
            self._handle = None

    def describe(self):
        return (f"uart half-duplex, BUS_DIR on GPIO{self.gpio} "
                f"(gpiochip{self.chip})")


def for_port(port_name, gpio=None, chip=None, transport="auto",
             verbose=True):
    """Pick the right direction strategy for a serial device.

    `transport` is "auto" (decide from the device name), "usb", or "uart".
    Auto-detection exists so that plugging the USB adapter back in and
    passing --port /dev/ttyUSB0 just works, with no other flags. gpio/chip
    default to params.BUS_DIRECTION_GPIO / BUS_DIRECTION_CHIP.
    """
    transport = (transport or "auto").lower()

    if transport == "usb":
        return NullDirection()
    if transport == "uart":
        return GpioDirection(gpio=gpio, chip=chip, verbose=verbose)
    if transport != "auto":
        raise ValueError(f"unknown transport {transport!r}, "
                         f"expected auto/usb/uart")

    name = str(port_name)
    if "ttyUSB" in name or "ttyACM" in name:
        return NullDirection()
    if "ttyAMA" in name or "ttyS" in name or "serial" in name:
        return GpioDirection(gpio=gpio, chip=chip, verbose=verbose)

    # Unrecognised (a pty in a test, say): assume the safe, no-op option.
    return NullDirection()
