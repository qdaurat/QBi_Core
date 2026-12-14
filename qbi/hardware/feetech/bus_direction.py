"""Half-duplex direction control for the servo bus.

The STS3215 bus is one wire that we and the servos take turns driving.

USB adapter (`/dev/ttyUSB*`): the adapter switches direction in hardware and
does not echo our bytes back. Nothing to do: `NullDirection`.

QBi_PHAT over the Pi's UART (`/dev/ttyAMA0`, GPIO14/15): the 5 V bus sits
behind two NXU0101 translators. U8 drives Pi TX onto the bus while BUS_DIR
(GPIO17, params.BUS_DIRECTION_GPIO) is HIGH and is high-Z while it is LOW;
U9 passes the bus to Pi RX all the time. R22 holds BUS_DIR low at boot, so
the bus starts released. `GpioDirection` drives BUS_DIR, which means:

1. The release (BUS_DIR low) must come after our last stop bit is on the
   wire and before the servo starts replying. PortHandler times it.
2. We hear ourselves: U9 feeds every byte we send back into our RX buffer,
   so it must be consumed before the reply is read (`echoes`).
"""

from qbi import params

TRANSMIT = 1
RECEIVE = 0


class BusDirection:
    """A bus that manages its own direction: every hook is a no-op."""

    #: True when transmitting feeds our own bytes back into RX.
    echoes = False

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


class NullDirection(BusDirection):
    """The USB adapter: direction is handled in hardware."""


class GpioDirection(BusDirection):
    """Drives U8's output-enable (BUS_DIR) from a Pi GPIO via lgpio.

    Idles in RECEIVE: a bus left in TRANSMIT is one no servo can answer on.
    """

    echoes = True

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
            # Construction never raises (callers check .available); open() does.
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

        Raises when it cannot: a bus without direction control puts garbage
        on the wire and shows up as a dozen unrelated read errors.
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
        """The pin's current level, for bus bring-up; None when not open."""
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


def for_port(port_name, verbose=True):
    """The direction strategy for a serial device, picked from its name, so
    `--port /dev/ttyUSB0` works with no other flags."""
    name = str(port_name)
    if "ttyUSB" in name or "ttyACM" in name:
        return NullDirection()
    if "ttyAMA" in name or "ttyS" in name or "serial" in name:
        return GpioDirection(verbose=verbose)
    # Unrecognised (a pty in a test, say): the no-op option.
    return NullDirection()
