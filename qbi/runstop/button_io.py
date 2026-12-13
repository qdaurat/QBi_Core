"""The button's two wires on the Pi: ~INT in (GPIO22), the LED out (GPIO23).

ButtonInput -- an lgpio alert on both edges of ~INT. The callback only puts
(event, time) on a queue; all decisions happen in the daemon's loop.

ButtonLed -- prefers the kernel LED made by
`dtoverlay=gpio-led,gpio=23,label=qbi_button`: the kernel's `timer` trigger
blinks it, so the 5 Hz "let go" pattern keeps going through shutdown after
every process, this one included, has been killed. Without the overlay it
falls back to toggling GPIO23 from a thread (the blink then stops when the
daemon does, and R27 turns the LED back on).
"""

import os
import threading
import time

from qbi.runstop import runstop_params as rp

PRESS = "press"
RELEASE = "release"


class ButtonInput:
    def __init__(self, events, gpio=rp.BUTTON_INT_GPIO,
                 chip=rp.BUTTON_GPIO_CHIP, debounce_us=rp.BUTTON_DEBOUNCE_US):
        """`events` is a queue.Queue that receives (PRESS|RELEASE, t)."""
        import lgpio
        self._lgpio = lgpio
        self.events = events
        self.gpio = gpio
        self.chip = chip
        self.debounce_us = debounce_us
        self._handle = None
        self._callback = None

    def open(self):
        lg = self._lgpio
        self._handle = lg.gpiochip_open(self.chip)
        # ~INT is open-drain with R2 (10k) to 3V3 on the board: no pull needed.
        lg.gpio_claim_alert(self._handle, self.gpio, lg.BOTH_EDGES)
        lg.gpio_set_debounce_micros(self._handle, self.gpio, self.debounce_us)
        self._callback = lg.callback(self._handle, self.gpio, lg.BOTH_EDGES,
                                     self._on_edge)
        return self

    def is_pressed(self):
        """Active low: the LTC2955 pulls ~INT down while the button is held."""
        return self._lgpio.gpio_read(self._handle, self.gpio) == 0

    def _on_edge(self, _chip, _gpio, level, _tick):
        # level 2 is lgpio's watchdog timeout, not an edge.
        if level == 0:
            self.events.put((PRESS, time.monotonic()))
        elif level == 1:
            self.events.put((RELEASE, time.monotonic()))

    def close(self):
        if self._callback is not None:
            self._callback.cancel()
            self._callback = None
        if self._handle is not None:
            try:
                self._lgpio.gpio_free(self._handle, self.gpio)
                self._lgpio.gpiochip_close(self._handle)
            except Exception:
                pass
            self._handle = None


class ButtonLed:
    SYSFS_ROOT = "/sys/class/leds"

    def __init__(self, name=rp.LED_SYSFS_NAME, gpio=rp.BUTTON_LED_GPIO,
                 chip=rp.BUTTON_GPIO_CHIP, sysfs_root=None):
        self.path = os.path.join(sysfs_root or self.SYSFS_ROOT, name)
        self.gpio = gpio
        self.chip = chip
        self.mode = "sysfs" if os.path.isdir(self.path) else "gpio"
        self.pattern = None
        self._lgpio = None
        self._handle = None
        self._thread = None
        self._period = None
        self._wake = threading.Event()
        self._stop = threading.Event()

    def open(self):
        if self.mode == "gpio":
            import lgpio
            self._lgpio = lgpio
            self._handle = lgpio.gpiochip_open(self.chip)
            lgpio.gpio_claim_output(self._handle, self.gpio, 1)
            self._thread = threading.Thread(target=self._blinker,
                                            name="button-led", daemon=True)
            self._thread.start()
        return self

    def describe(self):
        if self.mode == "sysfs":
            return f"kernel LED {self.path}"
        return (f"GPIO{self.gpio} toggled from a thread (no gpio-led overlay: "
                f"the shutdown blink stops when the daemon is killed)")

    # -- patterns ----------------------------------------------------------------

    def solid(self):
        self._set("solid", None)

    def blink(self, hz):
        self._set(f"blink {hz:g}Hz", 0.5 / hz)

    def _set(self, pattern, half_period):
        if pattern == self.pattern:
            return
        self.pattern = pattern
        if self.mode == "sysfs":
            if half_period is None:
                self._write("trigger", "none")
                self._write("brightness", self._max_brightness())
            else:
                ms = str(int(round(half_period * 1000)))
                self._write("trigger", "timer")
                self._write("delay_on", ms)
                self._write("delay_off", ms)
        else:
            self._period = half_period
            self._wake.set()

    def _write(self, attr, value):
        with open(os.path.join(self.path, attr), "w") as f:
            f.write(str(value))

    def _max_brightness(self):
        try:
            with open(os.path.join(self.path, "max_brightness")) as f:
                return f.read().strip() or "1"
        except OSError:
            return "1"

    def _blinker(self):
        level = 1
        while not self._stop.is_set():
            period = self._period
            if period is None:
                level = 1
                self._lgpio.gpio_write(self._handle, self.gpio, 1)
                self._wake.wait()
                self._wake.clear()
                continue
            level ^= 1
            self._lgpio.gpio_write(self._handle, self.gpio, level)
            if self._wake.wait(period):
                self._wake.clear()

    def close(self, leave_pattern=False):
        """Release the LED. With leave_pattern (shutdown), a kernel LED keeps
        blinking on its own until the power goes."""
        if self.mode == "sysfs":
            if not leave_pattern:
                self.solid()
            return
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._handle is not None:
            try:
                # Freed, the pin floats and R27 lights the LED again.
                self._lgpio.gpio_free(self._handle, self.gpio)
                self._lgpio.gpiochip_close(self._handle)
            except Exception:
                pass
            self._handle = None
