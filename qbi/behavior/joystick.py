"""PS4 / generic gamepad reader built on evdev.

Runs a background thread so the 50Hz control loop never blocks on input.
Axis ranges are read from the driver's absinfo rather than assumed, because
the same DualShock 4 reports sticks as 0..255 over some kernel drivers and
-32768..32767 over others -- hardcoding either one silently halves or
inverts the control authority on the other.
"""

import math
import threading
import time

try:
    from evdev import InputDevice, ecodes, list_devices
    EVDEV_AVAILABLE = True
except ImportError:  # pragma: no cover - depends on host
    EVDEV_AVAILABLE = False

# Substrings that identify a gamepad by device name, lowercased.
GAMEPAD_HINTS = ("wireless controller", "dualshock", "dualsense", "sony",
                 "xbox", "gamepad", "joystick", "x-box")

# evdev key code -> our logical button name. PS4 face buttons map to the
# BTN_SOUTH/EAST/NORTH/WEST group under the modern kernel driver.
BUTTON_MAP = {
    "BTN_SOUTH": "cross",
    "BTN_EAST": "circle",
    "BTN_NORTH": "triangle",
    "BTN_WEST": "square",
    "BTN_TL": "l1",
    "BTN_TR": "r1",
    "BTN_TL2": "l2",
    "BTN_TR2": "r2",
    "BTN_SELECT": "share",
    "BTN_START": "options",
    "BTN_MODE": "ps",
    "BTN_THUMBL": "l3",
    "BTN_THUMBR": "r3",
    # Older/alternate naming some drivers still use.
    "BTN_A": "cross",
    "BTN_B": "circle",
    "BTN_X": "square",
    "BTN_Y": "triangle",
}

BUTTONS = ("cross", "circle", "triangle", "square", "l1", "r1", "l2", "r2",
           "share", "options", "ps", "l3", "r3",
           "dpad_up", "dpad_down", "dpad_left", "dpad_right")

AXES = ("left_x", "left_y", "right_x", "right_y")

# The axes a real two-stick gamepad must have. This is the discriminator that
# name matching alone cannot provide: a DualShock 4 presents THREE input
# nodes -- the gamepad, a touchpad, and motion sensors -- and they all carry
# "Wireless Controller" in the name. The touchpad also reports absolute axes
# and buttons, so it passes every looser test, and picking it gives you a
# device that opens cleanly and then never reports a stick moving. Only the
# gamepad node has the RIGHT stick (ABS_RX/ABS_RY).
REQUIRED_AXES = ("ABS_X", "ABS_Y", "ABS_RX", "ABS_RY")


def looks_like_gamepad(dev):
    """True if this evdev device is a two-stick gamepad.

    Checked by capability, not by name, for the reason in REQUIRED_AXES.
    """
    if not any(hint in dev.name.lower() for hint in GAMEPAD_HINTS):
        return False

    caps = dev.capabilities()
    if ecodes.EV_ABS not in caps or ecodes.EV_KEY not in caps:
        return False

    present = set()
    for code, _info in caps.get(ecodes.EV_ABS, []):
        name = ecodes.ABS.get(code)
        if isinstance(name, (list, tuple)):
            present.update(name)
        elif name:
            present.add(name)
    return all(axis in present for axis in REQUIRED_AXES)


class JoystickHandler:
    """Non-blocking gamepad state reader.

    Stick values are normalized to [-1, 1] with Y INVERTED, so pushing the
    stick away from you (physically "up") reads positive -- which is what
    "drive forward" wants.
    """

    def __init__(self, device_path=None, deadzone=0.12, verbose=True):
        self.deadzone = deadzone
        self.verbose = verbose
        self.device = None

        self._lock = threading.Lock()
        self._axes = {name: 0.0 for name in AXES}
        self._buttons = {name: False for name in BUTTONS}
        # L2/R2 report TWICE on a DualShock 4 -- once as a digital button
        # (BTN_TL2, which trips at the first millimetre of travel) and once
        # as an analog axis (ABS_Z, thresholded at halfway). Whichever event
        # arrived last used to win, so squeezing slowly made the trigger
        # flicker on and off across the threshold. Both halves are kept here
        # and OR'd, so the trigger is down if EITHER says so and up only when
        # both agree -- which is what a modifier key needs to be.
        self._trigger_digital = {"l2": False, "r2": False}
        self._trigger_analog = {"l2": False, "r2": False}
        # Buttons seen pressed since the last was_pressed() poll. Lets the
        # 50Hz loop catch a quick tap that started and ended between ticks.
        self._edges = set()
        self._axis_ranges = {}
        self._last_event_time = 0.0

        self._running = False
        self._thread = None

        self._open(device_path)

    # -- device discovery --------------------------------------------------

    def _open(self, device_path):
        if not EVDEV_AVAILABLE:
            print("JoystickHandler: python-evdev not installed "
                  "(pip install evdev) -- running without a gamepad")
            return

        candidates = [device_path] if device_path else list_devices()
        for path in candidates:
            try:
                dev = InputDevice(path)
            except (OSError, PermissionError) as exc:
                if device_path:
                    print(f"JoystickHandler: cannot open {path}: {exc}")
                continue

            if device_path or self._looks_like_gamepad(dev):
                self.device = dev
                self._cache_axis_ranges(dev)
                if self.verbose:
                    print(f"JoystickHandler: using '{dev.name}' at {dev.path}")
                return
            dev.close()

        print("JoystickHandler: no gamepad found. Pair one and re-run, or "
              "drive the robot with --stride/--turn instead.")

    @staticmethod
    def _looks_like_gamepad(dev):
        return looks_like_gamepad(dev)

    def _cache_axis_ranges(self, dev):
        """Record each absolute axis's real min/max for normalization."""
        for code, info in dev.capabilities().get(ecodes.EV_ABS, []):
            self._axis_ranges[code] = (info.min, info.max)

    @property
    def connected(self):
        return self.device is not None

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        if self.device is None:
            return False
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        return True

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self.device:
            try:
                self.device.close()
            except Exception:
                pass

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()
        return False

    # -- event pump --------------------------------------------------------

    def _read_loop(self):
        try:
            for event in self.device.read_loop():
                if not self._running:
                    break
                if event.type == ecodes.EV_ABS:
                    self._on_abs(event)
                elif event.type == ecodes.EV_KEY:
                    self._on_key(event)
                self._last_event_time = time.monotonic()
        except OSError as exc:
            # Controller unpaired or unplugged mid-run. Zero the state so the
            # robot coasts to a stop rather than holding the last stick value.
            print(f"JoystickHandler: device lost ({exc}) -- zeroing input")
            with self._lock:
                for name in self._axes:
                    self._axes[name] = 0.0
                for name in self._buttons:
                    self._buttons[name] = False
                for name in self._trigger_digital:
                    self._trigger_digital[name] = False
                    self._trigger_analog[name] = False
            self._running = False

    def _on_abs(self, event):
        name = _code_name(ecodes.ABS, event.code)

        if name == "ABS_HAT0X":
            with self._lock:
                self._buttons["dpad_left"] = event.value < 0
                self._buttons["dpad_right"] = event.value > 0
                if event.value < 0:
                    self._edges.add("dpad_left")
                elif event.value > 0:
                    self._edges.add("dpad_right")
            return
        if name == "ABS_HAT0Y":
            with self._lock:
                self._buttons["dpad_up"] = event.value < 0
                self._buttons["dpad_down"] = event.value > 0
                if event.value < 0:
                    self._edges.add("dpad_up")
                elif event.value > 0:
                    self._edges.add("dpad_down")
            return

        # Analog triggers report as axes; treat them as buttons past halfway.
        if name in ("ABS_Z", "ABS_RZ"):
            value = self._normalize_unsigned(event.code, event.value)
            key = "l2" if name == "ABS_Z" else "r2"
            with self._lock:
                self._trigger_analog[key] = value > 0.5
                self._settle_trigger(key)
            return

        axis = {"ABS_X": "left_x", "ABS_Y": "left_y",
                "ABS_RX": "right_x", "ABS_RY": "right_y"}.get(name)
        if axis is None:
            return

        value = self._normalize_signed(event.code, event.value)
        # Screen-coordinate convention: the driver reports "stick pushed up"
        # as its axis MINIMUM. Flip so up is positive.
        if axis in ("left_y", "right_y"):
            value = -value
        with self._lock:
            self._axes[axis] = _apply_deadzone(value, self.deadzone)

    def _on_key(self, event):
        name = _code_name(ecodes.BTN, event.code) or _code_name(ecodes.KEY, event.code)
        button = BUTTON_MAP.get(name)
        if button is None:
            return
        pressed = event.value != 0  # 1 = down, 2 = autorepeat, 0 = up
        with self._lock:
            if button in self._trigger_digital:
                self._trigger_digital[button] = pressed
                self._settle_trigger(button)
            else:
                self._buttons[button] = pressed
            if pressed:
                self._edges.add(button)

    def _settle_trigger(self, key):
        """Combine a trigger's two reports into one held state. Call with
        the lock held."""
        self._buttons[key] = (self._trigger_digital[key]
                              or self._trigger_analog[key])

    def _normalize_signed(self, code, value):
        """Map a raw axis reading onto [-1, 1] using the driver's own range."""
        lo, hi = self._axis_ranges.get(code, (-32768, 32767))
        if hi == lo:
            return 0.0
        return (2.0 * (value - lo) / (hi - lo)) - 1.0

    def _normalize_unsigned(self, code, value):
        """Map a raw axis reading onto [0, 1] (for triggers)."""
        lo, hi = self._axis_ranges.get(code, (0, 255))
        if hi == lo:
            return 0.0
        return (value - lo) / (hi - lo)

    # -- state access ------------------------------------------------------

    def axis(self, name):
        with self._lock:
            return self._axes.get(name, 0.0)

    def button(self, name):
        with self._lock:
            return self._buttons.get(name, False)

    def was_pressed(self, name):
        """True if the button went down since the last call. Consumes the edge."""
        with self._lock:
            if name in self._edges:
                self._edges.discard(name)
                return True
            return False

    def snapshot(self):
        """Consistent copy of the whole input state."""
        with self._lock:
            return {
                "axes": dict(self._axes),
                "buttons": dict(self._buttons),
                "age_s": (time.monotonic() - self._last_event_time
                          if self._last_event_time else None),
            }


def _code_name(table, code):
    """evdev maps some codes to a LIST of aliases (BTN_SOUTH and BTN_A share
    one code). Normalize to a single string we can look up."""
    name = table.get(code)
    if isinstance(name, (list, tuple)):
        for candidate in name:
            if candidate in BUTTON_MAP:
                return candidate
        return name[0]
    return name


def _apply_deadzone(value, deadzone):
    """Zero out stick drift, then rescale so the usable range is still full."""
    if abs(value) < deadzone:
        return 0.0
    scaled = (abs(value) - deadzone) / (1.0 - deadzone)
    return math.copysign(min(1.0, scaled), value)
