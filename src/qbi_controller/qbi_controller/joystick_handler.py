"""PS4/gamepad joystick handler using evdev."""
import threading
from evdev import InputDevice, ecodes, list_devices
from collections import defaultdict
import time


class JoystickHandler:
    """Low-level evdev-based joystick handler. Finds PS4 controller and maps inputs."""

    def __init__(self, device_path=None):
        self.device_path = device_path
        self.device = None
        self.state = {
            'left_stick_x': 0.0,
            'left_stick_y': 0.0,
            'right_stick_x': 0.0,
            'right_stick_y': 0.0,
            'button_x': False,
            'button_circle': False,
            'button_square': False,
            'button_triangle': False,
            'button_l1': False,
            'button_r1': False,
            'button_l2': False,
            'button_r2': False,
            'button_share': False,
            'button_options': False,
            'button_l3': False,
            'button_r3': False,
            'dpad_up': False,
            'dpad_down': False,
            'dpad_left': False,
            'dpad_right': False,
            'last_update': time.time(),
        }
        self.running = False
        self.thread = None
        self._connect()

    def _connect(self):
        """Find and connect to PS4 controller."""
        if self.device_path:
            try:
                self.device = InputDevice(self.device_path)
                print(f"Connected to joystick: {self.device.name}")
                return
            except Exception as e:
                print(f"Failed to connect to {self.device_path}: {e}")
                return

        devices = [InputDevice(path) for path in list_devices()]
        for device in devices:
            if 'Sony' in device.name or 'PS4' in device.name or 'Wireless' in device.name:
                self.device = device
                print(f"Auto-detected joystick: {self.device.name}")
                return

        if self.device is None:
            print("WARNING: No joystick device found. Check /dev/input/")

    def start(self):
        """Start reading joystick in background thread."""
        if self.device is None:
            print("Cannot start: no device connected")
            return
        self.running = True
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

    def stop(self):
        """Stop reading joystick."""
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)

    def _read_loop(self):
        """Background thread: continuously read evdev events."""
        while self.running:
            try:
                for event in self.device.read():
                    if event.type == ecodes.EV_ABS:
                        self._handle_axis(event)
                    elif event.type == ecodes.EV_KEY:
                        self._handle_button(event)
                    self.state['last_update'] = time.time()
            except Exception as e:
                print(f"Joystick read error: {e}")
                time.sleep(0.1)

    def _handle_axis(self, event):
        """Map analog stick / trigger events."""
        code_name = ecodes.ABS[event.code]
        val_normalized = event.value / 32768.0

        if code_name == 'ABS_X':
            self.state['left_stick_x'] = val_normalized
        elif code_name == 'ABS_Y':
            self.state['left_stick_y'] = -val_normalized
        elif code_name == 'ABS_RX':
            self.state['right_stick_x'] = val_normalized
        elif code_name == 'ABS_RY':
            self.state['right_stick_y'] = -val_normalized
        elif code_name == 'ABS_Z':
            self.state['button_l2'] = event.value > 0
        elif code_name == 'ABS_RZ':
            self.state['button_r2'] = event.value > 0
        elif code_name == 'ABS_HAT0X':
            self.state['dpad_left'] = event.value == -1
            self.state['dpad_right'] = event.value == 1
        elif code_name == 'ABS_HAT0Y':
            self.state['dpad_up'] = event.value == -1
            self.state['dpad_down'] = event.value == 1

    def _handle_button(self, event):
        """Map button press/release events."""
        code_name = ecodes.BTN[event.code]
        pressed = event.value == 1

        button_map = {
            'BTN_WEST': 'button_square',
            'BTN_NORTH': 'button_triangle',
            'BTN_EAST': 'button_circle',
            'BTN_SOUTH': 'button_x',
            'BTN_TL': 'button_l1',
            'BTN_TR': 'button_r1',
            'BTN_SELECT': 'button_share',
            'BTN_START': 'button_options',
            'BTN_THUMBL': 'button_l3',
            'BTN_THUMBR': 'button_r3',
        }

        if code_name in button_map:
            self.state[button_map[code_name]] = pressed

    def get_state(self):
        """Return current joystick state dict (non-blocking)."""
        return self.state.copy()
