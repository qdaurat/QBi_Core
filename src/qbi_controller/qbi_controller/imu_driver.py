"""BNO085 IMU driver via I2C (address 0x4b on /dev/i2c-1)."""
import threading
import time
import math
import board
import busio
from adafruit_bno08x import (
    BNO_REPORT_ACCELEROMETER,
    BNO_REPORT_ROTATION_VECTOR,
    BNO_REPORT_GYROSCOPE,
)
from adafruit_bno08x.i2c import BNO08X_I2C


class IMUDriver:
    """Thread-safe BNO085 IMU reader."""

    def __init__(self, i2c_address=0x4b):
        self.i2c_address = i2c_address
        self.bno = None
        self.state = {
            'accel_x': 0.0,
            'accel_y': 0.0,
            'accel_z': 0.0,
            'gyro_x': 0.0,
            'gyro_y': 0.0,
            'gyro_z': 0.0,
            'quat_i': 0.0,
            'quat_j': 0.0,
            'quat_k': 0.0,
            'quat_r': 1.0,
            'roll': 0.0,
            'pitch': 0.0,
            'yaw': 0.0,
            'last_update': time.time(),
        }
        self.lock = threading.Lock()
        self.running = False
        self.thread = None
        self._init_device()

    def _init_device(self):
        """Initialize I2C and BNO085."""
        try:
            i2c = busio.I2C(board.SCL, board.SDA)
            self.bno = BNO08X_I2C(i2c, address=self.i2c_address)

            self.bno.enable_feature(BNO_REPORT_ACCELEROMETER)
            self.bno.enable_feature(BNO_REPORT_ROTATION_VECTOR)
            self.bno.enable_feature(BNO_REPORT_GYROSCOPE)

            print(f"IMU initialized at I2C {hex(self.i2c_address)}")
        except Exception as e:
            print(f"IMU init failed: {e}")
            self.bno = None

    def start(self):
        """Start IMU polling in background thread."""
        if self.bno is None:
            print("Cannot start IMU: device not initialized")
            return
        self.running = True
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

    def stop(self):
        """Stop IMU reading."""
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)

    def _read_loop(self):
        """Background thread: continuously read IMU."""
        while self.running:
            try:
                accel_x, accel_y, accel_z = self.bno.acceleration
                gyro_x, gyro_y, gyro_z = self.bno.gyro
                quat_i, quat_j, quat_k, quat_r = self.bno.quaternion

                roll, pitch, yaw = self._quaternion_to_euler(
                    quat_i, quat_j, quat_k, quat_r)

                with self.lock:
                    self.state['accel_x'] = accel_x
                    self.state['accel_y'] = accel_y
                    self.state['accel_z'] = accel_z
                    self.state['gyro_x'] = gyro_x
                    self.state['gyro_y'] = gyro_y
                    self.state['gyro_z'] = gyro_z
                    self.state['quat_i'] = quat_i
                    self.state['quat_j'] = quat_j
                    self.state['quat_k'] = quat_k
                    self.state['quat_r'] = quat_r
                    self.state['roll'] = roll
                    self.state['pitch'] = pitch
                    self.state['yaw'] = yaw
                    self.state['last_update'] = time.time()
                time.sleep(0.02)
            except Exception as e:
                print(f"IMU read error: {e}")
                time.sleep(0.1)

    def get_state(self):
        """Return current IMU state dict."""
        with self.lock:
            return self.state.copy()

    @staticmethod
    def _quaternion_to_euler(i, j, k, r):
        """Convert quaternion (i, j, k, r) to Euler angles (roll, pitch, yaw in degrees)."""
        roll = math.atan2(2 * (r * i + j * k), 1 - 2 * (i * i + j * j))
        sin_pitch = 2 * (r * j - k * i)
        sin_pitch = max(-1, min(1, sin_pitch))
        pitch = math.asin(sin_pitch)
        yaw = math.atan2(2 * (r * k + i * j), 1 - 2 * (j * j + k * k))

        return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))
