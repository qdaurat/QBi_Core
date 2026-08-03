"""BNO085 9-axis IMU driver.

The sensor sits on the Pi's main I2C bus (the SDA/SCL header pins, bus 1).
`i2cdetect -y 1` shows it at 0x4b on this robot; the Adafruit breakout
defaults to 0x4a and jumpers to 0x4b, so both are worth probing.

The driver polls in a background thread and publishes the latest sample
through a lock, so a 50Hz control loop can read orientation without ever
blocking on the I2C transaction.
"""

import math
import threading
import time
from dataclasses import dataclass, field

DEFAULT_ADDRESS = 0x4B
FALLBACK_ADDRESS = 0x4A


@dataclass
class IMUSample:
    """One synchronized read of the IMU."""

    # Linear acceleration including gravity, m/s^2.
    accel: tuple = (0.0, 0.0, 0.0)
    # Angular velocity, rad/s.
    gyro: tuple = (0.0, 0.0, 0.0)
    # Orientation quaternion as (i, j, k, real).
    quaternion: tuple = (0.0, 0.0, 0.0, 1.0)
    # Orientation as Euler angles in DEGREES.
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    # time.monotonic() when this sample was taken.
    timestamp: float = field(default_factory=time.monotonic)

    def as_dict(self):
        return {
            "accel_x": self.accel[0], "accel_y": self.accel[1], "accel_z": self.accel[2],
            "gyro_x": self.gyro[0], "gyro_y": self.gyro[1], "gyro_z": self.gyro[2],
            "quat_i": self.quaternion[0], "quat_j": self.quaternion[1],
            "quat_k": self.quaternion[2], "quat_r": self.quaternion[3],
            "roll": self.roll, "pitch": self.pitch, "yaw": self.yaw,
            "timestamp": self.timestamp,
        }


class BNO085:
    """Threaded reader for a BNO085 over I2C.

    Construction never raises on a missing sensor -- check `.available`
    instead. That keeps the gait controller runnable on a robot whose IMU
    isn't wired up yet, which is the normal state before the PCB lands.
    """

    def __init__(self, address=DEFAULT_ADDRESS, rate_hz=50.0, verbose=True):
        self.address = address
        self.rate_hz = rate_hz
        self.verbose = verbose

        self._sensor = None
        self._sample = IMUSample()
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self._read_errors = 0
        self._samples_read = 0

        # Yaw drifts on a 9-DOF fusion without a magnetometer lock; this
        # offset lets callers define "forward is zero" at a known moment.
        self._yaw_offset = 0.0

        self._connect()

    # -- setup -------------------------------------------------------------

    def _connect(self):
        try:
            import board
            import busio
            from adafruit_bno08x import (
                BNO_REPORT_ACCELEROMETER,
                BNO_REPORT_GYROSCOPE,
                BNO_REPORT_ROTATION_VECTOR,
            )
            from adafruit_bno08x.i2c import BNO08X_I2C
        except ImportError as exc:
            self._fail(f"IMU libraries missing ({exc}). "
                       "pip install adafruit-circuitpython-bno08x")
            return

        try:
            i2c = busio.I2C(board.SCL, board.SDA)
        except Exception as exc:
            self._fail(f"cannot open I2C bus: {exc}")
            return

        for address in (self.address, FALLBACK_ADDRESS):
            try:
                sensor = BNO08X_I2C(i2c, address=address)
                sensor.enable_feature(BNO_REPORT_ACCELEROMETER)
                sensor.enable_feature(BNO_REPORT_GYROSCOPE)
                sensor.enable_feature(BNO_REPORT_ROTATION_VECTOR)
            except Exception as exc:
                last_error = exc
                continue

            self._sensor = sensor
            self.address = address
            if self.verbose:
                print(f"BNO085: connected at {hex(address)}")
            return

        self._fail(f"no BNO085 at {hex(self.address)} or "
                   f"{hex(FALLBACK_ADDRESS)}: {last_error}")

    def _fail(self, message):
        self._sensor = None
        if self.verbose:
            print(f"BNO085: {message}")

    @property
    def available(self):
        return self._sensor is not None

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        """Begin background polling. No-op if the sensor isn't present."""
        if not self.available or self._running:
            return False
        self._running = True
        self._thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._thread.start()
        return True

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()
        return False

    # -- polling -----------------------------------------------------------

    def _poll_loop(self):
        period = 1.0 / self.rate_hz
        next_read = time.monotonic()
        while self._running:
            try:
                sample = self.read_once()
                with self._lock:
                    self._sample = sample
                    self._samples_read += 1
            except Exception as exc:
                self._read_errors += 1
                # A few dropped I2C reads per minute are normal; only
                # complain when it becomes a pattern.
                if self._read_errors % 50 == 1:
                    print(f"BNO085: read error ({exc}) "
                          f"[{self._read_errors} total]")

            next_read += period
            sleep_for = next_read - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_read = time.monotonic()

    def read_once(self):
        """Take one synchronous reading. Raises if the sensor errors."""
        accel = tuple(self._sensor.acceleration)
        gyro = tuple(self._sensor.gyro)
        quat = tuple(self._sensor.quaternion)
        roll, pitch, yaw = quaternion_to_euler(*quat)
        return IMUSample(
            accel=accel,
            gyro=gyro,
            quaternion=quat,
            roll=roll,
            pitch=pitch,
            yaw=_wrap_deg(yaw - self._yaw_offset),
            timestamp=time.monotonic(),
        )

    # -- reading out -------------------------------------------------------

    def sample(self):
        """Latest IMUSample. Safe to call from any thread."""
        with self._lock:
            return self._sample

    def rpy(self):
        """(roll, pitch, yaw) in degrees -- the common case."""
        s = self.sample()
        return s.roll, s.pitch, s.yaw

    def zero_yaw(self):
        """Define the current heading as yaw = 0."""
        s = self.sample()
        self._yaw_offset = _wrap_deg(self._yaw_offset + s.yaw)

    @property
    def stats(self):
        with self._lock:
            return {"samples": self._samples_read, "errors": self._read_errors}


def quaternion_to_euler(i, j, k, real):
    """Quaternion (i, j, k, real) -> (roll, pitch, yaw) in degrees."""
    roll = math.atan2(2.0 * (real * i + j * k),
                      1.0 - 2.0 * (i * i + j * j))
    # Clamp guards against a domain error when the sensor reports a
    # marginally non-unit quaternion at the poles.
    sin_pitch = max(-1.0, min(1.0, 2.0 * (real * j - k * i)))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (real * k + i * j),
                     1.0 - 2.0 * (j * j + k * k))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _wrap_deg(angle):
    """Fold an angle into (-180, 180]."""
    return (angle + 180.0) % 360.0 - 180.0
