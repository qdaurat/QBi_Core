"""BNO085 9-axis IMU driver.

The sensor sits on the Pi's main I2C bus (the SDA/SCL header pins, bus 1).
`i2cdetect -y 1` shows it at 0x4b on this robot; the Adafruit breakout
defaults to 0x4a and jumpers to 0x4b, so both are worth probing.

The driver polls in a background thread and publishes the latest sample
through a lock, so a 50Hz control loop can read orientation without ever
blocking on the I2C transaction.
"""

import json
import math
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from qbi import params

DEFAULT_ADDRESS = 0x4B
# Linux I2C bus number: the Pi's own SDA/SCL (GPIO2/3), shared with the
# INA226 at 0x40 on QBi_PHAT V0.
DEFAULT_BUS = 1
FALLBACK_ADDRESS = 0x4A

# Where the "this is level" reference lives. Two corrections, in order:
#   1. params.IMU_MOUNT_YAW_DEG, the sensor's yaw on the robot (a whole-number
#      rotation about z: which way its x/y point). Applied to the quaternion,
#      accel and gyro, so every sample is in the robot's REP-103 frame.
#   2. These offsets: the small residual tilt of the board, measured with the
#      robot standing flat (`qbi_imu_view --level`). Recorded AFTER step 1,
#      so they are only valid for the mount yaw they were taken with; the
#      file records it and a mismatch is reported and ignored.
CALIBRATION_PATH = Path(__file__).resolve().parent / "imu_mounting.json"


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

    def __init__(self, address=DEFAULT_ADDRESS, rate_hz=50.0, verbose=True,
                 bus=DEFAULT_BUS, mount_yaw_deg=None):
        self.mount_yaw_deg = float(params.IMU_MOUNT_YAW_DEG
                                   if mount_yaw_deg is None else mount_yaw_deg)
        self.address = address
        self.bus = bus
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
        # Mounting offsets: what the sensor reads when the robot is level.
        self._roll_offset = 0.0
        self._pitch_offset = 0.0
        self.calibrated = False
        self.load_mounting()

        self._connect()

    # -- setup -------------------------------------------------------------

    def _connect(self):
        # Exception, not just ImportError: a library that imports but then
        # refuses to load must not break the "never raises on construction"
        # promise either.
        try:
            from adafruit_bno08x import (
                BNO_REPORT_ACCELEROMETER,
                BNO_REPORT_GYROSCOPE,
                BNO_REPORT_ROTATION_VECTOR,
            )
            from adafruit_bno08x.i2c import BNO08X_I2C
        except Exception as exc:
            self._fail(f"IMU libraries missing ({exc}). "
                       "pip install --user --break-system-packages "
                       "adafruit-circuitpython-bno08x")
            return

        # Our own /dev/i2c-N adapter rather than Blinka's board/busio, which
        # on a Pi 5 under Ubuntu needs libgpiod v2 bindings just to import.
        try:
            from qbi.hardware.imu.linux_i2c import LinuxI2C
            i2c = LinuxI2C(self.bus)
        except Exception as exc:
            self._fail(f"cannot open I2C bus {self.bus}: {exc}")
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
        accel = rotate_about_z(self._sensor.acceleration, self.mount_yaw_deg)
        gyro = rotate_about_z(self._sensor.gyro, self.mount_yaw_deg)
        quat = body_quaternion(self._sensor.quaternion, self.mount_yaw_deg)
        roll, pitch, yaw = quaternion_to_euler(*quat)
        return IMUSample(
            accel=accel,
            gyro=gyro,
            quaternion=quat,
            # Reported relative to the mounting reference, so "level robot"
            # reads 0 regardless of how the board is bolted down.
            roll=_wrap_deg(roll - self._roll_offset),
            pitch=_wrap_deg(pitch - self._pitch_offset),
            yaw=_wrap_deg(yaw - self._yaw_offset),
            timestamp=time.monotonic(),
        )

    def read_raw(self):
        """Attitude in the robot's frame (mount yaw applied) WITHOUT the
        level offsets.

        Only for the calibration routine itself -- everything else wants
        read_once()/sample().
        """
        quat = body_quaternion(self._sensor.quaternion, self.mount_yaw_deg)
        roll, pitch, yaw = quaternion_to_euler(*quat)
        return roll, pitch, yaw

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

    # -- mounting calibration ---------------------------------------------

    def zero_attitude(self, samples=50, settle_s=0.5):
        """Record the CURRENT attitude as level. Run with the robot standing
        flat on a level floor.

        Without this, "upright" means the sensor board is square to gravity,
        which it never is -- so fall detection would either fire constantly
        or never fire at all. Averages several samples to beat the noise.

        Returns (roll_offset, pitch_offset) in degrees.
        """
        if not self.available:
            return None

        time.sleep(settle_s)
        rolls, pitches = [], []
        for _ in range(samples):
            try:
                roll, pitch, _ = self.read_raw()
                rolls.append(roll)
                pitches.append(pitch)
            except Exception:
                pass
            time.sleep(0.01)

        if not rolls:
            return None

        self._roll_offset = _mean_angle(rolls)
        self._pitch_offset = _mean_angle(pitches)
        self.calibrated = True
        return self._roll_offset, self._pitch_offset

    def save_mounting(self, path=CALIBRATION_PATH):
        """Persist the level reference so it survives a restart."""
        payload = {
            "roll_offset_deg": round(self._roll_offset, 4),
            "pitch_offset_deg": round(self._pitch_offset, 4),
            "mount_yaw_deg": self.mount_yaw_deg,
            "calibrated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        Path(path).write_text(json.dumps(payload, indent=2) + "\n")
        return payload

    def load_mounting(self, path=CALIBRATION_PATH):
        """Load a saved level reference. Silently does nothing if absent."""
        try:
            data = json.loads(Path(path).read_text())
        except (OSError, ValueError):
            return False
        # Files from before IMU_MOUNT_YAW_DEG existed were taken in the raw
        # sensor frame, i.e. a mount yaw of 0.
        taken_with = float(data.get("mount_yaw_deg", 0.0))
        if abs(_wrap_deg(taken_with - self.mount_yaw_deg)) > 0.01:
            if self.verbose:
                print(f"BNO085: {Path(path).name} was recorded with mount yaw "
                      f"{taken_with:g}, now {self.mount_yaw_deg:g} -- ignoring "
                      "it. Re-run qbi_imu_view --level with the robot flat.")
            return False
        self._roll_offset = float(data.get("roll_offset_deg", 0.0))
        self._pitch_offset = float(data.get("pitch_offset_deg", 0.0))
        self.calibrated = bool(data.get("calibrated_at"))
        return self.calibrated

    @property
    def mounting_offsets(self):
        return self._roll_offset, self._pitch_offset

    @property
    def stats(self):
        with self._lock:
            return {"samples": self._samples_read, "errors": self._read_errors}


def rotate_about_z(vector, degrees):
    """A sensor-frame vector expressed in the robot's frame, for a sensor
    whose +x points `degrees` CCW from the robot's +x."""
    x, y, z = vector
    if degrees == 0:
        return (x, y, z)
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return (c * x - s * y, s * x + c * y, z)


def body_quaternion(sensor_quat, mount_yaw_deg):
    """Orientation of the ROBOT from the sensor's (i, j, k, real).

    q_world_body = q_world_sensor * q_sensor_body, where q_sensor_body turns
    robot-frame vectors into sensor-frame ones: a rotation by -mount_yaw
    about z. At 180 this negates roll and pitch and shifts yaw by 180.
    """
    i1, j1, k1, w1 = sensor_quat
    if mount_yaw_deg == 0:
        return (i1, j1, k1, w1)
    half = math.radians(-mount_yaw_deg) / 2.0
    k2, w2 = math.sin(half), math.cos(half)          # (0, 0, k2, w2)
    return (i1 * w2 + j1 * k2,
            j1 * w2 - i1 * k2,
            w1 * k2 + k1 * w2,
            w1 * w2 - k1 * k2)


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


def _mean_angle(degrees):
    """Circular mean, so averaging near +/-180 doesn't land on 0."""
    x = sum(math.cos(math.radians(d)) for d in degrees)
    y = sum(math.sin(math.radians(d)) for d in degrees)
    return math.degrees(math.atan2(y, x))
