#!/usr/bin/env python3
"""IMU mounting: the sensor's frame -> the robot's REP-103 frame.

Hardware-free. Pins params.IMU_MOUNT_YAW_DEG's maths in bno085.py: vectors
rotate about z, the orientation quaternion is post-multiplied, and at 180
roll and pitch change sign -- so a robot tipped nose-DOWN reads pitch +
even though the sensor itself, facing backward, sees its nose go up.

    python3 qbi_dev_tests/test_imu_mounting.py
"""

import json
import math
import random
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import qbi_robot_parameters as params  # noqa: E402
from qbi_hardware.imu.bno085 import (  # noqa: E402
    BNO085, _wrap_deg, body_quaternion, quaternion_to_euler, rotate_about_z)


def euler_to_quaternion(roll, pitch, yaw):
    """(i, j, k, real) for ZYX degrees -- the inverse of quaternion_to_euler."""
    r, p, y = (math.radians(a) / 2 for a in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def rotate(q, v):
    """Rotate vector v by unit quaternion q = (i, j, k, real)."""
    i, j, k, w = q
    x, y, z = v
    # v' = v + 2w(u x v) + 2 u x (u x v), u = (i, j, k)
    cx, cy, cz = j * z - k * y, k * x - i * z, i * y - j * x
    return (x + 2 * (w * cx + j * cz - k * cy),
            y + 2 * (w * cy + k * cx - i * cz),
            z + 2 * (w * cz + i * cy - j * cx))


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


class MountTests(unittest.TestCase):
    def test_the_robot_is_mounted_backward(self):
        """USB ports to the back: sensor +x points at the robot's tail."""
        self.assertEqual(params.IMU_MOUNT_YAW_DEG, 180.0)

    def test_180_flips_x_and_y_and_keeps_z(self):
        self.assertTrue(close(rotate_about_z((1.0, 2.0, 9.8), 180), (-1.0, -2.0, 9.8)))

    def test_zero_is_the_identity(self):
        self.assertEqual(rotate_about_z((1.0, 2.0, 3.0), 0), (1.0, 2.0, 3.0))
        q = (0.1, 0.2, 0.3, math.sqrt(1 - 0.14))
        self.assertEqual(body_quaternion(q, 0), q)

    def test_90_points_sensor_x_to_the_robots_left(self):
        # Sensor +x along the robot's +y: a reading on sensor x is robot y.
        self.assertTrue(close(rotate_about_z((1.0, 0.0, 0.0), 90), (0.0, 1.0, 0.0)))

    def test_180_negates_roll_and_pitch_and_turns_yaw(self):
        rng = random.Random(3)
        for _ in range(200):
            roll, pitch, yaw = rng.uniform(-60, 60), rng.uniform(-60, 60), rng.uniform(-180, 180)
            q = euler_to_quaternion(roll, pitch, yaw)
            r2, p2, y2 = quaternion_to_euler(*body_quaternion(q, 180))
            self.assertAlmostEqual(r2, -roll, places=6)
            self.assertAlmostEqual(p2, -pitch, places=6)
            self.assertAlmostEqual(_wrap_deg(y2 - yaw - 180), 0.0, places=6)

    def test_quaternion_and_vectors_agree(self):
        """Gravity seen through the body quaternion must equal the rotated
        accelerometer: the same mount applied to both."""
        rng = random.Random(7)
        for mount in (0, 90, 180, -90, 37):
            for _ in range(50):
                q = euler_to_quaternion(rng.uniform(-50, 50), rng.uniform(-50, 50),
                                        rng.uniform(-180, 180))
                qi = (-q[0], -q[1], -q[2], q[3])          # world -> sensor
                up_sensor = rotate(qi, (0.0, 0.0, 9.81))  # what the accel reads
                qb = body_quaternion(q, mount)
                qbi = (-qb[0], -qb[1], -qb[2], qb[3])
                up_body = rotate(qbi, (0.0, 0.0, 9.81))
                self.assertTrue(close(up_body, rotate_about_z(up_sensor, mount), 1e-7),
                                f"mount {mount}")

    def test_nose_down_reads_positive_pitch_on_the_robot(self):
        """The tilt test of 2026-12-05: nose down gave SENSOR pitch -14."""
        sensor = euler_to_quaternion(0.0, -14.0, 0.0)
        _, pitch, _ = quaternion_to_euler(*body_quaternion(sensor, 180))
        self.assertAlmostEqual(pitch, 14.0, places=6)


class CalibrationFileTests(unittest.TestCase):
    def _imu(self, mount):
        imu = BNO085.__new__(BNO085)      # no I2C: just the calibration state
        imu.mount_yaw_deg, imu.verbose = float(mount), False
        imu._roll_offset = imu._pitch_offset = 0.0
        imu.calibrated = False
        return imu

    def _file(self, data):
        f = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        json.dump(data, f)
        f.close()
        return f.name

    def test_a_file_from_another_mount_is_ignored(self):
        path = self._file({"roll_offset_deg": -3.6, "pitch_offset_deg": -0.3,
                           "calibrated_at": "x"})          # pre-mount file = 0
        imu = self._imu(180)
        self.assertFalse(imu.load_mounting(path))
        self.assertEqual(imu.mounting_offsets, (0.0, 0.0))
        self.assertFalse(imu.calibrated)

    def test_a_matching_file_loads_and_round_trips(self):
        imu = self._imu(180)
        imu._roll_offset, imu._pitch_offset = 3.6, 0.3
        path = self._file({})
        imu.save_mounting(path)
        fresh = self._imu(180)
        self.assertTrue(fresh.load_mounting(path))
        self.assertEqual(fresh.mounting_offsets, (3.6, 0.3))
        self.assertEqual(json.loads(Path(path).read_text())["mount_yaw_deg"], 180.0)


if __name__ == "__main__":
    unittest.main(verbosity=1)
