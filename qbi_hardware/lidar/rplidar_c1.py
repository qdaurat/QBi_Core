"""SLAMTEC RPLidar C1 driver: a background reader that keeps the newest scan.

Same shape as the other drivers here. Construction never raises on a missing
device (check `.available`), and a slow caller can only ever skip scans, never
back up: `latest()` just hands over the most recent full turn.

The reader wakes on a timer and drains whatever arrived, instead of blocking
on every byte. At 10.5 kB/s that is ~33 wake-ups a second rather than hundreds,
and latency stays far below one 100 ms revolution.
"""

import math
import threading
import time
from dataclasses import dataclass

import numpy as np
import serial

import qbi_robot_parameters as params

from .protocol import (ANSWER_DENSE_CAPSULE, CAPSULE_SIZE, CMD_GET_HEALTH,
                       CMD_GET_INFO, CMD_STOP, DESCRIPTOR_SIZE, CapsuleDecoder,
                       express_scan, packet, parse_descriptor)

READ_PERIOD_S = 0.03
SAMPLE_RATE_HZ = 5000.0      # both of the C1's scan modes report 200 us/sample
HEALTH_NAMES = {0: "good", 1: "warning", 2: "error"}


@dataclass(frozen=True)
class LidarScan:
    """One revolution, valid returns only, in the robot's REP-103 frame."""

    angles_rad: np.ndarray       # counter-clockwise from +x (forward)
    ranges_m: np.ndarray
    samples: int                 # including the ones with no return
    rotation_hz: float
    stamp: float                 # time.monotonic() when the turn finished
    index: int

    def points(self):
        """Nx2 array of (x, y) in metres: +x forward, +y left."""
        return np.column_stack((self.ranges_m * np.cos(self.angles_rad),
                                self.ranges_m * np.sin(self.angles_rad)))


class RPLidarC1:
    def __init__(self, port=params.LIDAR_PORT, baud=params.LIDAR_BAUD,
                 mode=params.LIDAR_SCAN_MODE, verbose=True):
        self.port = port or params.LIDAR_PORT
        self.baud, self.mode, self.verbose = baud, mode, verbose
        self.info, self.health = None, None
        self._serial = None
        self._decoder = CapsuleDecoder()
        self._scan = None
        self._count = 0
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self._connect()

    # -- setup -------------------------------------------------------------

    def _connect(self):
        try:
            self._serial = serial.Serial(self.port, self.baud, timeout=0.5)
            self._serial.dtr = False     # the SDK's "motor on" line state
            self._write_stop()
            self.info = self._ask_info()
            self.health = self._ask_health()
        except (serial.SerialException, OSError, ValueError) as exc:
            self._close_port()
            return self._fail(str(exc))
        if self.verbose:
            print(f"RPLidar: model 0x{self.info['model']:02X}, firmware "
                  f"{self.info['firmware']}, health "
                  f"{HEALTH_NAMES.get(self.health, self.health)}")

    def _fail(self, message):
        if self.verbose:
            print(f"RPLidar: {message}")

    @property
    def available(self):
        return self._serial is not None

    def _write_stop(self):
        self._serial.write(packet(CMD_STOP))
        time.sleep(0.1)              # the C1 needs a moment to stop streaming
        self._serial.reset_input_buffer()

    def _ask(self, command):
        self._serial.write(packet(command))
        parsed = parse_descriptor(self._serial.read(DESCRIPTOR_SIZE))
        if parsed is None:
            raise ValueError(f"no reply to command 0x{command:02X}")
        return self._serial.read(parsed[0])

    def _ask_info(self):
        raw = self._ask(CMD_GET_INFO)
        return {"model": raw[0], "firmware": f"{raw[2]}.{raw[1]:02d}",
                "hardware": raw[3], "serial": raw[4:20].hex().upper()}

    def _ask_health(self):
        return self._ask(CMD_GET_HEALTH)[0]

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        """Spin up and start scanning. False if there is no lidar."""
        if not self.available or self._running:
            return False
        self._serial.dtr = False
        self._serial.write(express_scan(self.mode))
        parsed = parse_descriptor(self._serial.read(DESCRIPTOR_SIZE))
        if parsed != (CAPSULE_SIZE, ANSWER_DENSE_CAPSULE):
            self._fail(f"unexpected scan answer {parsed}")
            return False
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True,
                                        name="lidar")
        self._thread.start()
        return True

    def stop(self):
        """Stop scanning and the motor, and release the port."""
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._serial is not None:
            try:
                self._write_stop()
                self._serial.dtr = True  # the SDK's "motor off" line state
                time.sleep(0.05)
            except (serial.SerialException, OSError):
                pass
        self._close_port()

    def _close_port(self):
        """Closed on a helper thread. Over the old USB adapter the CP2102N
        ignored the kernel's purge request after a scan, so close() stalled for
        its full 5 s timeout. On the Pi's own UART (J9) it shouldn't, but a
        background close costs nothing and nobody should wait either way."""
        port, self._serial = self._serial, None
        if port is not None:
            threading.Thread(target=port.close, daemon=True).start()

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()
        return False

    # -- reading -----------------------------------------------------------

    def _read_loop(self):
        while self._running:
            time.sleep(READ_PERIOD_S)
            try:
                waiting = self._serial.in_waiting
                data = self._serial.read(waiting) if waiting else b""
            except (serial.SerialException, OSError) as exc:
                self._fail(f"read failed: {exc}")
                self._running = False
                return
            for angles, dists in self._decoder.feed(data):
                self._publish(angles, dists)

    def _publish(self, angles, dists):
        now = time.monotonic()
        # From the sample count, not the clock: turns finish inside 30 ms read
        # batches, so the time between them jitters by a whole read period.
        hz = SAMPLE_RATE_HZ / len(dists)
        valid = dists > 0
        yaw = math.radians(params.LIDAR_YAW_OFFSET_DEG)
        scan = LidarScan(
            angles_rad=(yaw - np.radians(angles[valid]) + np.pi) % (2 * np.pi) - np.pi,
            ranges_m=dists[valid] / 1000.0,
            samples=len(dists), rotation_hz=hz, stamp=now, index=self._count)
        with self._lock:
            self._scan = scan
            self._count += 1

    def latest(self):
        """The newest full revolution, or None. Never blocks."""
        with self._lock:
            return self._scan

    @property
    def stats(self):
        with self._lock:
            scans = self._count
        return {"scans": scans, "capsules": self._decoder.capsules,
                "bad_capsules": self._decoder.bad_capsules}
