"""Starts exactly the parts a scenario names, using the robot's real classes.

Parts: camera, yolo, lidar, map, stream, control, imu, servos. "servos" makes
the control loop drive a dry ServoDriver (dry_bus.py: real driver, simulated
wire, nothing moves) with the safety monitor; "imu" starts the real BNO085. Each one's threads are tagged
as it starts, so the CPU can be attributed afterwards. Order matters for that:
PyTorch only creates its worker threads on the first inference.
"""

import os
import subprocess
import threading
import time

import cv2
import numpy as np

from qbi_behavior.vision_source import VisionSource
from qbi_hardware.lidar import OccupancyMap, RPLidarC1
from qbi_vision.camera import Camera, CameraError
from qbi_vision.webstream import MJPEGServer

from .control_probe import ControlProbe
from .cpu_probe import thread_ids
from .replay import replay_pipeline

BENCH_PORT = 18080


class PerceptionRig:
    def __init__(self, cfg, parts, probe, camera_mode="replay", port=None,
                 host="127.0.0.1", viewers=True):
        self.cfg, self.parts, self.probe = cfg, set(parts), probe
        self.camera_mode, self.camera_source = camera_mode, None
        self.port, self.host, self.want_viewers = port or BENCH_PORT, host, viewers
        self.camera = self.vision = self.lidar = self.grid = None
        self.server = self.control = self.imu = None
        self.inference_s, self.people = [], []
        self.map_s = []
        self._threads, self._viewers = [], []
        self._running = True
        self.status = ""

    def _tagged(self, group, start):
        before = thread_ids()
        result = start()
        self.probe.tag(thread_ids() - before, group)
        return result

    # -- bring-up ----------------------------------------------------------

    def start(self):
        # Threads inherit affinity from whoever creates them, so the main thread
        # steps onto YOLO's cores only while YOLO's threads are being created.
        cores = set(self.cfg.get("yolo_cores") or ())
        others = set(range(os.cpu_count())) - cores
        if cores:
            os.sched_setaffinity(0, others)
        if self.parts & {"camera", "yolo"}:
            self._tagged("camera", self._open_camera)
        if "yolo" in self.parts:
            if cores:
                os.sched_setaffinity(0, cores)
            self._tagged("yolo", self._start_yolo)
            if cores:
                os.sched_setaffinity(0, others)
        if self.parts & {"lidar", "map"}:
            self._tagged("lidar", self._start_lidar)
        if "map" in self.parts:
            self.grid = OccupancyMap()
            self._tagged("map", lambda: self._spawn(self._map_loop, "map"))
        if "stream" in self.parts:
            self._tagged("stream", self._start_stream)
        if "imu" in self.parts:
            self._tagged("imu", self._start_imu)
        if self.parts & {"control", "servos"}:
            driver = None
            if "servos" in self.parts:
                from .dry_bus import dry_servo_driver
                driver = dry_servo_driver()
            self.control = ControlProbe(driver=driver, imu=self.imu)
            self._tagged("control", self.control.start)
        return self

    def _open_camera(self):
        c = self.cfg
        def open_with(pipeline):
            return Camera(width=c["width"], height=c["height"], fps=c["fps"],
                          rotate=c["rotate"], pipeline=pipeline,
                          verbose=False).open()
        if self.camera_mode in ("live", "auto"):
            try:
                self.camera = open_with(None)
                self.camera_source = "live"
                return
            except CameraError:
                if self.camera_mode == "live":
                    raise
        self.camera = open_with(replay_pipeline(c["width"], c["height"], c["fps"]))
        self.camera_source = "replay"

    def _start_yolo(self):
        c = self.cfg
        self.vision = VisionSource(
            rate_hz=c["yolo_hz"], width=c["width"], height=c["height"],
            fps=c["fps"], rotate=c["rotate"], imgsz=c["imgsz"],
            threads=c.get("omp_threads") or c["yolo_threads"],
            annotate="stream" in self.parts,
            verbose=False)
        if not self.vision.available:
            raise RuntimeError("YOLO is not available")
        self.vision.camera = self.camera
        self.camera.open = lambda: self.camera        # already running
        detect = self.vision.detector.detect

        def timed(frame):
            began = time.perf_counter()
            found = detect(frame)
            self.inference_s.append(time.perf_counter() - began)
            self.people.append(len(found))
            return found

        self.vision.detector.detect = timed
        self.vision.start()
        deadline = time.monotonic() + 20
        while len(self.inference_s) < 3 and time.monotonic() < deadline:
            time.sleep(0.02)          # PyTorch's workers exist after this

    def _start_imu(self):
        from qbi_hardware.imu.bno085 import BNO085
        self.imu = BNO085(verbose=False)
        if not self.imu.available:
            raise RuntimeError("IMU not available")
        self.imu.start()
        time.sleep(0.2)

    def _start_lidar(self):
        self.lidar = RPLidarC1(verbose=False)       # params.LIDAR_PORT, J9
        if not self.lidar.start():
            raise RuntimeError("lidar did not start")
        deadline = time.monotonic() + 8
        while self.lidar.latest() is None and time.monotonic() < deadline:
            time.sleep(0.02)

    def _start_stream(self):
        channels = [n for n, on in (("camera", self.camera), ("map", "map" in self.parts)) if on]
        self.server = MJPEGServer(port=self.port, host=self.host, channels=channels,
                                  title="QBi camera + lidar")
        self.server.start()
        if self.camera:               # the map thread publishes its own image
            self._spawn(self._stream_loop, "stream")
        if self.want_viewers:
            for name in channels:
                url = f"http://127.0.0.1:{self.port}/{name}/stream.mjpg"
                view = subprocess.Popen(["curl", "-s", "-N", "-o", "/dev/null", url])
                self._viewers.append(view)
                self.probe.viewers.append(view.pid)
            deadline = time.monotonic() + 5
            while self.server.viewers < len(channels) and time.monotonic() < deadline:
                time.sleep(0.02)
            time.sleep(0.3)           # let the handler threads appear to be tagged

    def _spawn(self, target, name):
        thread = threading.Thread(target=target, daemon=True, name=name)
        thread.start()
        self._threads.append(thread)

    # -- worker loops ------------------------------------------------------

    def _map_loop(self):
        period, next_tick, last = 1.0 / self.cfg["map_hz"], time.monotonic(), -1
        while self._running:
            scan = self.lidar.latest()
            if scan is not None and scan.index != last:
                last = scan.index
                began = time.perf_counter()
                self.grid.integrate(scan.angles_rad, scan.ranges_m)
                image = self.grid.render(scan, label=self.status)
                if self.server is not None:
                    self.server.publish(image, "map")
                self.map_s.append(time.perf_counter() - began)
            next_tick += period
            time.sleep(max(next_tick - time.monotonic(), 0.0))

    def _stream_loop(self):
        period, next_tick = 1.0 / self.cfg["stream_fps"], time.monotonic()
        while self._running:
            frame = (self.vision.annotated_frame() if self.vision is not None
                     else self.camera.read())
            if frame is not None:
                if self.camera_source == "replay":
                    frame = frame.copy()
                    cv2.putText(frame, "REPLAY (no live camera)", (10, frame.shape[0] - 14),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2, cv2.LINE_AA)
                self.server.publish(frame, "camera")
            next_tick += period
            time.sleep(max(next_tick - time.monotonic(), 0.0))

    # -- results and shutdown ----------------------------------------------

    def reset_counters(self):
        """The measured window starts now."""
        self.inference_s, self.people, self.map_s = [], [], []
        if self.control:
            self.control.reset()
        self._scans_at_reset = self.lidar.stats if self.lidar else None
        self._imu_at_reset = self.imu.stats if self.imu else None

    def results(self, seconds):
        out = {"camera_source": self.camera_source}
        if self.inference_s:
            ms = np.array(self.inference_s) * 1e3
            out["yolo"] = {"hz": len(ms) / seconds, "ms_p50": float(np.median(ms)),
                           "ms_p99": float(np.percentile(ms, 99)),
                           "people": float(np.mean(self.people))}
        if self.lidar:
            now, then = self.lidar.stats, self._scans_at_reset
            scan = self.lidar.latest()
            out["lidar"] = {"turns_hz": (now["scans"] - then["scans"]) / seconds,
                            "bad_capsules": now["bad_capsules"] - then["bad_capsules"],
                            "rotation_hz": scan.rotation_hz if scan else 0.0}
        if self.map_s:
            out["map"] = {"hz": len(self.map_s) / seconds,
                          "ms_p50": float(np.median(self.map_s)) * 1e3,
                          "known_pct": 100 * self.grid.known_fraction()}
        if self.camera:
            out["camera"] = {"capture_fps": self.camera.stats["capture_fps"]}
        if self.control:
            out["control"] = self.control.summary()
        if self.imu:
            now, then = self.imu.stats, self._imu_at_reset
            out["imu"] = {"hz": (now["samples"] - then["samples"]) / seconds,
                          "errors": now["errors"] - then["errors"]}
        return out

    def stop(self):
        self._running = False
        if self.control:
            self.control.stop()
        for thread in self._threads:
            thread.join(timeout=1.0)
        for view in self._viewers:
            view.terminate()
            view.wait(timeout=2)
        if self.server:
            self.server.stop()
        if self.vision:
            self.vision.stop()
        elif self.camera:
            self.camera.close()
        if self.lidar:
            self.lidar.stop()
        if self.imu:
            self.imu.stop()
