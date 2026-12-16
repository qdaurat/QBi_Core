"""Background vision thread shared by the behaviors.

YOLO on a Pi 5 takes 100 ms+, and the gait loop must tick at a steady 50 Hz,
so camera + detector + tracker run on their own thread and the gait loop
reads the latest answer without ever blocking. Consumers get a TargetBearing
(or None) plus its age, and decide for themselves when a sighting is stale.
"""

import threading
import time

from qbi.vision.camera import Camera
from qbi.vision.detector import PersonDetector, draw_detections
from qbi.vision.geometry import CameraGeometry
from qbi.vision.tracker import PersonTracker


class VisionSource:
    """Camera + detector + tracker running on their own thread."""

    def __init__(self, rate_hz=8.0, annotate=False, verbose=True):
        self.rate_hz = rate_hz
        self.annotate = annotate
        self.verbose = verbose

        self.camera = Camera(verbose=verbose)
        self.detector = PersonDetector(verbose=verbose)
        self.tracker = PersonTracker()
        self.geometry = None

        self._bearing = None
        self._bearing_time = 0.0
        self._detection_count = 0
        self._annotated = None
        self._lock = threading.Lock()
        self._running = False
        self._thread = None

    @property
    def available(self):
        return self.detector.available

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        """Open the camera and begin detecting. Raises CameraError on failure."""
        if not self.detector.available:
            raise RuntimeError(
                "person detector unavailable -- install ultralytics (./setup.sh); "
                "models/yolov8n.pt downloads on first use")

        self.camera.open()
        self.geometry = CameraGeometry.from_camera(self.camera)
        if self.verbose:
            print("Warming up the detector...")
        self.detector.warmup()

        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None
        self.camera.close()

    # -- detection thread --------------------------------------------------

    def _loop(self):
        period = 1.0 / self.rate_hz
        next_tick = time.monotonic()
        last_frame_id = 0

        while self._running:
            frame, last_frame_id = self.camera.read_new(last_frame_id, timeout=1.0)
            if frame is None:
                continue

            detections = self.detector.detect(frame)
            target = self.tracker.update(detections, frame.shape[1])
            bearing = self.geometry.bearing(target) if target else None

            annotated = None
            if self.annotate:
                annotated = draw_detections(
                    frame, detections, target=target,
                    hud=self._hud(detections, bearing))

            with self._lock:
                self._bearing = bearing
                self._bearing_time = time.monotonic()
                self._detection_count = len(detections)
                if annotated is not None:
                    self._annotated = annotated

            next_tick += period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.monotonic()

    def _hud(self, detections, bearing):
        lines = [f"people: {len(detections)}   "
                 f"infer: {self.detector.avg_ms:.0f}ms"]
        if bearing:
            lines.append(f"bearing {bearing.bearing_deg:+.1f}deg  "
                         f"close {bearing.closeness:.2f}")
        else:
            lines.append("searching")
        return lines

    # -- reading out -------------------------------------------------------

    def latest(self):
        """(bearing_or_None, age_seconds, detection_count). Never blocks."""
        with self._lock:
            age = (time.monotonic() - self._bearing_time
                   if self._bearing_time else float("inf"))
            return self._bearing, age, self._detection_count

    def annotated_frame(self):
        with self._lock:
            return self._annotated
