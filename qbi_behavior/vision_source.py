"""Background vision thread shared by the behaviors.

The gait loop must tick at a steady 50Hz, but YOLO inference on a Pi 5 takes
100ms+. Running them in the same loop would drag the gait down to detection
speed and make the robot lurch. So detection runs in its own thread and the
gait loop reads whatever the latest answer was -- non-blocking, always.

Consumers get a TargetBearing (or None) plus how stale it is, so a behavior
can decide for itself when to stop trusting an old sighting.
"""

import qbi_robot_parameters as params
import threading
import time

from qbi_vision.camera import Camera
from qbi_vision.detector import PersonDetector, draw_detections
from qbi_vision.geometry import CameraGeometry
from qbi_vision.tracker import PersonTracker


class VisionSource:
    """Camera + detector + tracker running on their own thread."""

    def __init__(self, rate_hz=8.0, width=1280, height=720, fps=30,
                 rotate=None, imgsz=320, conf=0.4, threads=2,
                 annotate=False, verbose=True):
        self.rate_hz = rate_hz
        self.annotate = annotate
        self.verbose = verbose

        if rotate is None:
            rotate = params.CAMERA_ROTATE_DEG
        self.camera = Camera(width=width, height=height, fps=fps,
                             rotate=rotate, verbose=verbose)
        self.detector = PersonDetector(confidence=conf, image_size=imgsz,
                                       threads=threads, verbose=verbose)
        self.tracker = PersonTracker()
        self.geometry = None

        self._bearing = None
        self._bearing_time = 0.0
        self._detection_count = 0
        self._annotated = None
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self._updates = 0

    @property
    def available(self):
        return self.detector.available

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        """Open the camera and begin detecting. Raises CameraError on failure."""
        if not self.detector.available:
            raise RuntimeError(
                "person detector unavailable -- install ultralytics and check "
                "that yolov8n.pt is present")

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

    def __enter__(self):
        return self.start()

    def __exit__(self, exc_type, exc, tb):
        self.stop()
        return False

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
                self._updates += 1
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
                 f"infer: {self.detector.stats['avg_ms']:.0f}ms"]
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

    @property
    def stats(self):
        with self._lock:
            updates = self._updates
        return {"updates": updates, **self.detector.stats}
