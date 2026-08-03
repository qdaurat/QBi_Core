"""Person detection with YOLOv8.

Only COCO class 0 ("person") is kept -- QBi does not care about the other
79 classes, and filtering at the source keeps every downstream consumer
simple.

Performance notes for the Pi 5, which matters because this shares four cores
with a 50Hz servo loop:
  - Inference is capped to `threads` cores (default 2) so the gait loop
    keeps two for itself. Letting torch grab all four makes the servo bus
    stutter, which looks like a gait bug and is not one.
  - 320x320 input is roughly 4x cheaper than 640x640 and still finds a
    person-sized object across a room.
"""

import time
from dataclasses import dataclass
from pathlib import Path

import cv2

PERSON_CLASS_ID = 0
DEFAULT_MODEL = Path(__file__).resolve().parent.parent / "yolov8n.pt"


@dataclass
class Detection:
    """One detected person, in pixel coordinates."""

    x1: float
    y1: float
    x2: float
    y2: float
    confidence: float

    @property
    def width(self):
        return self.x2 - self.x1

    @property
    def height(self):
        return self.y2 - self.y1

    @property
    def area(self):
        return self.width * self.height

    @property
    def center(self):
        return ((self.x1 + self.x2) / 2.0, (self.y1 + self.y2) / 2.0)

    def as_tuple(self):
        return (self.x1, self.y1, self.x2, self.y2, self.confidence)


class PersonDetector:
    """YOLOv8 wrapper that returns only people.

    Construction never raises when the model or ultralytics is missing --
    check `.available` first. That lets the camera tooling run on a machine
    without the ML stack installed.
    """

    def __init__(self, model_path=DEFAULT_MODEL, confidence=0.4,
                 image_size=320, threads=2, verbose=True):
        self.model_path = Path(model_path)
        self.confidence = confidence
        self.image_size = image_size
        self.threads = threads
        self.verbose = verbose

        self.model = None
        self._inference_count = 0
        self._inference_time = 0.0

        self._load()

    def _load(self):
        if not self.model_path.exists():
            self._fail(f"model not found at {self.model_path}")
            return
        try:
            import torch
            # Must be set before the first inference to take effect.
            torch.set_num_threads(self.threads)
            from ultralytics import YOLO
        except ImportError as exc:
            self._fail(f"ultralytics/torch not installed ({exc}). "
                       "pip install ultralytics")
            return

        try:
            self.model = YOLO(str(self.model_path))
        except Exception as exc:
            self._fail(f"could not load {self.model_path}: {exc}")
            return

        if self.verbose:
            print(f"PersonDetector: {self.model_path.name} @ "
                  f"{self.image_size}px, {self.threads} threads, "
                  f"conf>={self.confidence}")

    def _fail(self, message):
        self.model = None
        if self.verbose:
            print(f"PersonDetector: {message}")

    @property
    def available(self):
        return self.model is not None

    def warmup(self):
        """Run one throwaway inference so the first real frame isn't slow."""
        if not self.available:
            return
        import numpy as np
        blank = np.zeros((self.image_size, self.image_size, 3), dtype=np.uint8)
        self.detect(blank)
        self._inference_count = 0
        self._inference_time = 0.0

    def detect(self, frame):
        """Detect people in a BGR frame. Returns a list of Detection."""
        if not self.available or frame is None:
            return []

        started = time.monotonic()
        try:
            results = self.model.predict(
                frame,
                imgsz=self.image_size,
                conf=self.confidence,
                classes=[PERSON_CLASS_ID],  # filter inside YOLO, not after
                verbose=False,
            )
        except Exception as exc:
            print(f"PersonDetector: inference failed: {exc}")
            return []

        self._inference_time += time.monotonic() - started
        self._inference_count += 1

        detections = []
        for result in results:
            if result.boxes is None:
                continue
            for box in result.boxes:
                x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
                detections.append(Detection(x1, y1, x2, y2, float(box.conf[0])))

        detections.sort(key=lambda d: d.area, reverse=True)
        return detections

    @property
    def stats(self):
        if self._inference_count == 0:
            return {"inferences": 0, "avg_ms": 0.0, "fps": 0.0}
        avg = self._inference_time / self._inference_count
        return {
            "inferences": self._inference_count,
            "avg_ms": avg * 1000.0,
            "fps": 1.0 / avg if avg > 0 else 0.0,
        }


def draw_detections(frame, detections, target=None, hud=None):
    """Annotate a copy of `frame` with boxes, and return it.

    The tracked `target` is drawn in green with a centre marker; everyone
    else is grey, so it's obvious at a glance which person the robot has
    locked onto.
    """
    out = frame.copy()
    height, width = out.shape[:2]

    for det in detections:
        is_target = target is not None and det is target
        color = (0, 220, 0) if is_target else (140, 140, 140)
        thickness = 2 if is_target else 1
        p1 = (int(det.x1), int(det.y1))
        p2 = (int(det.x2), int(det.y2))
        cv2.rectangle(out, p1, p2, color, thickness)
        cv2.putText(out, f"{det.confidence:.2f}", (p1[0], max(12, p1[1] - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)

        if is_target:
            cx, cy = det.center
            cv2.drawMarker(out, (int(cx), int(cy)), color,
                           cv2.MARKER_CROSS, 18, 2)
            # Line from frame centre to target centre = the steering error.
            cv2.line(out, (width // 2, height // 2), (int(cx), int(cy)),
                     color, 1, cv2.LINE_AA)

    # Centre reticle, so bearing zero is visible.
    cv2.line(out, (width // 2, height // 2 - 10), (width // 2, height // 2 + 10),
             (80, 80, 80), 1)

    if hud:
        for i, line in enumerate(hud):
            y = 20 + i * 18
            cv2.putText(out, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(out, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return out
