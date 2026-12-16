"""Person detection with YOLOv8-nano, keeping only COCO class 0 ("person").

Inference runs at 320 px, about 4x cheaper than 640 and still enough for a
person across a room. It shares the Pi's four cores with the 50 Hz gait loop.
`torch.set_num_threads()` does NOT actually cap it (torch on this Pi uses ~3
cores whatever the setting); only OMP_NUM_THREADS and CPU affinity, set before
torch is imported, do.
"""

import time
from dataclasses import dataclass

import cv2

from qbi import paths

PERSON_CLASS_ID = 0
CONFIDENCE = 0.4
IMAGE_SIZE = 320
TORCH_THREADS = 2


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


class PersonDetector:
    """YOLOv8 wrapper that returns only people.

    Never raises on a missing model or ultralytics install: check
    `.available` instead.
    """

    def __init__(self, verbose=True):
        self.model_path = paths.YOLO_MODEL
        self.verbose = verbose
        self.model = None
        self._inference_count = 0
        self._inference_time = 0.0
        self._load()

    def _load(self):
        try:
            import torch
            torch.set_num_threads(TORCH_THREADS)   # before the first inference
            from ultralytics import YOLO
        except ImportError as exc:
            self._fail(f"ultralytics/torch not installed ({exc}). "
                       "pip install ultralytics")
            return

        if not self.model_path.exists() and not self._download():
            return
        try:
            self.model = YOLO(str(self.model_path))
        except Exception as exc:
            self._fail(f"could not load {self.model_path}: {exc}")
            return

        if self.verbose:
            print(f"PersonDetector: {self.model_path.name} @ "
                  f"{IMAGE_SIZE}px, {TORCH_THREADS} threads, "
                  f"conf>={CONFIDENCE}")

    def _download(self):
        """Fetch the weights into models/ (they are not in git)."""
        if self.verbose:
            print(f"PersonDetector: downloading {self.model_path.name} ...")
        partial = self.model_path.with_suffix(".part")
        try:
            import urllib.request
            self.model_path.parent.mkdir(parents=True, exist_ok=True)
            urllib.request.urlretrieve(paths.YOLO_MODEL_URL, partial)
            partial.replace(self.model_path)
            return True
        except Exception as exc:
            partial.unlink(missing_ok=True)
            self._fail(f"model not found at {self.model_path} and the download "
                       f"failed ({exc}). Run ./setup.sh, or fetch "
                       f"{paths.YOLO_MODEL_URL} into models/")
            return False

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
        blank = np.zeros((IMAGE_SIZE, IMAGE_SIZE, 3), dtype=np.uint8)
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
                imgsz=IMAGE_SIZE,
                conf=CONFIDENCE,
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
    def avg_ms(self):
        """Mean inference time since warmup, in milliseconds."""
        if self._inference_count == 0:
            return 0.0
        return self._inference_time / self._inference_count * 1000.0


def draw_detections(frame, detections, target=None, hud=None):
    """Annotate a copy of `frame` with boxes, and return it.

    The tracked `target` is green with a centre marker and a line from the
    frame centre (the steering error); everyone else is grey.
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
