"""Human detection using YOLOv8 (naive inference)."""
import cv2
import numpy as np
import threading
import time


class HumanDetector:
    """Detect humans in frames using YOLOv8."""

    def __init__(self, model_path='/home/qdaurat/Documents/repos/QBi_Core/yolov8n.pt',
                 conf_threshold=0.5, max_threads=2):
        self.model_path = model_path
        self.conf_threshold = conf_threshold
        self.max_threads = max_threads

        self.model = None
        self.last_detections = []
        self.det_lock = threading.Lock()

        self._load_model()

    def _load_model(self):
        """Load YOLOv8 model."""
        try:
            from ultralytics import YOLO
            self.model = YOLO(self.model_path)
            self.model.overrides['conf'] = self.conf_threshold
            self.model.overrides['device'] = 0
            print(f"YOLOv8 loaded from {self.model_path}")
        except Exception as e:
            print(f"Failed to load model: {e}")

    def detect(self, frame):
        """
        Run inference on frame and return detections.
        Returns list of (x1, y1, x2, y2, conf, class_id) for each detection.
        """
        if self.model is None:
            return []

        if frame is None:
            return []

        try:
            results = self.model(frame, verbose=False)
            detections = []

            for result in results:
                for box in result.boxes:
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                    conf = float(box.conf[0])
                    class_id = int(box.cls[0])

                    if class_id == 0 and conf >= self.conf_threshold:
                        detections.append({
                            'x1': float(x1),
                            'y1': float(y1),
                            'x2': float(x2),
                            'y2': float(y2),
                            'confidence': conf,
                            'class_id': class_id,
                        })

            with self.det_lock:
                self.last_detections = detections

            return detections
        except Exception as e:
            print(f"Detection error: {e}")
            return []

    def get_last_detections(self):
        """Get cached detections from last inference."""
        with self.det_lock:
            return self.last_detections.copy()

    def draw_detections(self, frame, detections):
        """Draw bounding boxes on frame."""
        frame_copy = frame.copy()
        for det in detections:
            x1, y1, x2, y2 = int(det['x1']), int(det['y1']), int(det['x2']), int(det['y2'])
            conf = det['confidence']

            cv2.rectangle(frame_copy, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame_copy, f"Person {conf:.2f}", (x1, y1 - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        return frame_copy
