"""Simple human tracker (largest-box with hysteresis)."""
import time


class SimpleTracker:
    """Track the closest/largest person with hysteresis."""

    def __init__(self, hysteresis_frames=5, confidence_threshold=0.5):
        self.hysteresis_frames = hysteresis_frames
        self.confidence_threshold = confidence_threshold

        self.tracked_id = None
        self.lost_frames = 0
        self.last_target = None

    def track(self, detections):
        """
        Track single target (largest bbox).
        Returns tracked target dict or None if lost.
        """
        if not detections:
            self.lost_frames += 1
            if self.lost_frames >= self.hysteresis_frames:
                self.tracked_id = None
                self.last_target = None
            return self.last_target

        high_conf_dets = [d for d in detections if d['confidence'] >= self.confidence_threshold]
        if not high_conf_dets:
            self.lost_frames += 1
            if self.lost_frames >= self.hysteresis_frames:
                self.tracked_id = None
                self.last_target = None
            return self.last_target

        largest_det = max(
            high_conf_dets,
            key=lambda d: (d['x2'] - d['x1']) * (d['y2'] - d['y1'])
        )

        self.tracked_id = id(largest_det)
        self.lost_frames = 0
        self.last_target = largest_det

        return largest_det

    def get_target(self):
        """Get current tracked target."""
        return self.last_target
