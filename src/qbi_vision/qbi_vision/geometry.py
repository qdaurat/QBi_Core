"""Geometry: convert bbox to bearing and closeness metric."""
import cv2
import numpy as np
import math


class VisionGeometry:
    """Camera-based bearing and distance estimation."""

    def __init__(self, camera_info):
        self.K = camera_info['K']
        self.D = camera_info['D']
        self.width = camera_info['width']
        self.height = camera_info['height']

        self.fx = self.K[0, 0]
        self.fy = self.K[1, 1]
        self.cx = self.K[0, 2]
        self.cy = self.K[1, 2]

    def bbox_to_bearing(self, bbox):
        """
        Convert bbox to bearing angle (radians, 0 = center, + = right).
        Also returns bbox area as fraction of frame (closeness proxy).
        """
        x1, y1, x2, y2 = bbox['x1'], bbox['y1'], bbox['x2'], bbox['y2']

        bbox_center_x = (x1 + x2) / 2.0
        bbox_center_y = (y1 + y2) / 2.0

        bbox_width = x2 - x1
        bbox_height = y2 - y1
        bbox_area = bbox_width * bbox_height
        frame_area = self.width * self.height
        closeness = min(1.0, bbox_area / frame_area * 4.0)

        bearing_rad = math.atan2(bbox_center_x - self.cx, self.fx)

        return {
            'bearing_rad': bearing_rad,
            'bearing_deg': math.degrees(bearing_rad),
            'closeness': closeness,
            'confidence': bbox['confidence'],
        }

    def undistort_point(self, x, y):
        """Undistort a single point."""
        points = np.array([[[x, y]]], dtype=np.float32)
        undistorted = cv2.undistortPoints(
            points, self.K, self.D, P=self.K)
        return undistorted[0, 0]
