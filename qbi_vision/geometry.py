"""Turn a pixel bounding box into something the gait controller can steer on.

Two numbers come out of here:

  bearing  -- the horizontal angle from the camera's optical axis to the
              person, in radians, positive to the RIGHT. This is trustworthy:
              it is just a pixel offset through the focal length.

  closeness -- bbox height as a fraction of frame height, 0..1. This is a
              PROXY, not a distance. Deliberately not converted to metres:
              doing so assumes a known person height and breaks the moment
              someone is crouching, or cropped by the frame edge. Height is
              used rather than area because it degrades more gracefully when
              a person is partly out of frame horizontally.
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class TargetBearing:
    """Where a tracked person is, relative to the camera."""

    bearing_rad: float
    bearing_deg: float
    # Horizontal offset as a fraction of half-frame-width, -1..1. Useful as a
    # direct steering input without caring about the lens.
    offset_frac: float
    closeness: float
    confidence: float

    @property
    def is_centered(self):
        return abs(self.offset_frac) < 0.1


class CameraGeometry:
    """Maps image coordinates to angles using the camera intrinsics."""

    def __init__(self, camera_matrix, distortion=None, width=None, height=None):
        self.K = np.asarray(camera_matrix, dtype=np.float64)
        self.D = (np.zeros(5) if distortion is None
                  else np.asarray(distortion, dtype=np.float64))
        self.fx = float(self.K[0, 0])
        self.fy = float(self.K[1, 1])
        self.cx = float(self.K[0, 2])
        self.cy = float(self.K[1, 2])
        self.width = width if width is not None else int(self.cx * 2)
        self.height = height if height is not None else int(self.cy * 2)

    @classmethod
    def from_camera(cls, camera):
        K, D = camera.camera_matrix()
        return cls(K, D, camera.width, camera.height)

    def bearing(self, detection):
        """Convert a Detection into a TargetBearing."""
        cx, cy = detection.center
        # Undistorting just the two numbers we use costs nothing, unlike
        # undistorting every pixel of every frame.
        if np.any(self.D):
            cx, cy = self.undistort_point(cx, cy)

        dx = cx - self.cx
        bearing_rad = math.atan2(dx, self.fx)
        half_width = self.width / 2.0

        return TargetBearing(
            bearing_rad=bearing_rad,
            bearing_deg=math.degrees(bearing_rad),
            offset_frac=max(-1.0, min(1.0, dx / half_width)) if half_width else 0.0,
            closeness=min(1.0, detection.height / self.height) if self.height else 0.0,
            confidence=detection.confidence,
        )

    def undistort_point(self, x, y):
        """Map one distorted pixel back to its ideal position."""
        pts = np.array([[[x, y]]], dtype=np.float64)
        out = cv2.undistortPoints(pts, self.K, self.D, P=self.K)
        return float(out[0, 0, 0]), float(out[0, 0, 1])

    @property
    def horizontal_fov_deg(self):
        return math.degrees(2.0 * math.atan2(self.width / 2.0, self.fx))
