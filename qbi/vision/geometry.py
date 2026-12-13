"""Turn a person's bounding box into numbers the behaviors steer on.

bearing   -- horizontal angle from the optical axis, radians, positive to the
             RIGHT of the image. Trustworthy: a pixel offset through the
             focal length.
closeness -- bbox height / frame height, 0..1. A proxy, deliberately not
             metres: that would assume a person's height and break for anyone
             crouching or cut off by the frame. Height rather than area, so a
             person half out of frame sideways still reads right.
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
    # Horizontal offset as a fraction of half the frame width, -1..1.
    offset_frac: float
    closeness: float
    confidence: float
    # Where the person's HEAD is, vertically: -1 top of the frame .. +1
    # bottom (taken 10% down from the top of the box). For aiming the eyes.
    head_frac: float = 0.0


class CameraGeometry:
    """Maps image coordinates to angles using the camera intrinsics."""

    def __init__(self, camera_matrix, distortion, width, height):
        self.K = np.asarray(camera_matrix, dtype=np.float64)
        self.D = np.asarray(distortion, dtype=np.float64)
        self.fx = float(self.K[0, 0])
        self.cx = float(self.K[0, 2])
        self.width = width
        self.height = height

    @classmethod
    def from_camera(cls, camera):
        """Geometry of the frames the camera hands out, i.e. AFTER rotation.

        The camera's size and intrinsics describe the landscape sensor image;
        using them unrotated on a portrait frame puts a person dead ahead at
        about -25 deg.
        """
        K, D = camera.camera_matrix()
        return cls.rotated(K, D, camera.width, camera.height, camera.rotate)

    @classmethod
    def rotated(cls, K, D, width, height, rotate):
        """Intrinsics for the image rotated `rotate` degrees clockwise."""
        K = np.asarray(K, dtype=np.float64)
        D = np.zeros(5) if D is None else np.asarray(D, dtype=np.float64).ravel()
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        rotate %= 360
        if rotate == 0:
            return cls(K, D, width, height)
        if rotate == 180:
            new = (fx, fy, width - 1 - cx, height - 1 - cy)
            size = (width, height)
        elif rotate == 90:      # clockwise: (x, y) -> (H-1-y, x)
            new = (fy, fx, height - 1 - cy, cx)
            size = (height, width)
        elif rotate == 270:     # counter-clockwise: (x, y) -> (y, W-1-x)
            new = (fy, fx, cy, width - 1 - cx)
            size = (height, width)
        else:
            raise ValueError(f"rotate must be 0/90/180/270, not {rotate}")
        Kr = np.array([[new[0], 0.0, new[2]], [0.0, new[1], new[3]], [0.0, 0.0, 1.0]])
        # Radial terms do not care about rotation. The tangential ones do and
        # are tiny on this lens, so they are dropped rather than remapped.
        Dr = D.copy()
        if rotate != 180 and Dr.size >= 4:
            Dr[2:4] = 0.0
        return cls(Kr, Dr, *size)

    def bearing(self, detection):
        """Convert a Detection into a TargetBearing."""
        cx, cy = detection.center
        # Undistort just this point, not every pixel of the frame.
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
            head_frac=self._head_frac(detection),
        )

    def _head_frac(self, detection):
        if not self.height:
            return 0.0
        head = detection.y1 + 0.1 * detection.height
        return max(-1.0, min(1.0, (head - self.height / 2.0) / (self.height / 2.0)))

    def undistort_point(self, x, y):
        """Map one distorted pixel back to its ideal position."""
        pts = np.array([[[x, y]]], dtype=np.float64)
        out = cv2.undistortPoints(pts, self.K, self.D, P=self.K)
        return float(out[0, 0, 0]), float(out[0, 0, 1])
