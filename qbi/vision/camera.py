"""Camera capture for the Pi CSI camera (Arducam Camera Module 3 Wide, IMX708).

Frames come from GStreamer's libcamerasrc through OpenCV: Ubuntu has no
`python3-picamera2`, but the system OpenCV is built with GStreamer. A
background thread keeps only the newest frame, so an 8 Hz detector against a
30 fps camera always sees the latest image, not the head of a backlog.

The pipeline needs Raspberry Pi's libcamera, installed in ~/.local/libcamera:
`source ~/.local/libcamera/env.sh` before opening the camera, or Ubuntu's
libcamera 0.2 loads, which has no Pi 5 (PiSP) support and finds no camera.
"""

import os
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

from qbi import params, paths

DEFAULT_WIDTH = 1280
DEFAULT_HEIGHT = 720
DEFAULT_FPS = 30

# The IMX708's auto-exposure starts fully closed: the first frame is black and
# brightness settles after ~0.5 s. open() discards frames for up to this long
# so no caller ever gets that black frame.
WARMUP_S = 0.8

# Camera Module 3 Wide spec, for the uncalibrated focal-length estimate.
DIAGONAL_FOV_DEG = 102.0


class CameraError(RuntimeError):
    """Raised when the camera cannot be opened."""


def use_tuning(name=None, env=os.environ):
    """Point libcamera at params.CAMERA_TUNING, unless the environment
    already names a tuning file. libcamera reads it when the camera opens."""
    name = params.CAMERA_TUNING if name is None else name
    path = paths.LIBCAMERA_TUNING_DIR / f"{name}.json"
    if name and path.exists() and "LIBCAMERA_RPI_TUNING_FILE" not in env:
        env["LIBCAMERA_RPI_TUNING_FILE"] = str(path)


def load_intrinsics(path=None):
    """Saved calibration from paths.CAMERA_INTRINSICS, or None.

    The YAML holds `camera_matrix`, `distortion_coefficients` and optionally
    `image_width`/`image_height`. A file without `calibrated_at` is the
    shipped placeholder and counts as no calibration.
    """
    path = Path(path if path is not None else paths.CAMERA_INTRINSICS)
    if not path.exists():
        return None
    with open(path) as fh:
        data = yaml.safe_load(fh) or {}
    if not data.get("calibrated_at"):
        return None
    return data


class Camera:
    """Threaded CSI camera reader: open(), read_new() in a loop, close()."""

    def __init__(self, width=DEFAULT_WIDTH, height=DEFAULT_HEIGHT,
                 fps=DEFAULT_FPS, rotate=params.CAMERA_ROTATE_DEG,
                 verbose=True):
        self.width = width
        self.height = height
        self.fps = fps
        self.rotate = rotate % 360        # clockwise degrees
        self.verbose = verbose

        self.cap = None
        self._frame = None
        self._frame_id = 0
        self._lock = threading.Lock()
        self._running = False
        self._thread = None

    def pipeline(self):
        caps = (f"video/x-raw,width={self.width},height={self.height},"
                f"framerate={self.fps}/1")
        return (f"libcamerasrc ! {caps},format=NV12 "
                f"! queue leaky=downstream max-size-buffers=1 "
                f"! videoconvert ! video/x-raw,format=BGR "
                f"! appsink drop=true max-buffers=1 sync=false")

    # -- lifecycle ---------------------------------------------------------

    def open(self):
        """Open the camera and start the capture thread. Raises CameraError."""
        use_tuning()
        cap = cv2.VideoCapture(self.pipeline(), cv2.CAP_GSTREAMER)
        if not cap.isOpened():
            cap.release()
            raise CameraError(_diagnose("the libcamerasrc pipeline did not open"))
        # isOpened() can succeed on a pipeline that never delivers a buffer.
        ok, frame = cap.read()
        if not ok or frame is None:
            cap.release()
            raise CameraError(_diagnose("the pipeline opened but gave no frames"))

        self.cap = cap
        self._store(frame)
        self._settle_exposure()

        if self.verbose:
            print(f"Camera: libcamerasrc -> {self.width}x{self.height} @ {self.fps}fps"
                  + (f", rotated {self.rotate}deg" if self.rotate else ""))

        self._running = True
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()
        return self

    def _settle_exposure(self):
        """Drain frames until auto-exposure converges or WARMUP_S runs out.

        Converged = brightness above near-black and changing by under 2%
        between frames. Failing to settle is not fatal, only darker frames.
        """
        deadline = time.monotonic() + WARMUP_S
        previous = None
        while time.monotonic() < deadline:
            ok, frame = self.cap.read()
            if not ok or frame is None:
                continue
            self._store(frame)
            brightness = float(frame.mean())
            if (previous is not None and brightness > 8.0
                    and abs(brightness - previous) < previous * 0.02):
                return
            previous = brightness

    def close(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self.cap:
            self.cap.release()
            self.cap = None

    # -- capture -----------------------------------------------------------

    def _capture_loop(self):
        failures = 0
        while self._running:
            ok, frame = self.cap.read()
            if not ok or frame is None:
                failures += 1
                if failures > 100:
                    print("Camera: capture stalled, stopping reader thread")
                    self._running = False
                    return
                time.sleep(0.005)
                continue
            failures = 0
            self._store(frame)

    def _store(self, frame):
        """Orient a frame and make it the newest, overwriting any unread one."""
        oriented = self._orient(frame)
        with self._lock:
            self._frame = oriented
            self._frame_id += 1

    def _orient(self, frame):
        if self.rotate == 180:
            return cv2.flip(frame, -1)
        if self.rotate == 90:
            return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
        if self.rotate == 270:
            return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        return frame

    def read_new(self, last_id, timeout=1.0):
        """Block until a frame newer than `last_id` arrives.

        Returns (frame, frame_id), or (None, last_id) on timeout.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self._frame_id > last_id and self._frame is not None:
                    return self._frame.copy(), self._frame_id
            time.sleep(0.002)
        return None, last_id

    # -- intrinsics --------------------------------------------------------

    def camera_matrix(self):
        """Intrinsic matrix K and distortion D of the UNrotated sensor image.

        Uses the saved calibration, rescaled if it was made at another
        resolution. Without one, K comes from the lens's 102 deg diagonal
        FOV: good enough to steer toward a person, not for anything metric.
        """
        try:
            intrinsics = load_intrinsics()
        except Exception:
            intrinsics = None    # a broken file must not stop the camera

        if intrinsics:
            K = np.array(intrinsics["camera_matrix"], dtype=np.float64)
            D = np.array(intrinsics["distortion_coefficients"], dtype=np.float64)
            cal_w = intrinsics.get("image_width", self.width)
            cal_h = intrinsics.get("image_height", self.height)
            if cal_w != self.width or cal_h != self.height:
                K[0, :] *= self.width / float(cal_w)
                K[1, :] *= self.height / float(cal_h)
            return K, D

        diagonal_px = float(np.hypot(self.width, self.height))
        focal_px = (diagonal_px / 2.0) / np.tan(np.radians(DIAGONAL_FOV_DEG) / 2.0)
        K = np.array([
            [focal_px, 0.0, self.width / 2.0],
            [0.0, focal_px, self.height / 2.0],
            [0.0, 0.0, 1.0],
        ])
        return K, np.zeros(5)


def _diagnose(problem):
    return "\n".join([
        f"Could not open the camera: {problem}.",
        "",
        "1. Raspberry Pi's libcamera must be loaded, not Ubuntu's 0.2:",
        "       source ~/.local/libcamera/env.sh",
        "   (installed in ~/.local/libcamera; `gst-inspect-1.0 libcamerasrc`",
        "   must find the element).",
        "2. The camera is on CAM1, so /boot/firmware/config.txt needs",
        "       dtoverlay=imx708,cam1",
        "   then a reboot. Check that the sensor bound with:",
        "       media-ctl -d /dev/media0 -p | grep imx708",
    ])
