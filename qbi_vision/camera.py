"""Camera capture for the Pi CSI camera (Arducam Camera Module 3 Wide).

Uses GStreamer's libcamerasrc through OpenCV rather than Picamera2, because
this robot runs Ubuntu 24.04 where `python3-picamera2` has no apt candidate
-- but libcamerasrc and an OpenCV built with GStreamer are both present.

Frames are pulled by a background thread that always keeps only the newest
one. A detector running at 8Hz against a 30fps camera should see the most
recent frame, not the head of a 22-frame backlog.
"""

import threading
import time

import cv2
import numpy as np

import qbi_robot_parameters as params

DEFAULT_WIDTH = 1280
DEFAULT_HEIGHT = 720
DEFAULT_FPS = 10

# How the camera is mounted: params.CAMERA_ROTATE_DEG (90, clockwise).
DEFAULT_ROTATE = params.CAMERA_ROTATE_DEG

# The IMX708's auto-exposure starts fully closed: the first frame off a
# freshly opened pipeline is black, and brightness only settles after ~0.5s.
# open() therefore discards frames for this long, so no caller -- a snapshot,
# or the detector's first inference -- ever receives that black frame and
# concludes the camera is broken.
DEFAULT_WARMUP_S = 0.8


class CameraError(RuntimeError):
    """Raised when no capture backend can be opened."""


class Camera:
    """Threaded CSI camera reader.

    Typical use:

        with Camera() as cam:
            frame = cam.read()
    """

    def __init__(self, width=DEFAULT_WIDTH, height=DEFAULT_HEIGHT,
                 fps=DEFAULT_FPS, rotate=DEFAULT_ROTATE, pipeline=None,
                 warmup_s=DEFAULT_WARMUP_S, verbose=True):
        self.width = width
        self.height = height
        self.fps = fps
        self.rotate = rotate % 360
        self.custom_pipeline = pipeline
        self.warmup_s = warmup_s
        self.verbose = verbose

        self.cap = None
        self.pipeline_used = None

        self._frame = None
        self._frame_id = 0
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self._grabbed = 0
        self._dropped = 0
        self._opened_at = None

    # -- pipeline construction --------------------------------------------

    def candidate_pipelines(self):
        """GStreamer pipelines to try, best first.

        libcamerasrc is the correct path for a CSI camera on a Pi 5. The
        v4l2src entries are a fallback for a USB webcam, which is handy when
        debugging vision code away from the robot.
        """
        if self.custom_pipeline:
            return [self.custom_pipeline]

        caps = (f"video/x-raw,width={self.width},height={self.height},"
                f"framerate={self.fps}/1")
        libcamera = (
            f"libcamerasrc ! {caps},format=NV12 "
            f"! queue leaky=downstream max-size-buffers=1 "
            f"! videoconvert ! video/x-raw,format=BGR "
            f"! appsink drop=true max-buffers=1 sync=false"
        )
        v4l2 = (
            f"v4l2src ! {caps} "
            f"! queue leaky=downstream max-size-buffers=1 "
            f"! videoconvert ! video/x-raw,format=BGR "
            f"! appsink drop=true max-buffers=1 sync=false"
        )
        return [libcamera, v4l2]

    # -- lifecycle ---------------------------------------------------------

    def open(self):
        """Open the camera and start the capture thread.

        Raises CameraError with actionable diagnostics if nothing opens.
        """
        errors = []
        for pipeline in self.candidate_pipelines():
            cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
            if not cap.isOpened():
                cap.release()
                errors.append(pipeline.split("!")[0].strip())
                continue

            # isOpened() can succeed on a pipeline that never delivers a
            # buffer, so require one real frame before declaring victory.
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                errors.append(f"{pipeline.split('!')[0].strip()} (no frames)")
                continue

            self.cap = cap
            self.pipeline_used = pipeline
            with self._lock:
                self._frame = self._orient(frame)
                self._frame_id = 1
            break

        if self.cap is None:
            raise CameraError(_diagnose(errors))

        self._settle_exposure()

        if self.verbose:
            backend = self.pipeline_used.split("!")[0].strip()
            print(f"Camera: {backend} -> {self.width}x{self.height} @ {self.fps}fps"
                  + (f", rotated {self.rotate}deg" if self.rotate else ""))

        self._opened_at = time.monotonic()
        self._running = True
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()
        return self

    def _settle_exposure(self):
        """Drain frames until auto-exposure has converged.

        Stops early once mean brightness stops climbing, so a well-lit scene
        doesn't pay the full warmup. Purely a quality gate -- a failure to
        settle is not fatal, the frames are just darker than ideal.
        """
        if self.warmup_s <= 0:
            return
        deadline = time.monotonic() + self.warmup_s
        previous = None
        while time.monotonic() < deadline:
            ok, frame = self.cap.read()
            if not ok or frame is None:
                continue
            brightness = float(frame.mean())
            # Converged: brightness changed by under 2% between frames and
            # we're actually seeing something rather than pure black.
            if (previous is not None and brightness > 8.0
                    and abs(brightness - previous) < previous * 0.02):
                with self._lock:
                    self._frame = self._orient(frame)
                    self._frame_id += 1
                return
            previous = brightness
            with self._lock:
                self._frame = self._orient(frame)
                self._frame_id += 1

    def close(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self.cap:
            self.cap.release()
            self.cap = None

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    @property
    def is_open(self):
        return self.cap is not None and self._running

    # -- capture -----------------------------------------------------------

    def _capture_loop(self):
        consecutive_failures = 0
        while self._running:
            ok, frame = self.cap.read()
            if not ok or frame is None:
                consecutive_failures += 1
                if consecutive_failures > 100:
                    print("Camera: capture stalled, stopping reader thread")
                    self._running = False
                    return
                time.sleep(0.005)
                continue

            consecutive_failures = 0
            oriented = self._orient(frame)
            with self._lock:
                # Overwriting an unread frame is intentional -- see module
                # docstring. Count it so measured FPS stays honest.
                if self._frame is not None:
                    self._dropped += 1
                self._frame = oriented
                self._frame_id += 1
                self._grabbed += 1

    def _orient(self, frame):
        if self.rotate == 180:
            return cv2.flip(frame, -1)
        if self.rotate == 90:
            return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
        if self.rotate == 270:
            return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        return frame

    def read(self):
        """Newest frame, or None if none has arrived yet. Never blocks."""
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def read_new(self, last_id, timeout=1.0):
        """Block until a frame newer than `last_id` arrives.

        Returns (frame, frame_id), or (None, last_id) on timeout. Use this
        instead of read() when you want to process every frame rather than
        re-running on a stale one.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self._frame_id > last_id and self._frame is not None:
                    return self._frame.copy(), self._frame_id
            time.sleep(0.002)
        return None, last_id

    @property
    def stats(self):
        elapsed = (time.monotonic() - self._opened_at) if self._opened_at else 0.0
        return {
            "frames": self._grabbed,
            "dropped": self._dropped,
            "elapsed_s": elapsed,
            "capture_fps": (self._grabbed / elapsed) if elapsed > 0 else 0.0,
        }

    # -- calibration -------------------------------------------------------

    def camera_matrix(self, intrinsics=None):
        """Intrinsic matrix K and distortion D.

        Uses a saved calibration when one exists (see qbi_factory_setup/qbi_calibrate_camera.py),
        scaled if the capture resolution differs from the calibrated one.
        Otherwise K is estimated from the Camera Module 3 Wide's 102-degree
        diagonal FOV -- good enough to steer toward a person, not good enough
        for anything metric.
        """
        if intrinsics is None:
            intrinsics = self._load_calibration()

        if intrinsics:
            K = np.array(intrinsics["camera_matrix"], dtype=np.float64)
            D = np.array(intrinsics["distortion_coefficients"], dtype=np.float64)
            # Intrinsics are resolution-specific. Rescale rather than
            # silently applying 1280-wide focal lengths to a 640-wide frame.
            cal_w = intrinsics.get("image_width", self.width)
            cal_h = intrinsics.get("image_height", self.height)
            if cal_w != self.width or cal_h != self.height:
                K = K.copy()
                K[0, :] *= self.width / float(cal_w)
                K[1, :] *= self.height / float(cal_h)
            return K, D

        diagonal_fov_deg = 102.0
        diagonal_px = float(np.hypot(self.width, self.height))
        focal_px = (diagonal_px / 2.0) / np.tan(np.radians(diagonal_fov_deg) / 2.0)
        K = np.array([
            [focal_px, 0.0, self.width / 2.0],
            [0.0, focal_px, self.height / 2.0],
            [0.0, 0.0, 1.0],
        ])
        return K, np.zeros(5)

    def _load_calibration(self):
        """Saved intrinsics, or None. Imported lazily to avoid a circular
        import (qbi_calibrate_camera imports Camera)."""
        try:
            from qbi_factory_setup.qbi_calibrate_camera import load_intrinsics
            return load_intrinsics()
        except Exception:
            return None

    @property
    def is_calibrated(self):
        return self._load_calibration() is not None

    def get_camera_info(self):
        K, D = self.camera_matrix()
        return {"K": K, "D": D, "width": self.width, "height": self.height}


def _diagnose(errors):
    """Turn a list of failed backends into something actionable."""
    lines = ["Could not open the camera."]
    if errors:
        lines.append(f"  tried: {', '.join(errors)}")
    lines += [
        "",
        "On this robot the usual cause is the CSI port declared in",
        "/boot/firmware/config.txt not matching where the camera is plugged in.",
        "The camera is on CAM1, so that file needs:",
        "    dtoverlay=imx708,cam1",
        "then a reboot. Verify the sensor bound with:",
        "    media-ctl -d /dev/media0 -p | grep imx708",
        "A working camera shows an 'imx708' entity; an unbound one shows",
        "'csi2 (8 pads, 0 link, 0 routes)' and no sensor.",
    ]
    return "\n".join(lines)


def gstreamer_available():
    """True if this OpenCV build can actually use GStreamer."""
    return "GStreamer:                   YES" in cv2.getBuildInformation()
