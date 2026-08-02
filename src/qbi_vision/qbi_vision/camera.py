"""GStreamer-based camera capture using libcamerasrc."""
import cv2
import numpy as np
import threading
import time


class Camera:
    """Capture frames from RPi camera via GStreamer pipeline."""

    def __init__(self, width=1280, height=720, framerate=30, camera_num=0):
        self.width = width
        self.height = height
        self.framerate = framerate
        self.camera_num = camera_num

        self.gst_pipeline = (
            f"libcamerasrc camera-name=/base/axi/pcie@120000/rp1/cfe "
            f"! video/x-raw,width={width},height={height},framerate={framerate}/1,format=NV12 "
            f"! queue leaky=downstream max-size-buffers=1 "
            f"! videoconvert "
            f"! video/x-raw,format=BGR "
            f"! appsink drop=True"
        )

        self.cap = None
        self.latest_frame = None
        self.frame_lock = threading.Lock()
        self.running = False
        self.thread = None

    def open(self):
        """Open camera and start capture thread."""
        try:
            self.cap = cv2.VideoCapture(self.gst_pipeline, cv2.CAP_GSTREAMER)
            if not self.cap.isOpened():
                print("Failed to open camera with GStreamer pipeline")
                return False

            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            print(f"Camera opened: {self.width}x{self.height} @ {self.framerate}Hz")
            self.running = True
            self.thread = threading.Thread(target=self._capture_loop, daemon=True)
            self.thread.start()
            return True
        except Exception as e:
            print(f"Camera open failed: {e}")
            return False

    def close(self):
        """Stop capture and release camera."""
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)
        if self.cap:
            self.cap.release()

    def _capture_loop(self):
        """Background thread: continuously capture frames."""
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                with self.frame_lock:
                    self.latest_frame = frame
            else:
                time.sleep(0.01)

    def read(self):
        """Get latest captured frame (non-blocking)."""
        with self.frame_lock:
            frame = self.latest_frame
        return frame

    def get_camera_info(self):
        """Return camera intrinsic matrix and distortion coefficients."""
        K = np.array([
            [600.0, 0, self.width / 2.0],
            [0, 600.0, self.height / 2.0],
            [0, 0, 1]
        ])

        D = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

        return {
            'K': K,
            'D': D,
            'width': self.width,
            'height': self.height,
        }
