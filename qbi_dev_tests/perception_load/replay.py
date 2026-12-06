"""A stand-in camera for when the real one is not available.

It replays a short clip of real people through the SAME GStreamer path as the
live camera (NV12 -> videoconvert -> BGR -> appsink) and into the same Camera
class, paced at the real frame rate. So colour conversion, rotation, copying
and YOLO are all genuine work on genuine frames.

What it can NOT include is libcamera itself and its image-tuning algorithms.
Those need the sensor, so that one line stays an estimate until it is measured.
"""

import math
from pathlib import Path

import cv2
import numpy as np

CLIP_ROOT = Path.home() / ".cache" / "qbi_perception"
FRAMES = 45


def _source_image():
    from ultralytics.utils import ASSETS
    return cv2.imread(str(ASSETS / "bus.jpg"))       # four people and a bus


def _to_nv12(bgr):
    h, w = bgr.shape[:2]
    i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420)
    u = i420[h:h + h // 4].reshape(h // 2, w // 2)
    v = i420[h + h // 4:].reshape(h // 2, w // 2)
    uv = np.empty((h // 2, w), np.uint8)
    uv[:, 0::2], uv[:, 1::2] = u, v
    return np.vstack((i420[:h], uv)).tobytes()


def build_clip(width, height, frames=FRAMES):
    """Write the clip once; the frames pan slowly so nothing is a static image."""
    folder = CLIP_ROOT / f"clip_{width}x{height}"
    if len(list(folder.glob("f*.nv12"))) == frames:
        return folder
    folder.mkdir(parents=True, exist_ok=True)
    image = _source_image()
    # The camera is mounted sideways, so the sensor frame is landscape and the
    # upright picture is portrait: height x width.
    scale = width / image.shape[0]
    resized = cv2.resize(image, None, fx=scale, fy=scale,
                         interpolation=cv2.INTER_AREA)
    spare = max(resized.shape[1] - height, 0)
    for i in range(frames):
        offset = int(spare * (0.5 + 0.5 * math.sin(2 * math.pi * i / frames)))
        portrait = resized[:width, offset:offset + height]
        # rotate=270 undoes this, so what reaches YOLO is upright.
        landscape = cv2.rotate(portrait, cv2.ROTATE_90_CLOCKWISE)
        (folder / f"f{i:03d}.nv12").write_bytes(_to_nv12(landscape))
    return folder


def replay_pipeline(width, height, fps, frames=FRAMES):
    folder = build_clip(width, height, frames)
    # rawvideoparse is what stamps each frame with a time. Without it,
    # identity has nothing to sync to and the source free-runs flat out.
    return (f'multifilesrc location="{folder}/f%03d.nv12" start-index=0 '
            f"stop-index={frames - 1} loop=true "
            f"! rawvideoparse format=nv12 width={width} height={height} "
            f"framerate={fps}/1 "
            "! identity sync=true "
            "! queue leaky=downstream max-size-buffers=1 "
            "! videoconvert ! video/x-raw,format=BGR "
            "! appsink drop=true max-buffers=1 sync=false")
