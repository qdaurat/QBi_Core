#!/usr/bin/env python3
"""The camera in a browser: plain pictures, no person detection.

    python3 -m qbi.vision.view                      # http://<robot>:8080/
    python3 -m qbi.vision.view --width 640 --height 360 --port 8080

Frames are rotated params.CAMERA_ROTATE_DEG like everywhere else, so the
picture is portrait (a 640x360 sensor size gives 360x640). Runs at nice 10
off core 0, so it can stream while the robot walks. The stream is
/stream.mjpg (any /<name>/stream.mjpg too). Loads Raspberry Pi's libcamera
by itself. Ctrl+C or SIGTERM stops it.
"""

import argparse
import signal
import sys
import threading
import time

from qbi import params
from qbi.vision.libcamera_env import with_libcamera


def build_parser():
    from qbi.vision.camera import DEFAULT_FPS, DEFAULT_HEIGHT, DEFAULT_WIDTH
    p = argparse.ArgumentParser(
        description="Serve the QBi camera as an MJPEG stream (no detection).",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    p.add_argument("--width", type=int, default=DEFAULT_WIDTH,
                   help=f"sensor-side width (default {DEFAULT_WIDTH})")
    p.add_argument("--height", type=int, default=DEFAULT_HEIGHT,
                   help=f"sensor-side height (default {DEFAULT_HEIGHT})")
    p.add_argument("--fps", type=int, default=DEFAULT_FPS,
                   help=f"frames per second (default {DEFAULT_FPS})")
    p.add_argument("--port", type=int, default=params.CAMERA_STREAM_PORT,
                   help=f"HTTP port (default {params.CAMERA_STREAM_PORT})")
    p.add_argument("--duration", type=float, default=None, metavar="SEC",
                   help="stop after this long")
    p.add_argument("--quiet", action="store_true")
    return p


def check_args(parser, args):
    for name in ("width", "height", "fps"):
        if getattr(args, name) <= 0:
            parser.error(f"--{name} must be positive")
    if not 0 < args.port < 65536:
        parser.error("--port must be 1..65535")


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    check_args(parser, args)

    from qbi.vision.camera import Camera, CameraError
    from qbi.vision.process import keep_off_the_control_core
    from qbi.vision.stream import MJPEGServer

    keep_off_the_control_core()
    stop = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())

    camera = Camera(width=args.width, height=args.height, fps=args.fps,
                    verbose=not args.quiet)
    try:
        camera.open()
    except CameraError as exc:
        print(exc, file=sys.stderr)
        return 1
    try:
        server = MJPEGServer(port=args.port, title="QBi camera").start()
    except OSError as exc:
        camera.close()
        print(f"Could not serve on port {args.port}: {exc}", file=sys.stderr)
        return 1
    print(f"camera at http://<robot>:{args.port}/", flush=True)

    started = time.monotonic()
    last_id = 0
    try:
        while not stop.is_set():
            if (args.duration is not None
                    and time.monotonic() - started >= args.duration):
                break
            frame, last_id = camera.read_new(last_id, timeout=0.5)
            if frame is not None:
                server.publish(frame)
    finally:
        server.stop()
        camera.close()
    return 0


if __name__ == "__main__":
    with_libcamera(__spec__.name, sys.argv[1:])   # before the camera opens
    sys.exit(main())
