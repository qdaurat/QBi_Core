#!/usr/bin/env python3
"""Open the camera and look at the feed. No detection, just pixels.

Run this first when bringing the camera up -- it answers "is the camera
working at all" without dragging YOLO into the picture.

    python3 -m qbi_vision.qbi_camera_view              # browser at :8080
    python3 -m qbi_vision.qbi_camera_view --window     # local X window
    python3 -m qbi_vision.qbi_camera_view --snapshot f.jpg   # one frame, exit
    python3 -m qbi_vision.qbi_camera_view --probe      # diagnose, don't stream

Default is the browser stream because the Pi is usually headless over SSH,
where cv2.imshow has no display to draw on.
"""

import argparse
import subprocess
import sys
import time

import cv2

from .camera import Camera, CameraError, gstreamer_available
from .webstream import MJPEGServer, DEFAULT_PORT


def build_parser():
    p = argparse.ArgumentParser(
        description="View the QBi camera feed.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--rotate", type=int, default=270, choices=(0, 90, 180, 270),
                   help="degrees to rotate each frame; 270 matches how the "
                        "module is currently mounted (it was 180 before the "
                        "camera was remounted)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT,
                   help=f"browser stream port (default {DEFAULT_PORT})")
    p.add_argument("--window", action="store_true",
                   help="show a local OpenCV window instead of streaming")
    p.add_argument("--snapshot", metavar="FILE",
                   help="save a single frame to FILE and exit")
    p.add_argument("--probe", action="store_true",
                   help="report camera/pipeline status and exit")
    p.add_argument("--duration", type=float, default=None, metavar="SEC")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)

    if args.probe:
        return probe()

    try:
        cam = Camera(width=args.width, height=args.height, fps=args.fps,
                     rotate=args.rotate).open()
    except CameraError as exc:
        print(exc, file=sys.stderr)
        return 1

    try:
        if args.snapshot:
            return _snapshot(cam, args.snapshot)
        if args.window:
            return _window(cam, args.duration)
        return _stream(cam, args.port, args.duration)
    finally:
        cam.close()
        stats = cam.stats
        print(f"\ncaptured {stats['frames']} frames in {stats['elapsed_s']:.1f}s "
              f"({stats['capture_fps']:.1f} fps)")


def _snapshot(cam, path):
    frame, _ = cam.read_new(0, timeout=5.0)
    if frame is None:
        print("No frame arrived within 5s", file=sys.stderr)
        return 1
    cv2.imwrite(path, frame)
    print(f"wrote {path} ({frame.shape[1]}x{frame.shape[0]})")
    return 0


def _window(cam, duration):
    print("Showing camera window. Press q to quit.")
    started = time.monotonic()
    last_id = 0
    while True:
        if duration is not None and time.monotonic() - started >= duration:
            break
        frame, last_id = cam.read_new(last_id, timeout=1.0)
        if frame is None:
            continue
        cv2.imshow("QBi camera", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cv2.destroyAllWindows()
    return 0


def _stream(cam, port, duration):
    server = MJPEGServer(port=port, title="QBi camera")
    server.start()
    print(f"\nStreaming at  http://{_lan_ip()}:{port}/")
    print("Ctrl+C to stop.\n")

    started = time.monotonic()
    last_id = 0
    try:
        while True:
            if duration is not None and time.monotonic() - started >= duration:
                break
            frame, last_id = cam.read_new(last_id, timeout=1.0)
            if frame is not None:
                server.publish(frame)
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        server.stop()
    return 0


def probe():
    """Report everything relevant to whether the camera can work."""
    print("OpenCV GStreamer support:",
          "yes" if gstreamer_available() else "NO -- rebuild opencv with GStreamer")

    print("\nCSI sensor binding:")
    try:
        out = subprocess.run(["media-ctl", "-d", "/dev/media0", "-p"],
                             capture_output=True, text=True, timeout=5).stdout
        entities = [ln.strip() for ln in out.splitlines() if ln.strip().startswith("- entity")]
        sensor = [e for e in entities if "imx" in e.lower()]
        if sensor:
            print(f"  BOUND: {sensor[0]}")
        else:
            print("  NOT BOUND -- no imx708 entity in the media graph")
            print("  entities present:")
            for e in entities:
                print(f"    {e}")
    except FileNotFoundError:
        print("  media-ctl not installed (apt install v4l-utils)")
    except Exception as exc:
        print(f"  could not probe: {exc}")

    print("\nconfig.txt camera overlay:")
    try:
        with open("/boot/firmware/config.txt") as fh:
            lines = [ln.strip() for ln in fh if "imx" in ln or "camera_auto_detect" in ln]
        for ln in lines or ["  (no camera overlay lines found)"]:
            print(f"  {ln}")
        if any("cam0" in ln for ln in lines):
            print("\n  NOTE: overlay says cam0 but the camera is on CAM1.")
            print("  Fix with:")
            print("    sudo sed -i 's/imx708,cam0/imx708,cam1/' /boot/firmware/config.txt")
            print("    sudo reboot")
    except Exception as exc:
        print(f"  could not read config.txt: {exc}")

    print("\nTrying to open the camera...")
    try:
        with Camera(verbose=False) as cam:
            frame, _ = cam.read_new(0, timeout=5.0)
            if frame is None:
                print("  opened, but no frames arrived")
                return 1
            print(f"  OK -- got a {frame.shape[1]}x{frame.shape[0]} frame")
            return 0
    except CameraError as exc:
        print(f"  FAILED\n{exc}")
        return 1


def _lan_ip():
    """Best-effort LAN address, for printing a clickable URL."""
    import socket
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "0.0.0.0"


if __name__ == "__main__":
    sys.exit(main())
