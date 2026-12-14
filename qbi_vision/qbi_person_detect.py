#!/usr/bin/env python3
"""Detect people in the camera feed with YOLOv8.

    python3 -m qbi_vision.qbi_person_detect              # browser at :8080
    python3 -m qbi_vision.qbi_person_detect --window     # local X window
    python3 -m qbi_vision.qbi_person_detect --headless   # console only
    python3 -m qbi_vision.qbi_person_detect --rate 5 --imgsz 320

Prints, for the tracked person, the bearing the gait controller would steer
on -- so you can check the vision half of "follow the human" before letting
it drive any servos.

Ctrl+C to stop.
"""

import argparse
import sys
import time

import cv2

from .camera import Camera, CameraError, DEFAULT_ROTATE
from .detector import PersonDetector, draw_detections, DEFAULT_MODEL
from .geometry import CameraGeometry
from .tracker import PersonTracker
from .webstream import MJPEGServer, DEFAULT_PORT


def build_parser():
    p = argparse.ArgumentParser(
        description="Detect and track people with the QBi camera.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--fps", type=int, default=10)
    p.add_argument("--rotate", type=int, default=DEFAULT_ROTATE, choices=(0, 90, 180, 270))
    p.add_argument("--model", default=str(DEFAULT_MODEL))
    p.add_argument("--imgsz", type=int, default=320,
                   help="YOLO input size (320 is ~4x cheaper than 640)")
    p.add_argument("--conf", type=float, default=0.4,
                   help="confidence threshold")
    p.add_argument("--threads", type=int, default=2,
                   help="inference threads; leave cores for the gait loop")
    p.add_argument("--rate", type=float, default=8.0, metavar="HZ",
                   help="max detections per second (default 8)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--window", action="store_true",
                   help="local OpenCV window instead of a browser stream")
    p.add_argument("--headless", action="store_true",
                   help="no video output at all, just console lines")
    p.add_argument("--duration", type=float, default=None, metavar="SEC")
    p.add_argument("--quiet", action="store_true")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)

    detector = PersonDetector(model_path=args.model, confidence=args.conf,
                              image_size=args.imgsz, threads=args.threads,
                              verbose=not args.quiet)
    if not detector.available:
        print("\nCannot run detection without the model. Check that:")
        print(f"  - {args.model} exists")
        print("  - ultralytics is installed:  pip install ultralytics")
        return 1

    try:
        cam = Camera(width=args.width, height=args.height, fps=args.fps,
                     rotate=args.rotate, verbose=not args.quiet).open()
    except CameraError as exc:
        print(exc, file=sys.stderr)
        return 1

    geometry = CameraGeometry.from_camera(cam)
    tracker = PersonTracker()

    if not args.quiet:
        print(f"Camera horizontal FOV: {geometry.horizontal_fov_deg:.1f}deg")
        print("Warming up the model...")
    detector.warmup()

    server = None
    if not args.headless and not args.window:
        server = MJPEGServer(port=args.port, title="QBi person detection")
        server.start()
        print(f"\nStreaming at  http://{_lan_ip()}:{args.port}/")
    elif args.window:
        print("\nShowing window. Press q to quit.")
    print("Ctrl+C to stop.\n")

    period = 1.0 / args.rate
    started = time.monotonic()
    next_tick = started
    last_frame_id = 0
    last_log = 0.0
    frames = 0

    try:
        while True:
            if args.duration is not None and time.monotonic() - started >= args.duration:
                break

            frame, last_frame_id = cam.read_new(last_frame_id, timeout=1.0)
            if frame is None:
                continue

            detections = detector.detect(frame)
            target = tracker.update(detections, frame.shape[1])
            bearing = geometry.bearing(target) if target else None
            frames += 1

            if not args.quiet:
                last_log = _maybe_log(detections, target, bearing, tracker,
                                      detector, last_log)

            if server or args.window:
                annotated = draw_detections(
                    frame, detections, target=target,
                    hud=_hud(detections, bearing, tracker, detector))
                if server:
                    server.publish(annotated)
                else:
                    cv2.imshow("QBi person detection", annotated)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break

            next_tick += period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        cam.close()
        if server:
            server.stop()
        if args.window:
            cv2.destroyAllWindows()

        elapsed = time.monotonic() - started
        stats = detector.stats
        print(f"\n{frames} frames in {elapsed:.1f}s "
              f"({frames / elapsed if elapsed else 0:.1f} fps end-to-end)")
        print(f"inference: {stats['avg_ms']:.0f} ms/frame "
              f"(={stats['fps']:.1f} fps ceiling)")
        print(f"camera:    {cam.stats['capture_fps']:.1f} fps captured")
    return 0


def _hud(detections, bearing, tracker, detector):
    lines = [f"people: {len(detections)}   infer: {detector.stats['avg_ms']:.0f}ms"]
    if bearing:
        state = "COASTING" if tracker.is_coasting else "TRACKING"
        lines.append(f"{state}  bearing {bearing.bearing_deg:+.1f}deg  "
                     f"close {bearing.closeness:.2f}")
    else:
        lines.append("no target")
    return lines


def _maybe_log(detections, target, bearing, tracker, detector, last_log):
    now = time.monotonic()
    if now - last_log < 0.5:
        return last_log

    if bearing is None:
        print(f"  {len(detections)} detected | no target")
        return now

    direction = "left" if bearing.bearing_deg < 0 else "right"
    state = "coasting" if tracker.is_coasting else "tracking"
    print(f"  {len(detections)} detected | {state} | "
          f"bearing {bearing.bearing_deg:+6.1f}deg ({direction:5s}) | "
          f"closeness {bearing.closeness:.2f} | "
          f"conf {bearing.confidence:.2f} | "
          f"{detector.stats['avg_ms']:.0f}ms")
    return now


def _lan_ip():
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
