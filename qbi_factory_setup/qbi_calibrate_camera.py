#!/usr/bin/env python3
"""Calibrate the camera against a printed checkerboard.

    python3 -m qbi_factory_setup.qbi_calibrate_camera            # capture, then solve
    python3 -m qbi_factory_setup.qbi_calibrate_camera --auto     # grab automatically
    python3 -m qbi_factory_setup.qbi_calibrate_camera --review   # show current values

Print a checkerboard (the default is the standard 9x6 INNER-CORNER board --
that's a 10x7 grid of squares) and measure one square's edge in millimetres.
Hold it at different angles and distances filling different parts of frame;
tilted views are what actually pin down the lens distortion.

The Pi is usually headless, so by default this streams the live view to
http://<pi>:8080/ and captures when you press Enter in the terminal.

Until you run this, qbi_vision falls back to intrinsics estimated from the
Camera Module 3 Wide's 102-degree diagonal FOV. That is fine for steering
toward a person and not fine for anything metric.
"""

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

import qbi_robot_parameters as params
from qbi_vision.camera import Camera, CameraError
from qbi_vision.webstream import MJPEGServer, DEFAULT_PORT

# Lives with the camera, not with this script: qbi_vision.camera is what
# loads it at runtime, and this tool only runs once. Moving the writer into
# qbi_factory_setup must NOT move the file the reader looks for.
DEFAULT_OUTPUT = (Path(__file__).resolve().parent.parent
                  / "qbi_vision" / "config" / "camera_intrinsics.yaml")
# Inner corners, not squares. A board printed with 10x7 squares has 9x6.
DEFAULT_PATTERN = (9, 6)
DEFAULT_SQUARE_MM = 25.0
MIN_FRAMES = 8

TERM_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)


class Calibrator:
    """Accumulates checkerboard views and solves for the intrinsics."""

    def __init__(self, pattern=DEFAULT_PATTERN, square_mm=DEFAULT_SQUARE_MM):
        self.pattern = pattern
        self.square_mm = square_mm

        # Board model: one Z=0 plane of corners, scaled to real millimetres
        # so the translation vectors come out in mm too.
        grid = np.zeros((pattern[0] * pattern[1], 3), np.float32)
        grid[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2)
        self.board_points = grid * square_mm

        self.object_points = []
        self.image_points = []
        self.image_size = None

    def find_corners(self, frame):
        """Locate the board in a frame. Returns (found, refined_corners)."""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        self.image_size = gray.shape[::-1]

        found, corners = cv2.findChessboardCorners(
            gray, self.pattern,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE +
            cv2.CALIB_CB_FAST_CHECK)
        if not found:
            return False, None
        refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), TERM_CRITERIA)
        return True, refined

    def add(self, corners):
        self.object_points.append(self.board_points)
        self.image_points.append(corners)

    @property
    def count(self):
        return len(self.object_points)

    def coverage(self, width, height):
        """Fraction of a 3x3 grid of the frame that captured corners touch.

        Calibration is only well-conditioned when the board has visited the
        edges, where distortion is strongest -- a stack of centred views
        produces a confident, wrong answer.
        """
        cells = set()
        for corners in self.image_points:
            for (x, y) in corners.reshape(-1, 2):
                cells.add((min(2, int(x / width * 3)), min(2, int(y / height * 3))))
        return len(cells) / 9.0

    def solve(self):
        """Run the calibration. Returns a result dict, or None if it fails."""
        if self.count < MIN_FRAMES:
            return None

        rms, K, D, rvecs, tvecs = cv2.calibrateCamera(
            self.object_points, self.image_points, self.image_size, None, None)
        if not rms:
            return None

        # Mean reprojection error, the number that says whether to trust this.
        total = 0.0
        for i in range(self.count):
            projected, _ = cv2.projectPoints(
                self.object_points[i], rvecs[i], tvecs[i], K, D)
            total += cv2.norm(self.image_points[i], projected, cv2.NORM_L2) / len(projected)
        return {
            "K": K,
            "D": D,
            "rms": float(rms),
            "reprojection_error_px": total / self.count,
            "frames": self.count,
            "image_size": self.image_size,
        }

    def save(self, result, path):
        width, height = result["image_size"]
        fx, fy = result["K"][0, 0], result["K"][1, 1]
        payload = {
            "camera_matrix": result["K"].tolist(),
            "distortion_coefficients": result["D"].ravel().tolist(),
            "image_width": int(width),
            "image_height": int(height),
            "reprojection_error_px": round(result["reprojection_error_px"], 4),
            "rms": round(result["rms"], 4),
            "frames_used": result["frames"],
            "horizontal_fov_deg": round(
                float(np.degrees(2 * np.arctan2(width / 2.0, fx))), 2),
            "vertical_fov_deg": round(
                float(np.degrees(2 * np.arctan2(height / 2.0, fy))), 2),
            "calibrated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w") as fh:
            yaml.safe_dump(payload, fh, sort_keys=False)
        return payload


def load_intrinsics(path=DEFAULT_OUTPUT):
    """Read a saved calibration, or None if there isn't a real one."""
    path = Path(path)
    if not path.exists():
        return None
    with open(path) as fh:
        data = yaml.safe_load(fh) or {}
    # The seeded placeholder has an all-zero distortion vector and no
    # recorded calibration date -- treat that as "not calibrated".
    if not data.get("calibrated_at"):
        return None
    return data


def build_parser():
    p = argparse.ArgumentParser(
        description="Calibrate the QBi camera with a checkerboard.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--output", default=str(DEFAULT_OUTPUT))
    p.add_argument("--pattern", default="9x6",
                   help="INNER corners, e.g. 9x6 for a 10x7-square board")
    p.add_argument("--square-mm", type=float, default=DEFAULT_SQUARE_MM,
                   help="printed square edge length in mm (measure it!)")
    p.add_argument("--frames", type=int, default=15,
                   help=f"how many views to collect (minimum {MIN_FRAMES})")
    p.add_argument("--auto", action="store_true",
                   help="capture automatically instead of on Enter")
    p.add_argument("--auto-interval", type=float, default=1.5, metavar="SEC")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--rotate", type=int, default=params.CAMERA_ROTATE_DEG, choices=(0, 90, 180, 270))
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--no-stream", action="store_true",
                   help="don't serve the live view")
    p.add_argument("--review", action="store_true",
                   help="print the current calibration and exit")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)

    if args.review:
        return _review(args.output)

    try:
        cols, rows = (int(v) for v in args.pattern.lower().split("x"))
    except ValueError:
        print(f"bad --pattern {args.pattern!r}, expected something like 9x6")
        return 1

    calibrator = Calibrator(pattern=(cols, rows), square_mm=args.square_mm)

    try:
        cam = Camera(width=args.width, height=args.height,
                     rotate=args.rotate).open()
    except CameraError as exc:
        print(exc, file=sys.stderr)
        return 1

    server = None
    if not args.no_stream:
        server = MJPEGServer(port=args.port, title="QBi calibration")
        server.start()
        print(f"\nLive view: http://0.0.0.0:{args.port}/")

    print(f"Board: {cols}x{rows} inner corners, {args.square_mm}mm squares")
    print(f"Target: {args.frames} views. Move the board around the frame -- "
          "corners and tilted angles matter most.")
    print("Ctrl+C to stop early and solve with what you have.\n")

    try:
        _collect(cam, calibrator, server, args)
    except KeyboardInterrupt:
        print("\nstopping capture early")
    finally:
        cam.close()
        if server:
            server.stop()

    if calibrator.count < MIN_FRAMES:
        print(f"\nOnly {calibrator.count} views -- need at least {MIN_FRAMES}. "
              "Nothing saved.")
        return 1

    print(f"\nSolving from {calibrator.count} views...")
    result = calibrator.solve()
    if result is None:
        print("Calibration failed to converge. Try again with more varied angles.")
        return 1

    payload = calibrator.save(result, args.output)
    _report(result, payload, args.output)
    return 0


def _collect(cam, calibrator, server, args):
    last_auto = 0.0
    last_frame_id = 0
    width, height = args.width, args.height

    while calibrator.count < args.frames:
        frame, last_frame_id = cam.read_new(last_frame_id, timeout=1.0)
        if frame is None:
            continue

        found, corners = calibrator.find_corners(frame)

        if server:
            view = frame.copy()
            if found:
                cv2.drawChessboardCorners(view, calibrator.pattern, corners, found)
            _hud(view, calibrator, found, args.frames, width, height)
            server.publish(view)

        if not found:
            continue

        if args.auto:
            now = time.monotonic()
            if now - last_auto < args.auto_interval:
                continue
            last_auto = now
            calibrator.add(corners)
            print(f"  captured {calibrator.count}/{args.frames} "
                  f"(coverage {calibrator.coverage(width, height):.0%})")
        else:
            reply = input(f"  board visible -- Enter to capture "
                          f"[{calibrator.count}/{args.frames}], 'd' when done: ")
            if reply.strip().lower() == "d":
                return
            calibrator.add(corners)


def _hud(view, calibrator, found, target, width, height):
    lines = [
        f"captured {calibrator.count}/{target}",
        f"coverage {calibrator.coverage(width, height):.0%}",
        "BOARD FOUND" if found else "searching for board",
    ]
    for i, text in enumerate(lines):
        y = 24 + i * 20
        cv2.putText(view, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(view, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (0, 255, 0) if found else (200, 200, 200), 1, cv2.LINE_AA)


def _report(result, payload, path):
    error = result["reprojection_error_px"]
    print(f"\nSaved to {path}")
    print(f"  reprojection error : {error:.3f} px")
    print(f"  horizontal FOV     : {payload['horizontal_fov_deg']}deg")
    print(f"  vertical FOV       : {payload['vertical_fov_deg']}deg")
    print(f"  fx, fy             : {result['K'][0, 0]:.1f}, {result['K'][1, 1]:.1f}")

    if error < 0.5:
        print("\n  Good calibration.")
    elif error < 1.0:
        print("\n  Usable, but more varied board angles would tighten it.")
    else:
        print("\n  High error -- likely a wrong --square-mm, a non-flat board, "
              "or too many similar views. Consider redoing it.")


def _review(path):
    data = load_intrinsics(path)
    if data is None:
        print(f"No real calibration at {path}.")
        print("qbi_vision is using FOV-estimated intrinsics. Run:")
        print("    python3 -m qbi_factory_setup.qbi_calibrate_camera")
        return 1
    print(f"Calibration from {path}:")
    for key in ("calibrated_at", "frames_used", "reprojection_error_px",
                "horizontal_fov_deg", "vertical_fov_deg",
                "image_width", "image_height"):
        if key in data:
            print(f"  {key:22s} {data[key]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
