#!/usr/bin/env python3
"""Camera calibration tool using checkerboard pattern."""
import cv2
import numpy as np
import os
import yaml
import argparse
from pathlib import Path

from ..camera import Camera


class CameraCalibrator:
    """Perform camera calibration using OpenCV checkerboard detection."""

    def __init__(self, pattern_size=(9, 6), square_size=0.025):
        self.pattern_size = pattern_size
        self.square_size = square_size

        self.criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

        self.objp = np.zeros((np.prod(pattern_size), 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:pattern_size[0], 0:pattern_size[1]].T.reshape(-1, 2)
        self.objp *= square_size

        self.objpoints = []
        self.imgpoints = []

    def add_frame(self, gray_frame):
        """Try to detect checkerboard and add calibration points."""
        ret, corners = cv2.findChessboardCorners(gray_frame, self.pattern_size, None)

        if ret:
            refined = cv2.cornerSubPix(gray_frame, corners, (11, 11), (-1, -1), self.criteria)
            self.objpoints.append(self.objp)
            self.imgpoints.append(refined)
            return True, corners
        return False, None

    def calibrate(self, frame_shape):
        """Compute calibration after collecting enough frames."""
        if len(self.objpoints) < 3:
            print(f"Need at least 3 calibration frames, have {len(self.objpoints)}")
            return None

        ret, K, D, rvecs, tvecs = cv2.calibrateCamera(
            self.objpoints, self.imgpoints, frame_shape[::-1], None, None)

        if ret:
            return {
                'K': K,
                'D': D,
                'rvecs': rvecs,
                'tvecs': tvecs,
                'error': np.sqrt(np.mean([cv2.projectPoints(self.objpoints[i], rvecs[i], tvecs[i], K, D)[1]
                                          for i in range(len(self.objpoints))])),
            }
        return None

    def save_calibration(self, output_path, calibration):
        """Save calibration to YAML file."""
        if calibration is None:
            print("No calibration to save")
            return

        calib_dict = {
            'camera_matrix': calibration['K'].tolist(),
            'distortion_coefficients': calibration['D'].tolist(),
            'reprojection_error': float(calibration['error']),
        }

        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        with open(output_path, 'w') as f:
            yaml.dump(calib_dict, f)
        print(f"Calibration saved to {output_path}")


def main(args=None):
    parser = argparse.ArgumentParser(description='Camera calibration tool')
    parser.add_argument('--output', default='config/camera_intrinsics.yaml',
                        help='Output calibration file')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)

    args = parser.parse_args(args)

    print("Starting camera calibration...")
    print("Show checkerboard pattern to camera. Press SPACE to capture frame, Q to finish.")

    camera = Camera(width=args.width, height=args.height)
    if not camera.open():
        print("Failed to open camera")
        return

    calibrator = CameraCalibrator()
    frame_count = 0

    try:
        while True:
            frame = camera.read()
            if frame is None:
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            ret, corners = calibrator.add_frame(gray.copy())

            display = frame.copy()
            if ret and corners is not None:
                cv2.drawChessboardCorners(display, calibrator.pattern_size, corners, ret)
                cv2.putText(display, f"Captured: {len(calibrator.objpoints)}", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            else:
                cv2.putText(display, f"Searching... (captured: {len(calibrator.objpoints)})", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

            cv2.imshow('Calibration', display)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord(' '):
                if ret:
                    print(f"Frame captured ({len(calibrator.objpoints)} total)")
                else:
                    print("No checkerboard found in this frame")

    finally:
        camera.close()
        cv2.destroyAllWindows()

        if len(calibrator.objpoints) >= 3:
            print(f"\nCalibrating with {len(calibrator.objpoints)} frames...")
            calibration = calibrator.calibrate((args.height, args.width))
            if calibration:
                calibrator.save_calibration(args.output, calibration)
                print(f"Calibration complete! Error: {calibration['error']:.4f}")
            else:
                print("Calibration failed")
        else:
            print("Not enough frames for calibration")


if __name__ == '__main__':
    main()
