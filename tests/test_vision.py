"""Vision tests that need no camera: bearing geometry, the tracker, intrinsics."""

import math

import numpy as np
import pytest

from qbi import params, paths
from qbi.vision.camera import Camera, load_intrinsics
from qbi.vision.detector import Detection
from qbi.vision.geometry import CameraGeometry
from qbi.vision.tracker import PersonTracker

K = [[600.0, 0.0, 640.0], [0.0, 600.0, 360.0], [0.0, 0.0, 1.0]]


def person(cx, cy=360.0, w=100.0, h=300.0, confidence=0.9):
    return Detection(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2, confidence)


# -- geometry ---------------------------------------------------------------

def test_bearing_is_zero_ahead_and_positive_to_the_right():
    g = CameraGeometry.rotated(K, None, 1280, 720, 0)
    assert abs(g.bearing(person(640)).bearing_deg) < 1e-9
    right = g.bearing(person(1240))
    assert math.isclose(right.bearing_rad, math.atan2(600, 600))
    assert right.offset_frac > 0.9
    assert g.bearing(person(40)).bearing_deg < 0


def test_closeness_is_box_height_over_frame_height():
    g = CameraGeometry.rotated(K, None, 1280, 720, 0)
    assert math.isclose(g.bearing(person(640, h=360)).closeness, 0.5)
    assert g.bearing(person(640, h=2000)).closeness == 1.0


@pytest.mark.parametrize("rotate", [90, 270])
def test_quarter_turn_makes_the_frame_portrait_and_keeps_centre_ahead(rotate):
    g = CameraGeometry.rotated(K, None, 1280, 720, rotate)
    assert (g.width, g.height) == (720, 1280)
    assert abs(g.bearing(person(359.5, 639.5)).bearing_deg) < 0.2
    assert g.bearing(person(600, 639.5)).bearing_deg > 10


def test_half_turn_mirrors_the_principal_point():
    g = CameraGeometry.rotated([[600, 0, 600], [0, 600, 300], [0, 0, 1]],
                               None, 1280, 720, 180)
    assert (g.width, g.height) == (1280, 720)
    assert g.cx == 1280 - 1 - 600


def test_rotation_drops_only_tangential_distortion():
    D = [0.1, 0.01, 0.002, 0.003, 0.0]
    assert list(CameraGeometry.rotated(K, D, 1280, 720, 90).D) == [0.1, 0.01, 0, 0, 0]
    assert list(CameraGeometry.rotated(K, D, 1280, 720, 180).D) == D


def test_bad_rotation_is_refused():
    with pytest.raises(ValueError):
        CameraGeometry.rotated(K, None, 1280, 720, 45)


def test_head_frac_runs_from_top_to_bottom():
    g = CameraGeometry.rotated(K, None, 1280, 720, 0)
    assert g.bearing(Detection(600, 0, 700, 300, 0.9)).head_frac < -0.8
    assert g.bearing(Detection(600, 600, 700, 720, 0.9)).head_frac > 0.6


# -- tracker ----------------------------------------------------------------

def test_tracker_acquires_the_largest_person():
    tracker = PersonTracker()
    small, big = person(200, h=200), person(900, h=500)
    assert tracker.update([small, big], 1280) is big


def test_a_bigger_passer_by_does_not_steal_the_lock():
    tracker = PersonTracker()
    tracker.update([person(300)], 1280)
    same, passer_by = person(320), person(900, h=600)
    assert tracker.update([passer_by, same], 1280) is same


def test_tracker_reacquires_when_the_target_jumped_too_far():
    tracker = PersonTracker(max_jump_frac=0.1)
    tracker.update([person(100)], 1280)
    far = person(1000)
    assert tracker.update([far], 1280) is far


def test_tracker_ignores_low_confidence_detections():
    tracker = PersonTracker(min_confidence=0.5)
    assert tracker.update([person(640, confidence=0.3)], 1280) is None


def test_tracker_coasts_through_a_brief_occlusion_then_gives_up():
    tracker = PersonTracker(patience=3)
    target = tracker.update([person(640)], 1280)
    for _ in range(3):
        assert tracker.update([], 1280) is target
    assert tracker.update([], 1280) is None
    assert tracker.target is None


# -- intrinsics -------------------------------------------------------------

CALIBRATED = """\
camera_matrix: [[800.0, 0.0, 320.0], [0.0, 810.0, 240.0], [0.0, 0.0, 1.0]]
distortion_coefficients: [0.1, 0.0, 0.0, 0.0, 0.0]
image_width: 640
image_height: 480
calibrated_at: "2026-01-01 00:00:00"
"""


def test_the_shipped_placeholder_counts_as_uncalibrated():
    assert paths.CAMERA_INTRINSICS.exists()
    assert load_intrinsics() is None


def test_missing_file_counts_as_uncalibrated(tmp_path):
    assert load_intrinsics(tmp_path / "nope.yaml") is None


def test_uncalibrated_camera_estimates_k_from_the_lens_fov(tmp_path, monkeypatch):
    monkeypatch.setattr(paths, "CAMERA_INTRINSICS", tmp_path / "nope.yaml")
    K_est, D = Camera(width=1280, height=720).camera_matrix()
    diagonal = 2 * math.degrees(math.atan2(math.hypot(1280, 720) / 2, K_est[0, 0]))
    assert math.isclose(diagonal, 102.0)
    assert (K_est[0, 2], K_est[1, 2]) == (640.0, 360.0)
    assert not np.any(D)


def test_calibration_is_loaded_and_rescaled_to_the_capture_size(tmp_path, monkeypatch):
    path = tmp_path / "intrinsics.yaml"
    path.write_text(CALIBRATED)
    monkeypatch.setattr(paths, "CAMERA_INTRINSICS", path)

    K_same, D = Camera(width=640, height=480).camera_matrix()
    assert K_same[0, 0] == 800.0 and D[0] == 0.1

    K_big, _ = Camera(width=1280, height=720).camera_matrix()
    assert K_big[0, 0] == 1600.0 and K_big[0, 2] == 640.0
    assert K_big[1, 1] == 810.0 * 1.5 and K_big[1, 2] == 360.0


def test_a_broken_calibration_file_falls_back_to_the_estimate(tmp_path, monkeypatch):
    path = tmp_path / "intrinsics.yaml"
    path.write_text("camera_matrix: [[1, 2\ncalibrated_at: x\n")
    monkeypatch.setattr(paths, "CAMERA_INTRINSICS", path)
    K_est, _ = Camera(width=1280, height=720).camera_matrix()
    assert K_est[0, 2] == 640.0


# -- vision in its own process -------------------------------------------------

def test_vision_process_hands_over_the_newest_sighting_without_blocking():
    import multiprocessing as mp
    import time
    from qbi.vision.process import VisionProcess

    vp = VisionProcess()
    assert vp.latest() == (None, float("inf"), 0)       # nothing yet, no wait
    vp._conn, child = mp.Pipe()
    now = time.monotonic()
    child.send(("seen", ("old", now - 1.0, 1)))
    child.send(("seen", ("new", now - 0.2, 2)))
    time.sleep(0.05)
    bearing, age, count = vp.latest()
    assert (bearing, count) == ("new", 2)
    assert 0.2 <= age < 1.0
    assert vp.latest()[0] == "new"                      # kept between polls


def test_the_camera_uses_the_noir_tuning(tmp_path, monkeypatch):
    assert params.CAMERA_TUNING.endswith("noir"), "plain tuning = purple pictures"
    from qbi import paths
    from qbi.vision import camera
    monkeypatch.setattr(paths, "LIBCAMERA_TUNING_DIR", tmp_path)
    env = {}
    camera.use_tuning(env=env)
    assert env == {}, "no file installed: leave libcamera's own choice"
    (tmp_path / f"{params.CAMERA_TUNING}.json").write_text("{}")
    camera.use_tuning(env=env)
    assert env["LIBCAMERA_RPI_TUNING_FILE"] == str(tmp_path / f"{params.CAMERA_TUNING}.json")
    env = {"LIBCAMERA_RPI_TUNING_FILE": "/mine.json"}
    camera.use_tuning(env=env)
    assert env["LIBCAMERA_RPI_TUNING_FILE"] == "/mine.json", "the user's choice wins"
