"""qbi.params is hand-edited: check it is self-consistent, agrees with the
calibration records, and still has the shape the calibration writer edits."""

import json

import pytest

import qbi.params as params
from qbi import paths
from qbi.calibration.leg_calibration import write_params


def test_twelve_joints_everywhere():
    for name in ("SERVO_IDS", "JOINT_NAMES", "CALIB_OFFSETS", "MOTOR_DIRS"):
        assert len(getattr(params, name)) == 12, name
    assert len(set(params.SERVO_IDS)) == 12


def test_servo_ids_are_leg_then_joint():
    # 11,12,13 = FL hip_aa, hip_fe, knee; 21.. = FR; and so on
    for i, sid in enumerate(params.SERVO_IDS):
        assert sid == (i // 3 + 1) * 10 + (i % 3 + 1)
        leg, joint = params.JOINT_NAMES[i].split("_", 1)
        assert leg.upper() == params.LEG_NAMES[i // 3]
        assert joint == params.JOINT_TYPES[i % 3]


def test_motor_dirs_are_signs():
    assert set(params.MOTOR_DIRS) <= {-1, 1}


def test_chains_cover_every_servo_once():
    joints = sorted(j for chain in params.SERVO_CHAINS.values() for j in chain)
    assert joints == list(range(12))


def test_safe_ranges():
    assert set(params.SAFE_RANGE_DEG_BY_JOINT_TYPE) == set(params.JOINT_TYPES)
    for lo, hi in params.SAFE_RANGE_DEG_BY_JOINT_TYPE.values():
        assert lo < hi
    assert params.SAFE_RANGE_DEG_BY_JOINT_TYPE["knee"][1] <= 0  # knees fold one way


def test_gait_settings():
    assert params.GAIT in params.GAIT_MIN_FEET_DOWN
    assert 0.5 <= params.TROT_DUTY < 1.0
    assert 0.75 <= params.WALK_DUTY < 1.0
    assert sorted(params.SWING_ORDER) == sorted(params.LEG_NAMES)
    assert params.TROT_FREQ > 0 and params.WALK_FREQ > 0
    assert params.SIT_HEIGHT_MM < params.STAND_HEIGHT_MM


def test_camera_and_eyes():
    assert params.CAMERA_ROTATE_DEG in (0, 90, 180, 270)
    assert set(params.EYES_PANELS) == {"left", "right"}
    buses = {p["bus"] for p in params.EYES_PANELS.values()}
    assert len(buses) == 2
    for panel in params.EYES_PANELS.values():
        assert panel["pins"] in ("left", "right")


@pytest.mark.parametrize("leg", params.LEG_NAMES)
def test_records_agree_with_params(leg):
    """The record is what the calibration measured; params is what runs."""
    record = json.loads((paths.CALIBRATION_RECORDS / f"{leg}.json").read_text())
    base = params.LEG_NAMES.index(leg) * 3
    for j in range(3):
        joint = record["joints"][params.JOINT_NAMES[base + j]]
        assert joint["offset"] == pytest.approx(params.CALIB_OFFSETS[base + j], abs=0.01)
        assert joint["dir"] == params.MOTOR_DIRS[base + j]


def test_calibration_writer_edits_only_its_lines(tmp_path):
    copy = tmp_path / "params.py"
    original = paths.PARAMS_FILE.read_text()
    copy.write_text(original)
    results = [{"offset": 1.5, "dir": 1}, {"offset": -2.5, "dir": -1}, {"offset": 3.5, "dir": 1}]
    write_params(1, results, path=copy)
    changed = [(a, b) for a, b in zip(original.splitlines(), copy.read_text().splitlines()) if a != b]
    assert len(changed) == 2
    assert changed[0][1].startswith("CALIB_OFFSETS = [") and "1.5, -2.5, 3.5" in changed[0][1]
    assert changed[1][1].startswith("MOTOR_DIRS = [")
    ns = {}
    exec(copy.read_text(), ns)
    assert ns["CALIB_OFFSETS"][3:6] == [1.5, -2.5, 3.5]
    assert ns["MOTOR_DIRS"][3:6] == [1, -1, 1]
