"""Shared harness for the FL leg bench tests (test_leg_accuracy/smoothness/robustness.py).

Servo 1 = hip AA, servo 2 = hip FE, servo 3 = knee -- this is joint indices
0-2 of the full 12-servo robot (fl_hip_aa, fl_hip_fe, fl_knee), i.e. leg_index=0
in ik_solver.QBiKinematics. CALIB_OFFSETS/MOTOR_DIRS come from
qbi_robot_parameters.py (indices 0-2) -- that file is the single source of
truth shared with hardware_node.py, so this harness and the real robot can't
silently drift out of sync the way they did before. See that file's header
comment for how much to trust the current FL-leg values.
"""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qbi_hardware"))
from Feetech import FeetechQBi  # noqa: E402
from ik_solver import QBiKinematics  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

SERVO_IDS = params.SERVO_IDS[0:3]
JOINT_NAMES = params.JOINT_NAMES[0:3]
LEG_INDEX = 0  # FL, per ik_solver.QBiKinematics.solve_leg_ik

CALIB_OFFSETS = params.CALIB_OFFSETS[0:3]
MOTOR_DIRS = params.MOTOR_DIRS[0:3]

STEPS_PER_DEGREE = 4096 / 360.0
CENTER_STEPS = 2048

_ik = QBiKinematics()

# Foot position (mm, relative to hip) defining the bench "standing" crouch.
STANDING_FOOT_XYZ = (0, -42, -150)

# Logical joint degrees for the standing pose, DERIVED from the IK at import
# time rather than hand-typed. A hand-typed [0, 45, -90] lived here before,
# and its hip_fe sign disagreed with the IK's own convention (the true value
# is about [0, -42.6, -73.3]) -- which made every joint-space sweep drive
# hip_fe forward into the hardstop after a *correct* calibration, and kept
# tricking us into flipping motor_dir to compensate. Deriving it here makes
# that entire class of mismatch impossible.
STANDING_POSE_DEGS = _ik.solve_leg_ik(*STANDING_FOOT_XYZ, LEG_INDEX)


def joint_deg_to_steps(joint_index, logical_deg):
    """Logical joint degrees (0 = homed/calibrated zero) -> raw steps for one
    joint, clamped to the joint type's safe range first -- the same backstop
    hardware_node applies, so bench tests can't command into a hardstop."""
    lo, hi = params.safe_range_deg(joint_index)
    clamped_deg = max(lo, min(hi, logical_deg))
    if clamped_deg != logical_deg:
        print(f"  WARNING: {JOINT_NAMES[joint_index]} commanded {logical_deg:+.1f}deg, "
              f"clamped to {clamped_deg:+.1f}deg (safe range {lo}..{hi})")
    corrected_deg = (clamped_deg * MOTOR_DIRS[joint_index]) + CALIB_OFFSETS[joint_index]
    return CENTER_STEPS + int(corrected_deg * STEPS_PER_DEGREE)


def steps_to_deg(joint_index, steps):
    """Raw steps -> logical joint degrees, inverse of joint_deg_to_steps."""
    raw_deg = (steps - CENTER_STEPS) * (360.0 / 4096.0)
    return (raw_deg - CALIB_OFFSETS[joint_index]) * MOTOR_DIRS[joint_index]


def foot_to_logical_degrees(x, y, z):
    """Foot position (mm, relative to hip) -> IK's raw [hip_aa, hip_fe, knee]
    degrees -- the same convention foot_to_steps feeds through calibration."""
    return _ik.solve_leg_ik(x, y, z, LEG_INDEX)


def foot_to_steps(x, y, z):
    """Foot position (mm, relative to hip) -> 3 raw step targets for servos 1-3."""
    ik_degrees = foot_to_logical_degrees(x, y, z)
    return [joint_deg_to_steps(i, deg) for i, deg in enumerate(ik_degrees)]


def make_driver(port="/dev/ttyUSB0", baud=1_000_000):
    return FeetechQBi(port=port, baud=baud, servo_ids=SERVO_IDS)


def ping_all(driver):
    """Returns {servo_id: model_number}, only for servos that responded."""
    return {servo_id: model for servo_id in SERVO_IDS if (model := driver.ping(servo_id)) is not None}


def read_all(driver):
    """Returns {servo_id: ServoState}, only for servos that answered this poll."""
    states = {}
    for servo_id in SERVO_IDS:
        state = driver.read_state(servo_id)
        if state is not None:
            states[servo_id] = state
    return states


def move_foot(driver, x, y, z, speed=1000, accel=None):
    steps = foot_to_steps(x, y, z)
    driver.sync_write_positions(SERVO_IDS, steps, speed=speed, accel=accel)
    return steps


def move_joints(driver, target_degs, speed=1000, accel=None):
    """Direct joint-space move: target_degs is [hip_aa, hip_fe, knee] logical
    degrees (0 = each joint's own homed/calibrated zero), bypassing IK
    entirely -- unlike move_foot, this doesn't correspond to any particular
    foot position; it's for exercising all 3 servos through an identical,
    directly-comparable angular range regardless of what that means for the
    foot in Cartesian space.
    """
    steps = [joint_deg_to_steps(i, deg) for i, deg in enumerate(target_degs)]
    driver.sync_write_positions(SERVO_IDS, steps, speed=speed, accel=accel)
    return steps


def sweep_endpoints(joint_range):
    """All 3 joints sweep +/-joint_range around the standing pose
    (STANDING_POSE_DEGS), not around each servo's raw zero."""
    start_degs = [center - joint_range for center in STANDING_POSE_DEGS]
    end_degs = [center + joint_range for center in STANDING_POSE_DEGS]
    return start_degs, end_degs


def wait_all_arrived(driver, target_steps, tolerance_steps, timeout, poll_interval):
    """Poll all 3 servos until each is within tolerance of its target (or timeout).

    Returns a dict per servo_id: {"arrived": bool, "elapsed": float,
    "final_position": int|None}, so callers can see per-joint arrival time --
    useful for spotting one joint lagging behind the others.
    """
    deadline = time.monotonic() + timeout
    start = time.monotonic()
    result = {
        servo_id: {"arrived": False, "elapsed": None, "final_position": None}
        for servo_id in SERVO_IDS
    }
    while time.monotonic() < deadline and not all(r["arrived"] for r in result.values()):
        for servo_id, target in zip(SERVO_IDS, target_steps):
            if result[servo_id]["arrived"]:
                continue
            state = driver.read_state(servo_id)
            if state is None:
                continue
            result[servo_id]["final_position"] = state.position
            if abs(state.position - target) <= tolerance_steps:
                result[servo_id]["arrived"] = True
                result[servo_id]["elapsed"] = time.monotonic() - start
        time.sleep(poll_interval)
    return result
