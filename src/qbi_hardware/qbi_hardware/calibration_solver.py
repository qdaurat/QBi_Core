"""Solve a joint's calib_offset/motor_dir from two (raw_steps, IK-computed
logical degrees) reference poses.

Shared by test_manual/find_calibration.py (one bench leg) and
qbi_factory_setup/QBi_homing_procedure.py (all 4 legs) -- extracted here so
there's one copy of this math, not two that can drift apart.

The "intended logical angle" for a pose must come from
ik_solver.QBiKinematics.solve_leg_ik, NOT a hand-asserted convention -- an
earlier version of find_calibration.py asked for a hand-typed angle, which
silently assumed the caller's mental model of joint angles matched the IK
solver's own sign/zero convention. It didn't (confirmed: IK gives
hip_fe=-42.6deg for a real "standing, foot straight down" pose, nowhere near
a hand-guessed +45deg) -- that mismatch is what sent a servo into its hard
stop. Anchoring both poses to real IK output removes that whole class of
error.
"""

CENTER_STEPS = 2048
MIN_POSE_SEPARATION_DEG = 15.0


def raw_deg(steps):
    """Steps -> degrees relative to the servo's own raw center (2048), with
    NO calib_offset/motor_dir applied -- the uncalibrated ground truth."""
    return (steps - CENTER_STEPS) * (360.0 / 4096.0)


def solve_calibration(raw_a, logical_a, raw_b, logical_b):
    """Solve calib_offset/motor_dir from two (raw_steps, IK-computed logical deg) pairs.

    logical = (raw_deg - offset) * dir  must hold at both poses.

    Returns None if the two poses are too close together (in raw degrees) for
    the direction sign to be reliable -- with poses close together, ordinary
    hand-positioning imprecision is enough to flip the sign of dir_estimate,
    which looks exactly like "the servo's polarity changed" even though it
    didn't.
    """
    ra, rb = raw_deg(raw_a), raw_deg(raw_b)
    if abs(ra - rb) < MIN_POSE_SEPARATION_DEG:
        return None
    dir_estimate = (logical_a - logical_b) / (ra - rb)
    motor_dir = 1 if dir_estimate > 0 else -1
    offset = ra - logical_a * motor_dir
    return motor_dir, offset, dir_estimate
