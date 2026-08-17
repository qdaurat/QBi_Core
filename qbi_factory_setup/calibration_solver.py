"""Solve a joint's calib_offset/motor_dir from reference poses (raw_steps,
IK-computed logical degrees) -- solve_calibration solves both from two
poses; solve_offset solves ONLY calib_offset from two poses when motor_dir
is already known (a pre-established constant from
qbi_robot_parameters.MOTOR_DIRS, not something this file solves for).

Used by qbi_factory_setup/qbi_homing_procedure.py, which solves calib_offset
for all 4 legs -- extracted here so there's one copy of this math, not two
that can drift apart.

The "intended logical angle" for a pose must come from
ik_solver.QBiKinematics.solve_leg_ik, NOT a hand-asserted convention -- an
earlier bench tool asked for a hand-typed angle, which
silently assumed the caller's mental model of joint angles matched the IK
solver's own sign/zero convention. It didn't -- that mismatch is what sent a
servo into its hard stop. Anchoring both poses to real IK output removes
that whole class of error.

The specific trap: a "standing, foot straight down" pose LOOKS like it should
be a round number, and a hand-guess of +45deg for hip_fe is the natural one.
The IK actually gives +41.4deg there (at z=-150), and gave -42.6deg under the
older left-handed convention -- so the guess was wrong by a couple of degrees
in one era and by ~88deg in the other. Read the number from the IK; never
type it.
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


def solve_offset(raw_a, logical_a, raw_b, logical_b, motor_dir):
    """Solve calib_offset from two reference poses, given an ALREADY-KNOWN
    motor_dir (unlike solve_calibration, which solves for both).

    logical = (raw_deg - offset) * motor_dir  =>  offset = raw_deg - logical * motor_dir
    (motor_dir is +-1, so multiplying and dividing by it are the same thing).

    Solved independently from EACH pose and returned as a pair rather than
    pre-averaged -- the caller decides how much disagreement between the
    two is acceptable (ordinary hand-positioning imprecision gives a small
    disagreement; a real mistake -- wrong hardstop logical value, wrong
    MOTOR_DIRS entry, or a pose that wasn't actually where you thought --
    gives a large one).

    Returns None if the two poses are too close together (in raw degrees)
    for the comparison to mean anything -- see MIN_POSE_SEPARATION_DEG.
    """
    ra, rb = raw_deg(raw_a), raw_deg(raw_b)
    if abs(ra - rb) < MIN_POSE_SEPARATION_DEG:
        return None
    offset_a = ra - logical_a * motor_dir
    offset_b = rb - logical_b * motor_dir
    return offset_a, offset_b
