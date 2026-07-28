"""Tunable parameters for the QBi robot: servo bus config, per-joint
calibration (offset/direction), and safe range-of-motion limits.

hardware_node.py and the qbi_hardware/test_manual bench-test scripts both
import from here, so there is exactly one place calibration values live.
Previously hardware_node.py and test_manual/leg_common.py each kept their
own copy of the FL leg's values, which silently drifted out of sync (one
had motor_dir=-1 for fl_hip_fe, the other +1, with nothing to catch it).

CALIB_OFFSETS / MOTOR_DIRS / SAFE_RANGE_DEG_BY_JOINT_TYPE are meant to be
(re)written by qbi_factory_setup/QBi_homing_procedure.py after a fresh
build or a servo/horn swap, then hand-tuned afterward as needed. This is a
config file you're expected to edit directly, not a derived artifact.

STANDING_POSE_DEGS / STANDING_FOOT_XYZ (bottom of this file) are the
opposite: DERIVED from the values above (SAFE_RANGE_DEG_BY_JOINT_TYPE +
the leg geometry), not hand-tuned. Don't hardcode a "standing" or
"zero" position anywhere else -- import these instead, so a hardstop
re-measurement or a leg redesign (a real event: THIGH_MM/SHIN_MM below
changed from 80/106 to 90/105 mid-project) automatically propagates
everywhere that cares, instead of leaving stale numbers for someone to
rediscover the hard way.
"""

import math

SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE = 1_000_000

# Leg/body geometry (mm), used by ik_solver.py. L1/L2/L3 (hip link/thigh/shin)
# are the only ones actually used by QBiKinematics.solve_leg_ik() -- L and W
# (body length/width) are currently dead weight, kept for whatever future
# whole-body world-frame work needs them.
# NOT YET RE-MEASURED for the current bench leg -- doesn't block calibration,
# since the "leg fully straight" zero pose used for calibration is exact
# regardless of these values (a general property of the IK's law-of-cosines
# math, not something that depends on L1/L2/L3 being accurate). It DOES
# matter once real foot-position/IK-driven motion needs to be accurate
# (walking, the accuracy square test) -- update these before trusting that.
BODY_LENGTH_MM = 170.0
BODY_WIDTH_MM = 85.0
HIP_LINK_MM = 42.0
THIGH_MM = 90.0
SHIN_MM = 105.0

SERVO_IDS = [11, 12, 13, 21, 22, 23, 31, 32, 33, 41, 42, 43]
JOINT_NAMES = [
    "fl_hip_aa", "fl_hip_fe", "fl_knee",
    "fr_hip_aa", "fr_hip_fe", "fr_knee",
    "rl_hip_aa", "rl_hip_fe", "rl_knee",
    "rr_hip_aa", "rr_hip_fe", "rr_knee",
]
JOINT_TYPES = ["hip_aa", "hip_fe", "knee"]

# UNCONFIRMED for indices 0-2 (FL leg, the one bench leg tested so far): a
# visual test that set motor_dir=[1,1,1] made the joint-space sweep LOOK
# more synchronized, but that does not validate calibration -- motor_dir's
# sign only changes rotation direction, not sweep magnitude/timing, so a
# symmetric sweep looks "in sync" for any consistent sign choice. Re-run
# QBi_homing_procedure.py (IK-anchored two-pose solve, not a visual check)
# for a trustworthy answer before relying on these for real gait control.
# Indices 3-11 (FR/RL/RR legs) are inherited from the original repo and
# have NEVER been validated against real hardware on this specific robot.
CALIB_OFFSETS = [-0.06, 42.19, -87.28, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
MOTOR_DIRS = [1, 1, -1, 1, 1, -1, 1, -1, 1, -1, 1, -1]

# Safe logical-degree range PER JOINT TYPE, not per-servo -- calibration
# already normalizes every servo of a given type to the same logical
# convention (ik_solver.py's own theta output), so one range per type
# applies across all 4 legs.
#
# These are in IK-LOGICAL degrees (ik_solver.py's convention), NOT physical
# "0..180 fold" degrees:
#   - hip_fe: 0 = leg fully straight; backward swing NEGATIVE (mechanical
#     hardstop measured at -90, bound set 5deg inside it). Upper bound 0 is
#     a judgment call -- real IK output for standing/walking stays negative
#     at bench heights, so forward-of-vertical isn't needed yet.
#   - knee: 0 = fully straight; folding is ALWAYS NEGATIVE in ik_solver's
#     theta3 (structurally <= 0), reaching -180 at the full forward-fold
#     hardstop (bound set 5deg inside it).
#   - hip_aa: hardstop measured at -30 on the wide-stance side; NOTE this
#     bound sits exactly AT the hardstop (no margin yet) -- consider -25
#     after re-verifying on hardware.
SAFE_RANGE_DEG_BY_JOINT_TYPE = {
    "hip_aa": (-30.0, 30.0),
    "hip_fe": (-90.0, 0.0),
    "knee": (-180.0, 0.0),
}


def joint_type(index):
    """Servo/joint index (0-11) -> joint type ("hip_aa"/"hip_fe"/"knee")."""
    return JOINT_TYPES[index % 3]


def safe_range_deg(index):
    return SAFE_RANGE_DEG_BY_JOINT_TYPE[joint_type(index)]


# STANDING_POSE_DEGS: the bench "standing crouch" joint-space target used by
# joint-space bench tests (e.g. dev_test_scripts/leg_common.py's sweep
# center) -- the MIDPOINT of each joint's SAFE_RANGE_DEG_BY_JOINT_TYPE
# (itself anchored to real, measured hardstops), not a hand-typed guess. A
# hand-typed [0, 45, -90] used to live in leg_common.py, and its hip_fe sign
# silently disagreed with ik_solver.py's own convention -- that mismatch
# drove hip_fe into its hardstop on every joint-space sweep, and got "fixed"
# by flipping motor_dir instead of fixing the stale constant. Deriving it
# here, from data this file already owns, makes that whole class of drift
# impossible.
STANDING_POSE_DEGS = [sum(SAFE_RANGE_DEG_BY_JOINT_TYPE[jt]) / 2.0 for jt in JOINT_TYPES]


def _standing_foot_xyz():
    """Forward kinematics for STANDING_POSE_DEGS -- the (x, y, z) foot
    position (mm, relative to the hip, LEFT-leg sign convention; mirror y
    for right-side legs the same way every gait node already does) that
    those joint angles put the foot at.

    This is the inverse of ik_solver.QBiKinematics.solve_leg_ik, computed
    INLINE here rather than by importing ik_solver.py -- ik_solver.py
    imports ITS geometry constants FROM this file, so importing it back
    would be a real circular import (which direction "wins" would depend on
    which module happens to get imported first elsewhere in the codebase --
    exactly the kind of fragile-by-accident behavior this file exists to
    avoid). dev_test_scripts/test_ik_math.py's test_standing_pose_round_trips
    cross-checks this formula against the real IK, so any drift between the
    two fails loudly instead of silently.
    """
    t1, t2, t3 = (math.radians(d) for d in STANDING_POSE_DEGS)
    x = THIGH_MM * math.sin(t2) + SHIN_MM * math.sin(t2 - t3)
    z_eff = -(THIGH_MM * math.cos(t2) + SHIN_MM * math.cos(t2 - t3))
    y0 = -HIP_LINK_MM  # left-leg convention
    y = y0 * math.cos(t1) - z_eff * math.sin(t1)
    z = y0 * math.sin(t1) + z_eff * math.cos(t1)
    return (x, y, z)


STANDING_FOOT_XYZ = _standing_foot_xyz()
