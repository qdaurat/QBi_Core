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
"""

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
THIGH_MM = 80.0
SHIN_MM = 106.0

SERVO_IDS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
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
CALIB_OFFSETS = [-0.06, 42.1, -87.19, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
MOTOR_DIRS = [1, 1, -1, 1, 1, -1, 1, -1, 1, -1, 1, -1]

# Safe logical-degree range PER JOINT TYPE, not per-servo -- calibration
# already normalizes every servo of a given type to the same logical
# convention (ik_solver.py's own theta output), so one range per type
# applies across all 4 legs. These are UNMEASURED PLACEHOLDERS, wide enough
# to not clip any of the bench-test ranges already exercised this session
# (joint-space +/-20deg sweep around standing [0,45,-90], and the accuracy
# square test's real IK output). QBi_homing_procedure.py's hardstop
# discovery is meant to replace one side of each range with a real,
# measured value (with a safety margin) -- the other side stays a
# judgment-call placeholder until a second hardstop is identified.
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
