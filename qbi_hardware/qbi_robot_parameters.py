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

# Servo bus transport.
#
# The robot now talks to the servos through the custom PCB, over the Pi's own
# UART on GPIO14/15 -- NOT the old USB-serial adapter. An SN74AHCT126 buffer
# level-shifts 3.3V -> 5V, and its output-enable is on GPIO4, so software owns
# the half-duplex turnaround (see Feetech/bus_direction.py).
#
# The USB adapter still works: pass --port /dev/ttyUSB0 and the transport is
# auto-detected from the device name, no other flags needed.
#
# NOTE: /dev/ttyAMA0 is the Pi's primary header UART. It ships as a Linux
# serial console, which will fight the servos for the wire. Both the getty and
# the kernel console have to be off:
#     sudo systemctl disable --now serial-getty@ttyAMA0.service
#     remove `console=serial0,115200` from /boot/firmware/cmdline.txt
#
# CURRENT STATE (2026-08-14): back on the USB adapter. The PCB's UART RX path
# is blocked by the divider level problem (see CLAUDE.md known issues) until
# the resistor rework lands; over USB all 12 servos ping at 100%. To go back
# to the PCB after the rework, set this to "/dev/ttyAMA0" -- transport
# selection is automatic from the device name.
SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE = 1_000_000

# Direction pin for the half-duplex buffer: HIGH = Pi drives the bus,
# LOW = high-Z so a servo can reply. GPIO4 sits on gpiochip4 ("pinctrl-rp1",
# the RP1 header controller) on a Pi 5 -- verified with lgpio on this robot,
# NOT the gpiochip0 you'd get on a Pi 4.
BUS_DIRECTION_GPIO = 4
BUS_DIRECTION_CHIP = 4

# Extra microseconds to hold the bus after the kernel says our bytes are out.
# Some drivers report the FIFO empty while the shift register is still
# clocking the last stop bit, and releasing then truncates our own packet.
# 0 until measurement says otherwise -- tune with
# dev_test_scripts/test_uart_bus.py, which sweeps this against ping success.
BUS_TX_TAIL_US = 0.0

# Servo Return_Delay_Time (control table register 7), in the servo's own
# units of 2us: how long a servo waits before answering. Raising it is what
# makes a SOFTWARE half-duplex turnaround feasible -- it buys Python time to
# release the bus before the reply starts. 250 -> ~500us.
# Applied by dev_test_scripts/test_uart_bus.py --set-return-delay.
BUS_RETURN_DELAY = 250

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
BODY_LENGTH_MM = 185.0
BODY_WIDTH_MM = 73.0
HIP_LINK_MM = 42.0
THIGH_MM = 90.0
SHIN_MM = 101.7

# BODY_LENGTH_MM / BODY_WIDTH_MM are measured HIP_AA AXIS TO HIP_AA AXIS --
# front axis to rear axis, and left axis to right axis. Not chassis edges,
# and not foot spacing: feet move with leg pose, so they are not a fixed
# geometric fact, whereas the four hip_aa axes are. Everything in
# ik_solver.py is expressed relative to the hip joint, which IS that axis.

# Centre of mass in the body frame, measured in CAD at the standing pose:
# +x forward, +y left, origin at the centre of the hip_aa rectangle.
#
# Measured two independent ways, which agree: 110.5mm behind the FRONT
# hip_aa axis (= 92.5 - 110.5 = -18.0 from centre), and 18mm behind body
# centre directly. That agreement also confirms BODY_LENGTH_MM = 185.
#
# This is what sets GaitEngine.stance_x_offset_mm: planting the feet the
# same distance behind the hips centres the support polygon ON the CoM, so
# all four legs get equal margin instead of the front pair being starved.
# Re-measure after moving the battery, Pi, or camera -- those are the heavy
# parts and they dominate this number.
COM_OFFSET_MM = (-18.0, 0.0)

SERVO_IDS = [11, 12, 13, 21, 22, 23, 31, 32, 33, 41, 42, 43]
JOINT_NAMES = [
    "fl_hip_aa", "fl_hip_fe", "fl_knee",
    "fr_hip_aa", "fr_hip_fe", "fr_knee",
    "rl_hip_aa", "rl_hip_fe", "rl_knee",
    "rr_hip_aa", "rr_hip_fe", "rr_knee",
]
JOINT_TYPES = ["hip_aa", "hip_fe", "knee"]

# Solved by qbi_factory_setup/QBi_homing_procedure.py on this robot.
#
# MOTOR_DIRS is the SINGLE place a joint's direction is decided. That is only
# true because the servos themselves are polarity-uniform: all 12 read
# Phase=12 (register 18), and in fact every one of their 31 EEPROM registers
# is identical -- verified 2026-08-14 with
# dev_test_scripts/audit_servo_eeprom.py. Re-run that audit after swapping a
# servo, or after any tinkering with EEPROM: a servo whose Phase disagrees
# moves direction into a second, invisible place, and a homing run will
# silently fold the difference into CALIB_OFFSETS instead of failing.
CALIB_OFFSETS = [-4.64, 8.88, -86.26, -4.85, 6.42, 82.4, 7.75, 2.55, -97.51, 3.98, -1.54, 95.8]
MOTOR_DIRS = [1, 1, -1, 1, -1, 1, 1, 1, -1, 1, -1, 1]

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
