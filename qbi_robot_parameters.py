"""Tunable parameters for the QBi robot: servo bus config, per-joint
calibration (offset/direction), and safe range-of-motion limits.

The servo driver and the qbi_dev_tests bench scripts both
import from here, so there is exactly one place calibration values live.
Previously the driver and each bench script kept their own
own copy of the FL leg's values, which silently drifted out of sync (one
had motor_dir=-1 for fl_hip_fe, the other +1, with nothing to catch it).

CALIB_OFFSETS / MOTOR_DIRS / SAFE_RANGE_DEG_BY_JOINT_TYPE are meant to be
(re)written by qbi_factory_setup/qbi_homing_procedure.py after a fresh
build or a servo/horn swap, then hand-tuned afterward as needed. This is a
config file you're expected to edit directly, not a derived artifact.

DATA ONLY -- no functions, no classes, no imports. Every name here is a
value you can read or edit without running anything, which is what makes it
safe for anything in the repo to import. Behaviour that reads these values
lives with the code that uses it: the index -> safe-range lookup, for one,
is qbi_hardware/servo_driver.py's safe_range_deg().
"""

"""FEETECH:"""

# Servo bus transport.
#
# The robot now talks to the servos through the custom PCB, over the Pi's own
# UART on GPIO14/15 -- NOT the old USB-serial adapter. An SN74AHCT126 buffer
# level-shifts 3.3V -> 5V, and its output-enable is on GPIO4, so software owns
# the half-duplex turnaround (see qbi_hardware/feetech/bus_direction.py).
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

#0 is the fastest one servo can move. The range of values can be found in table.py.
SERVO_SPEED = 0

SERVO_IDS = [11, 12, 13, 21, 22, 23, 31, 32, 33, 41, 42, 43]
JOINT_NAMES = [
    "fl_hip_aa", "fl_hip_fe", "fl_knee",
    "fr_hip_aa", "fr_hip_fe", "fr_knee",
    "rl_hip_aa", "rl_hip_fe", "rl_knee",
    "rr_hip_aa", "rr_hip_fe", "rr_knee",
]
JOINT_TYPES = ["hip_aa", "hip_fe", "knee"]

# Solved by qbi_factory_setup/qbi_homing_procedure.py on this robot.
#
# MOTOR_DIRS is the SINGLE place a joint's direction is decided. That is only
# true because the servos themselves are polarity-uniform: all 12 read
# Phase=12 (register 18), and in fact every one of their 31 EEPROM registers
# is identical -- verified 2026-08-14 with a since-deleted
# audit_servo_eeprom.py (rewrite it into qbi_dev_tests/ if you need to
# re-check). Re-audit after swapping a servo, or after any tinkering with
# EEPROM: a servo whose Phase disagrees moves direction into a second,
# invisible place, and a homing run will silently fold the difference into
# CALIB_OFFSETS instead of failing.
CALIB_OFFSETS = [-4.64, 8.88, -86.26, -4.85, 6.42, 82.4, 7.75, 2.55, -97.51, 3.98, -1.54, 95.8]
MOTOR_DIRS = [-1, -1, -1, -1, 1, 1, -1, -1, -1, -1, 1, 1]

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
# qbi_dev_tests/test_uart_bus.py, which sweeps this against ping success.
BUS_TX_TAIL_US = 0.0

# Servo Return_Delay_Time (control table register 7), in the servo's own
# units of 2us: how long a servo waits before answering. Raising it is what
# makes a SOFTWARE half-duplex turnaround feasible -- it buys Python time to
# release the bus before the reply starts. 250 -> ~500us.
# Applied by qbi_dev_tests/test_uart_bus.py --set-return-delay.
BUS_RETURN_DELAY = 250

# Servo-internal registers this robot runs with DEVIATED FROM FACTORY, and
# the factory value each came from. Recorded here because it is the one bit
# of tuning that lives in the servos' own EEPROM rather than in this repo --
# swap a servo and the replacement arrives at the factory value, making the
# robot silently non-uniform. qbi_dev_tests/test_servo_registers.py checks
# the robot against this table; re-run it after any servo swap.
#
# Confirmed EEPROM-backed: both survive a full power cycle (2026-08-20).
#
# WHY THESE VALUES. A commanded straight-line foot lift bowed off its path
# because the joints could not track the commanded profile, and the binding
# limit was ACCELERATION:
#   Maximum_Acceleration is a CEILING on the SRAM Acceleration register (41).
#     At the factory 50, Acceleration=0 with Acceleration_Multiplier=1
#     already sat at the ceiling, so writing 60 or 150 to reg 41 produced
#     byte-identical motion and no amount of sweeping it helped. Raising the
#     ceiling is the only lever. Measured settle time for a 9.6deg hip_fe
#     move: 50 -> 260ms, 120 -> 188ms, 180 -> 161ms, 250 -> 143ms, while
#     overshoot went 0.0% -> 0.6% -> 1.5% -> 2.4%. 120 is the chosen
#     compromise: 1.4x the factory acceleration with overshoot still
#     essentially nil. Past ~180 the delivered acceleration also starts to
#     flatten against a torque ceiling, so the register buys less than it
#     promises.
#   Maximum_Velocity_Limit was raised and it changed NOTHING measurable
#     (68 -> 150 moved settle time by less than one sample period). These
#     moves are acceleration-limited end to end and never reach a cruise
#     velocity, so velocity was never the constraint. 80 is a harmless
#     resting place, not a tuned value.
#
# P/D/I are still factory (32/32/0). They were tuned for the factory
# acceleration, so raising it further is what makes overshoot grow -- D is
# the lever if it ever passes a few percent.
SERVO_TUNED_REGISTERS = {
    # register: (wanted, factory default)
    "Maximum_Acceleration": (120, 50),
    "Maximum_Velocity_Limit": (80, 68),
}


"""MECHANICAL:"""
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
COM_OFFSET_MM = (40.0, 0.0)



# Safe logical-degree range PER JOINT TYPE, not per-servo -- calibration
# already normalizes every servo of a given type to the same logical
# convention (ik_solver.py's own theta output), so one range per type
# applies across all 4 legs.
#
# These are in IK-LOGICAL degrees (ik_solver.py's convention), NOT physical
# "0..180 fold" degrees. That convention is REP-103 right-handed and every
# theta is a right-hand-rule rotation about a FIXED body axis -- see
# QBiKinematics's class docstring, which is the source of truth for the
# signs below:
#   - hip_fe: rotation about +y, 0 = leg fully straight, BACKWARD swing
#     POSITIVE. Mechanical hardstop measured 90deg back from the zero pose.
#     Lower bound 0 is a judgment call -- real IK output for standing and
#     walking stays positive at bench heights, so forward-of-vertical isn't
#     needed yet.
#   - knee: rotation about +y relative to the thigh. 0 = fully straight, and
#     because the leg is built knees-back the shin only ever folds FORWARD,
#     so theta3 is structurally <= 0, reaching -180 at the full-fold
#     hardstop.
#   - hip_aa: rotation about +x. Hardstop measured 30deg to the wide-stance
#     side, which is +30 on the LEFT legs and -30 on the RIGHT ones -- hence
#     the symmetric range, which covers both. NOTE it sits exactly AT the
#     hardstop (no margin yet) -- consider 25 after re-verifying on hardware.
#
# hip_fe's range flipped sign (was -90..0) when the IK moved to the
# right-handed convention; MOTOR_DIRS flipped with it, so the physical
# limits are unchanged.
SAFE_RANGE_DEG_BY_JOINT_TYPE = {
    "hip_aa": (-30.0, 30.0),
    "hip_fe": (0.0, 90.0),
    "knee": (-180.0, 0.0),
}

# Looking for joint_type() / safe_range_deg(), the index -> joint-type and
# index -> (lo, hi) lookups? They are in qbi_hardware/servo_driver.py.
# This file is DATA ONLY, by design -- every name in it is a parameter you
# can read or edit without running anything. Keep it that way: behaviour
# belongs with the code that uses it.




"""GAIT PARAMETERS:"""

# Leg indexing, used by EVERYTHING: gait engine, IK callers, homing, bench
# scripts. 0=FL, 1=FR, 2=RL, 3=RR, and that order is the same one
# JOINT_NAMES above is laid out in, so leg*3 + joint indexes straight into
# the 12-element joint lists.
FL, FR, RL, RR = 0, 1, 2, 3
LEG_NAMES = ("FL", "FR", "RL", "RR")
LEFT_LEGS = (FL, RL)
FRONT_LEGS = (FL, FR)

# Walk only. Trot and bound are gone: with two feet down (trot) or one pair
# then the other (bound) neither can be statically stable, and static
# stability is the entire point of this robot -- a fall does real damage and
# there is no controller-side recovery for one.
#
# Swing order FL -> RR -> FR -> RL, the sequence dogs walk in, evenly spaced
# a quarter cycle apart. ONE foot swings at a time, three always planted.
#
# Diagonal pairs (0.00, 0.50, 0.50, 0.00) lift two feet at once -- and
# because those two are diagonal, the two still down define a LINE, not a
# polygon. Zero support area: nothing to balance on, so the robot tips about
# that diagonal every swing and the planted feet skid as the body pivots.
# No duty value fixes it; the phase pattern is what has to change.
#
# This order also makes the lateral body shift cheap: the sides come out
# LEFT, RIGHT, RIGHT, LEFT, so the body only changes sides TWICE per cycle,
# and both changes land inside an all-four-down gap.
SWING_ORDER = ("FL", "RR", "FR", "RL")

# Fraction of the cycle a foot spends on the ground. Coupled to SWING_ORDER:
# the swing lasts (1 - duty) and the phase groups sit 0.25 apart, so duty
# must be >= 0.75 or swings overlap and two feet lift at once.
# gait_engine.py re-checks this at import, because the other way to discover
# it is by dropping the robot.
WALK_DUTY = 0.8

# Cycle frequency, Hz. Chosen from how hard the sideways move has to be, not
# from how fast we would like to walk: the body translates 2 x
# BODY_SHIFT_Y_MM inside ONE all-four-down gap, and that gap is
# (1 - 4*(1-duty))/4 of a cycle. Lower frequency = longer gap = gentler.
#
# It also sets how fast the swing joints must slew. At 0.5Hz with duty 0.80
# the swing lasts 400ms; the knee travels ~43deg in that window, which is
# well inside an STS3215's rate. Raising this (or raising WALK_DUTY, which
# SHORTENS the swing) pushes the knee toward its speed limit, and a knee
# that cannot keep up with hip_fe bends the commanded straight-line foot
# lift into a visible loop.
WALK_FREQ = 0.35

# -- stance geometry (mm) --------------------------------------------------

# Body height, hip axis to ground.
STAND_HEIGHT_MM = 150.0
SIT_HEIGHT_MM = 70.0

# How far outboard each foot plants. Defaults to the hip link's own length,
# which is the stance where hip_aa sits at exactly 0.
STANCE_WIDTH_MM = HIP_LINK_MM

# How far BEHIND its hip_aa axis each foot plants (+x is forward, so this is
# normally negative).
#
# A quadruped's support triangle is bounded by a body diagonal, and both
# diagonals cross at the polygon's centre -- so a CoM sitting anywhere other
# than that centre starves two of the four legs. QBi's CoM is 18mm behind
# the hip rectangle's centre, which is exactly why the FRONT legs were the
# ones that tipped. Planting the feet the same distance back moves the
# polygon onto the CoM and evens all four legs out, so this tracks
# COM_OFFSET_MM by default rather than being tuned independently.
#
# This is an ABSOLUTE foot position in the IK's hip frame, not an adjustment
# relative to any other pose: solve_leg_ik(x=-18, ...) puts the foot 18.00mm
# behind the hip_aa axis.
STANCE_X_OFFSET_MM = COM_OFFSET_MM[0]

# Peak sideways body shift. The body leans AWAY from whichever foot is about
# to lift, which is what buys a real stability margin: even with the polygon
# centred, a centred CoM sits exactly ON every support triangle's boundary,
# so standing still is only marginally stable and SOME motion is mandatory.
#
# 16mm measures +10.3mm of margin on the worst leg (front legs get +14.1,
# rear +10.3 -- the gap is the 3mm between the stance setback and the CoM),
# and costs only ~6deg of hip_aa against a +-30deg limit. 0 disables it.
BODY_SHIFT_Y_MM = 15.0

# -- locomotion authority (mm) ---------------------------------------------

# Full-stick stride length, turn differential, and swing arc height. Forward
# speed is MAX_STRIDE_MM * WALK_FREQ, so 55mm at 0.5Hz is ~27mm/s -- slow on
# purpose: this is a statically stable crawl that stops to shift its weight.
#
# MAX_STEP_HEIGHT_MM is the other half of the swing-rate budget described at
# WALK_FREQ: a taller arc means more knee travel in the same swing window.
MAX_STRIDE_MM = 40.0
MAX_TURN_MM = 30.0
MAX_STEP_HEIGHT_MM = 20.0


# -- control loop and coordinated motion -----------------------------------

# The rate the whole input -> gait -> IK -> bus loop runs at.
CONTROL_HZ = 50.0
CONTROL_DT = 1.0 / CONTROL_HZ

# Fraction of one control tick each joint is given to finish its move when
# ServoDriver.command(sync_time=...) is coordinating them.
#
# WHY COORDINATION IS NEEDED AT ALL. Goal_Velocity is an ABSOLUTE rate, not a
# fraction of the move, so one shared value makes every joint turn at the
# same deg/s -- and a joint with more travel simply finishes later. Measured
# on this robot with a commanded straight 25mm foot lift: hip_fe (9.2deg)
# finished 130ms before the knee (21.8deg), and for that whole window the
# thigh sat parked at its target while the shin was still swinging. The foot
# bowed 8.6mm backwards, then came forward again as the knee caught up --
# the "circular" foot path, and the reason the robot crept forward with zero
# commanded stride. Sizing each servo's velocity to its own travel measured
# 0.0mm of bow in simulation and cut the finish-time gap from ~120ms to
# ~40ms on hardware.
#
# This is ordinary joint-space linear interpolation, the same time-scaling
# any CNC or industrial arm does for a coordinated move.
#
# Below 1.0 so joints arrive EARLY and hold, rather than racing a deadline
# with no margin -- a tick that runs long would otherwise leave them short.
SYNC_MOVE_FRACTION = 0.8
