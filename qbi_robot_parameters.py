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
# The robot talks to the servos through the QBi_PHAT V0 board, over the Pi's
# own UART on GPIO14/15 (`dtoverlay=uart0-pi5`, no ",ctsrts"). The bus is 5 V
# (R25 pull-up); NXU0101 translators U8 (TX, output-enable on BUS_DIR =
# GPIO17) and U9 (RX, always on) level-shift to the Pi's 3.3 V, so software
# owns the half-duplex turnaround (see qbi_hardware/feetech/bus_direction.py).
#
# The USB adapter still works: pass --port /dev/ttyUSB0 and the transport is
# auto-detected from the device name, no other flags needed.
#
# NOTE: /dev/ttyAMA0 must not carry a Linux serial console, which would fight
# the servos for the wire. On this robot both are already off (2026-12-05):
#     sudo systemctl disable --now serial-getty@ttyAMA0.service
#     `console=serial0,115200` removed from /boot/firmware/cmdline.txt
#
# STATE (2026-12-05): the PHAT's servo path passed the bring-up guide's static
# test E4 (TP5 5.1 V / 0.02 V / 5.1 V, GPIO15 reads it back). Servo scan over
# the PHAT (guide F1) not yet run.
SERIAL_PORT = "/dev/ttyAMA0"
BAUD_RATE = 250_000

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
CALIB_OFFSETS = [8.44, 102.13, -91.14, 8.17, -81.91, 9.32, 23.2, 91.67, -89.03, -1.85, -102.22, 5.19]
MOTOR_DIRS = [-1, -1, -1, -1, 1, 1, 1, -1, -1, 1, 1, 1]

# Direction pin for the half-duplex buffer: HIGH = Pi drives the bus,
# LOW = high-Z so a servo can reply. GPIO17 (J1 pin 11, BUS_DIR on QBi_PHAT V0;
# V1 used GPIO4, which the PHAT doesn't connect). Header GPIOs sit on gpiochip4
# ("pinctrl-rp1", the RP1 header controller) on a Pi 5 -- verified with lgpio on
# this robot, NOT the gpiochip0 you'd get on a Pi 4.
BUS_DIRECTION_GPIO = 17
BUS_DIRECTION_CHIP = 4

# Extra microseconds to hold the bus after the kernel says our bytes are out.
# Some drivers report the FIFO empty while the shift register is still
# clocking the last stop bit, and releasing then truncates our own packet.
# 0 until measurement says otherwise -- tune with
# qbi_dev_tests/test_uart_bus.py, which sweeps this against ping success.
BUS_TX_TAIL_US = 0.0

# How long a bus read may block waiting for a reply, seconds.
#
# THIS BOUNDS THE CONTROL LOOP, not just the read. ServoDriver.poll_one()
# does one read per 50Hz tick, so a timeout longer than the 20ms tick turns
# every FAILED read into an overrun. It used to be 0.05 -- 70x the expected
# reply and 2.5x the whole tick -- and during PCB bring-up, when reads were
# corrupt, that dropped the measured loop rate from 51Hz to 20Hz. The gait
# ran at a third speed and looked like a gait problem.
#
# The real budget at 1Mbaud: Return_Delay is ~500us and read_state's 21-byte
# reply is ~210us, so 710us. 5ms is 7x that, and still leaves room for the
# USB adapter's frame latency, which is milliseconds rather than
# microseconds. Anything approaching CONTROL_DT (20ms) is a bug.
BUS_READ_TIMEOUT_S = 0.005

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
BODY_WIDTH_MM = 100.2
HIP_LINK_MM = 42.9
THIGH_MM = 90.0
SHIN_MM = 105

# The knee's angle, in the IK's terms, when the shin LOOKS straight (in
# line with the thigh, at its open stop -- the calibration's MIDDLE). The
# IK's knee 0 means the line knee axis -> ball continues the thigh, and on
# this bent shin those differ: measured on the robot 2026-12-11, the knee
# read ~33 deg more bent than it was (commanding a 100 mm stand gave 140,
# the 170 stand gave a near-straight leg, and RL held in the CAD stand pose
# read -92 against the CAD's -59).
#
# LIVE: applied on top of CALIB_OFFSETS wherever a knee angle is converted
# to or from servo steps (ServoDriver, the jog screen / poser, the
# calibration tools), so changing this number alone moves every knee -- no
# recalibration. The calibration records note the value their stops were
# measured with and are shifted by any change.
KNEE_STRAIGHT_DEG = 30.0

# Where the hip_fe pivot sits fore/aft of the hip_aa axis, per leg (FL, FR,
# RL, RR), mm, +x forward. From the CAD (2026-12-11): the two midplanes are
# 20mm apart and hip_fe is toward the TAIL, so -20. The IK's foot targets
# are relative to the hip_aa axis (HIP_ORIGINS_MM); the leg triangle starts
# here. The same on all four legs (confirmed 2026-12-11).
HIP_FE_X_OFFSET_MM = (-20.0, -20.0, -20.0, -20.0)
# HIP_FE_X_OFFSET_MM = (-15.0, -15.0, -15.0, -15.0)

# BODY_LENGTH_MM / BODY_WIDTH_MM are measured HIP_AA AXIS TO HIP_AA AXIS --
# front axis to rear axis, and left axis to right axis. Not chassis edges,
# and not foot spacing: feet move with leg pose, so they are not a fixed
# geometric fact, whereas the four hip_aa axes are. Everything in
# ik_solver.py is expressed relative to the hip joint, which IS that axis.

# Where each leg's hip_aa axis sits in the BODY frame (mm), indexed
# FL, FR, RL, RR. Origin is the centre of the hip_aa rectangle, axes are the
# same REP-103 ones the IK uses: +x forward, +y left, +z up.
#
# This is the bridge between the IK's per-leg hip frames and one whole-body
# frame, and it is what makes a body POSE possible at all: tilting the
# chassis while the feet stay planted needs every foot expressed in a single
# shared frame, rotated there, and handed back to its own leg. See
# gait_engine.body_pose_targets().
HIP_ORIGINS_MM = (
    (+BODY_LENGTH_MM / 2, +BODY_WIDTH_MM / 2, 0.0),   # FL
    (+BODY_LENGTH_MM / 2, -BODY_WIDTH_MM / 2, 0.0),   # FR
    (-BODY_LENGTH_MM / 2, +BODY_WIDTH_MM / 2, 0.0),   # RL
    (-BODY_LENGTH_MM / 2, -BODY_WIDTH_MM / 2, 0.0),   # RR
)

# Centre of mass in the body frame: +x forward, +y left, origin at the
# centre of the hip_aa rectangle.
#
# This is what sets GaitEngine.stance_x_offset_mm: planting the feet the
# same distance from the hips centres the support polygon ON the CoM, so
# all four legs get equal margin instead of one pair being starved.
#
# THE x TERM IS HAND-TUNED ON HARDWARE, not measured. It has been walked up
# 40 -> 55 by how the robot actually behaves, and it is NOT what either
# earlier measurement said:
#   - CAD, standing pose:  -18.0  (110.5mm behind the front hip_aa axis)
#   - two kitchen scales:   -3.2  ((830/1725.1)*170 - 85, the procedure in
#                                  qbi_dev_tests/test_controller_stability_probe.py)
# Both of those predate the current build. Treat +55 as the working value
# and the two above as history -- but if you are chasing a fore/aft tipping
# problem, re-run the scales first, because a hand-tuned number that has
# drifted 58mm from its last measurement is a prime suspect.
#
# IT IS NOT FREE. Every mm here is spent out of hip_fe's range: the feet
# plant 55mm forward of the hips, so the thigh already stands 20.6deg
# swung back, and that is what collapsed the body-pose envelope from
# (12, 8, 12) to (8, 3, 8). See MAX_BODY_PITCH_DEG.
#
# Re-measure after moving the battery, Pi, or camera -- those are the heavy
# parts and they dominate this number. The y and z terms are unused: y is
# assumed 0 by symmetry, and nothing reads z.
COM_OFFSET_MM = (0.0, 0.0, 0.0)   # feet under hip_aa: x = +-BODY_LENGTH_MM/2 (2026-12-11)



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
#
# 0.85 rather than the minimum 0.80 because duty is what sizes the
# all-four-down gap the sideways body shift has to fit inside, and that gap
# is (1 - 4*(1-duty))/4 of a cycle -- so it grows FAST: 0.05 of a cycle at
# duty 0.80, 0.10 at 0.85, twice the room for a 0.05 change. At 0.80 the
# shift gets clamped to a fraction of what is asked for (see
# BODY_SHIFT_MAX_ACC_MM_S2), and a clamped shift is a stability margin you
# are not getting.
#
# The cost is a SHORTER swing, (1 - duty) of the cycle, which is what the
# knee's slew rate is sized against -- see WALK_FREQ.
WALK_DUTY = 0.85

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
#
# 0.35 is where BOTH constraints are satisfied at once. Swept through the
# gait engine and the IK, at WALK_DUTY 0.85 and BODY_SHIFT_Y_MM 15:
#
#   duty  freq  granted shift   margin   knee p90    speed
#   0.80  1.00       0.42mm     0.32mm   2942deg/s2  35.0mm/s   <- what we had
#   0.80  0.50       4.43mm     3.38mm    743deg/s2  17.5mm/s
#   0.85  0.50      15.00mm    11.44mm   1443deg/s2  17.5mm/s
#   0.85  0.35      15.00mm    11.44mm    663deg/s2  12.2mm/s   <- here
#
# "margin" is the worst-leg static stability margin; "knee p90" is the
# angular acceleration the gait demands of the knee away from the
# liftoff/touchdown transition, against a usable servo ceiling of roughly
# 1000deg/s2. At 1.0Hz BOTH were failing: the shift was clamped to 3% of
# what it asked for AND the knee was commanded ~3x what it can deliver.
#
# This is slow -- 12mm/s. It is the honest speed of a statically stable
# crawl on these servos. The lever that buys speed back is fixing the
# velocity STEP in gait_engine._stroke() (the foot's horizontal velocity
# jumps at liftoff and touchdown, spiking the knee demand to 5400-15600
# deg/s2 four times a cycle); do that before raising this.
WALK_FREQ = 0.35

# -- gait selection --------------------------------------------------------

# Which schedule the engine runs. Changing this changes WHICH FEET LIFT
# TOGETHER, which is a completely different stability regime -- it is not a
# tuning knob.
#
#   "walk"  4-beat crawl. ONE foot up at a time, three always planted, so
#           there is a real support TRIANGLE at every instant. Statically
#           stable: stop the clock anywhere and the robot stands. Phase
#           offsets are DERIVED from SWING_ORDER, and duty must be >= 0.75
#           or swings overlap and a second foot lifts.
#
#   "trot"  Diagonal pairs (FL+RR, then FR+RL). NOT statically stable: the
#           two planted feet define a LINE through the centre of mass, so
#           the support area is zero and the robot is always tipping about
#           that line, caught by the next footfall. Real trotters get away
#           with it by being fast -- the tip has no time to develop.
#
#           QBi is not fast. The inverted-pendulum time constant at a 150mm
#           CoM height is ~124ms, and a half cycle at 1Hz is 500ms, so the
#           tip has ~4 time constants to grow. EXPECT ROCKING. Hold the
#           robot or use a stand.
#
#           What it buys: the swing gets (1-duty) of the cycle, so 50%
#           instead of the crawl's 20%. Acceleration goes as 1/T^2, so the
#           demand on the knee drops to ~16% for the same speed. That is
#           why it is worth trying while the joints are acceleration-bound.
#
#           It was tried, and the rocking is exactly as described above --
#           back on "walk". Note gait_engine reads WALK_FREQ regardless of
#           which gait is selected, so a trot inherits the crawl's cycle
#           rate unless you change it deliberately.
GAIT = "trot"   # default since 2026-12-11 (diagonal pairs, 1 Hz); --gait walk for the crawl

# Diagonal pairs, half a cycle apart, indexed FL, FR, RL, RR.
# Do NOT try to reach this by setting WALK_DUTY to 0.5 and leaving the crawl
# phases alone: those offsets sit a quarter cycle apart, so at duty 0.5 the
# lifting pairs come out LATERAL half the time (both left legs, then both
# right). That is a PACE, and it rocks the robot side to side far worse than
# a trot does. The phases are what make a trot, not the duty.
TROT_PHASES = (0.0, 0.5, 0.5, 0.0)
# Fraction of the cycle each foot is ON the ground. 0.60 = each foot 40% in
# the air; the pairs are half a cycle apart, so after each pair lands all
# four feet are down for (duty - 0.5) = 10% of the cycle, twice per cycle.
# 0.55 -> 45% in the air and 5% all-down. Must stay >= 0.5 (below that the
# pairs' swings overlap and only one foot is down).
TROT_DUTY = 0.50

# Trot cycle rate, Hz (one full cycle = both pairs stepped once). Separate
# from WALK_FREQ: the crawl stays at its own rate.
TROT_FREQ = 1.0

# Feet that must stay on the ground, per gait. This is the invariant each
# schedule exists to provide, and gait_engine checks the ACTIVE gait against
# it at import -- because the other way to discover a violation is by
# dropping the robot. 3 is a triangle; 2 is a line and only a trot may.
GAIT_MIN_FEET_DOWN = {"walk": 3, "trot": 2}

# -- stance geometry (mm) --------------------------------------------------

# Body height, hip axis to ground.
STAND_HEIGHT_MM = 170.0   # hip axis to ground; was 140 (2026-12-11, from the CAD stand pose)
SIT_HEIGHT_MM = 70.0

# How far outboard each foot plants. Defaults to the hip link's own length,
# which is the stance where hip_aa sits at exactly 0.
STANCE_WIDTH_MM = HIP_LINK_MM

# How far FORWARD of its hip_aa axis each foot plants. +x is forward, so the
# sign follows COM_OFFSET_MM's -- currently +55, i.e. forward. (It was
# negative back when the CoM was believed to sit behind body centre; the
# arithmetic never cared which way, only the prose did.)
#
# A quadruped's support triangle is bounded by a body diagonal, and both
# diagonals cross at the polygon's centre -- so a CoM sitting anywhere other
# than that centre starves two of the four legs. Planting every foot the
# same distance off its hip translates the whole polygon onto the CoM and
# evens all four legs out, so this tracks COM_OFFSET_MM by default rather
# than being tuned independently. Decouple the two and the robot walks with
# its weight off the middle of its own footprint.
#
# Centring the polygon is necessary but NOT sufficient: with the CoM at the
# polygon's centre it sits exactly ON every support triangle's boundary, so
# the margin is 0.00mm until BODY_SHIFT_Y_MM leans the body off-centre
# before each lift. See that parameter.
#
# This is an ABSOLUTE foot position in the IK's hip frame, not an adjustment
# relative to any other pose: solve_leg_ik(x=55, ...) puts the foot 55.00mm
# forward of the hip_aa axis.
STANCE_X_OFFSET_MM = COM_OFFSET_MM[0]

# Peak sideways body shift. The body leans AWAY from whichever foot is about
# to lift, which is what buys a real stability margin: even with the polygon
# centred, a centred CoM sits exactly ON every support triangle's boundary,
# so standing still is only marginally stable and SOME motion is mandatory.
#
# 16mm measures +10.3mm of margin on the worst leg (front legs get +14.1,
# rear +10.3 -- the gap is the 3mm between the stance setback and the CoM),
# and costs only ~6deg of hip_aa against a +-30deg limit. 0 disables it.
#
# READ THE PARAGRAPH ABOVE BEFORE SETTING THIS TO 0. "Only marginally
# stable" is not hedging: with the polygon centred on the CoM the margin at
# zero shift is EXACTLY 0.00mm, and that is geometry, not tuning. The
# support triangle's long edge IS a diagonal of the footprint rectangle,
# both diagonals cross at the rectangle's centre, and the CoM is at that
# centre by construction (STANCE_X_OFFSET_MM tracks COM_OFFSET_MM). So the
# CoM sits precisely ON the boundary of every one of the four support
# triangles. Nothing else in the robot supplies a margin -- there is no
# balance controller, no IMU feedback, no fall detection. This parameter is
# the entire stability budget.
#
# Measured slope on the current geometry: 0.762mm of worst-leg margin per
# mm of shift, so 15mm -> 11.4mm. It keeps paying up to ~44mm (34mm of
# margin), past which the footprint's SIDE edge starts binding instead of
# the diagonal. Raising it is the first thing to try if the robot still
# rocks -- before anything mechanical.
#
# It is also COUPLED: the engine clamps the amplitude to whatever fits in
# one all-four-down gap, so this number is a request, not a guarantee. See
# BODY_SHIFT_MAX_ACC_MM_S2, and check GaitEngine.body_shift_limited_by
# reads None rather than "acc".
BODY_SHIFT_Y_MM = 0.0     # OFF for now (2026-12-11); was 15. --body-shift-y-mm 15 turns it on

# How violently the body is allowed to make that sideways move.
#
# The whole side-to-side swap (2 x BODY_SHIFT_Y_MM) has to fit inside ONE
# all-four-down gap, and that gap is short: at WALK_DUTY 0.8 it is 0.05 of a
# cycle, which at WALK_FREQ 0.35 is 143ms. Cramming 30mm into that came out
# at 394mm/s and 1.4g -- enough to make the planted feet skid and to shake
# the robot at exactly the moment the shift exists to steady it.
#
# GaitEngine treats these as hard limits and reduces the shift's AMPLITUDE
# until the move fits inside both. It never spends longer than the gap,
# because moving the body while a foot is already up is the failure the gap
# exists to prevent. So the real trade is:
#
#     amplitude  x  gentleness  x  gait speed  --  pick two.
#
# Lower these and the shift gets smoother but smaller (less stability
# margin). To keep the amplitude AND the gentleness, give the move more
# time: raise WALK_DUTY (0.85 doubles the gap) or lower WALK_FREQ.
# GaitEngine.body_shift_limited_by says which limit is biting, and the
# controller banner prints the amplitude actually in use -- a clamp is never
# silent.
# MAX_ACC      g  amplitude  peak vel
# 13800   1.10     12.2mm       400   ← what you had
#   8000   0.82      9.0mm       297   ← default now
#   5000   0.51      5.7mm       186   ← the old bench note called this "fine"
#   3000   0.31      3.4mm       111
# 8000mm/s^2 is ~0.8g. The original bench note called ~0.5g fine and ~2.0g
# "too violent, it would inject the very wobble the shift exists to stop".
#
# The amplitude column above is for the OLD timing (duty 0.80, freq 0.35).
# At the current duty 0.85 / freq 0.35 the gap is 286ms instead of 143ms,
# and amplitude scales with the SQUARE of the span when acceleration is the
# binding limit, so the same 3000 now grants 13.6mm of the 15mm asked for
# and 8000 grants all 15mm with headroom. Which is why both numbers moved
# together: 3000 alone was never the problem, 3000 inside a 143ms gap was.
BODY_SHIFT_MAX_VEL_MM_S = 400.0
BODY_SHIFT_MAX_ACC_MM_S2 = 8000.0

# Shape of the ramp between sides. Both start and end at rest; they differ
# in what happens at the instant motion begins.
#   "smoothstep"   3t^2-2t^3.  Acceleration STEPS from 0 to peak at both
#                  ends -- infinite jerk, and that snap is what you feel.
#                  Peak velocity 1.5*D/T, peak acceleration 6*D/T^2.
#   "smootherstep" 6t^5-15t^4+10t^3.  Acceleration is zero at both ends too,
#                  so the body eases in and out instead of snapping. Slightly
#                  lower peak acceleration (5.77 vs 6) but 25% higher peak
#                  velocity (1.875 vs 1.5), so it trades a little top speed
#                  for a lot of smoothness.
BODY_SHIFT_PROFILE = "smootherstep"

# -- locomotion authority (mm) ---------------------------------------------

# Full-stick stride length and swing arc height. Forward speed is
# MAX_STRIDE_MM * WALK_FREQ, so 55mm at 0.5Hz is ~27mm/s -- slow on purpose:
# this is a statically stable crawl that stops to shift its weight.
#
# MAX_STEP_HEIGHT_MM is the other half of the swing-rate budget described at
# WALK_FREQ: a taller arc means more knee travel in the same swing window.
MAX_STRIDE_MM = 35.0
MAX_STEP_HEIGHT_MM = 15.0

# Full-stick SIDEWAYS step length (strafe). Smaller than MAX_STRIDE_MM on
# purpose: a sideways step is paid for almost entirely by hip_aa, which has
# only +-30deg to give and is also carrying the stance width and the body
# lean. At the 140mm standing height, 30mm of strafe costs ~11deg of hip_aa,
# versus the ~0deg a fore/aft step of the same size costs (that one is
# absorbed by hip_fe and the knee, which have far more room).
MAX_STRAFE_MM = 30.0

# Full-stick body rotation, DEGREES OF YAW per step cycle.
#
# Degrees, not millimetres, because turning is a real rotation now. It used to
# be MAX_TURN_MM = 30, "millimetres of extra stride given to the legs on one
# side" -- pure skid steer, with the lateral part of the motion never
# commanded at all and the feet scrubbing to make up the difference. The unit
# only made sense while the turn was a fore/aft fudge.
#
# 15deg/cycle is 31.8mm of arc at the current 121.3mm turn radius, so the
# distance each foot actually travels is near enough unchanged from the old
# 30mm -- this is a like-for-like swap, not a slower robot. At WALK_FREQ 1.0
# that is ~15deg/s. There is headroom: 50deg/cycle still clears every safe
# range, so raise this if it feels timid on the floor.
MAX_TURN_DEG = 15.0

# Angle each leg's stance stroke is rotated to when turning, degrees from
# straight fore/aft. None = DERIVE IT from the stance geometry, which is
# what you want.
#
# The derived value is atan2(BODY_LENGTH_MM/2, BODY_WIDTH_MM/2 +
# STANCE_WIDTH_MM), mirrored by diagonal pair (FL/RR one way, FR/RL the
# other). That is exactly the tangent to the circle the feet turn about, so
# deriving it is not a convenience -- it is the condition for the four feet
# not fighting each other.
#
# It tracks the body, which matters with the widening rework coming:
#     BODY_WIDTH_MM  73 -> 49.7deg     101 -> 45.0deg     120 -> 42.2deg
# Pin it to a number only to deliberately detune the turn on hardware, and
# expect the feet to scrub by whatever you are off the derived value.
TURN_STROKE_ANGLE_DEG = None


# Whether the legs keep cycling -- lifting and setting each foot back down
# where it was -- while the robot stands with nothing commanded.
#
# OFF by default. Marching in place was a TUNING aid: it gave a repeatable
# foot lift to watch while the sync, acceleration and velocity work was going
# on, and a robot standing perfectly still would have shown none of it. That
# job is done, and idling in place otherwise just wears twelve servos and
# makes noise for no reason.
#
# qbi_keyboard_teleop turns it back on (--march-in-place), because that is
# the bench tool the tuning is done from.
#
# It is a fade, not a switch: GaitEngine ramps the step arc in and out with
# the same smoothing the stride uses, so a foot already in the air when the
# stick is released comes down rather than being dropped.
MARCH_IN_PLACE = False

# Below this much commanded travel, "walking" counts as "not walking" and
# the legs settle. Small enough that any real stick input clears it, large
# enough to swallow a gamepad axis that reads 0.01 instead of 0 after its
# deadzone.
MARCH_DEADBAND_MM = 0.5


# -- body pose (the static gestures on L2) ---------------------------------

# Full-stick body attitude, degrees, about the REP-103 body axes. The feet
# stay planted and the CHASSIS moves, so every degree here is spent by the
# legs -- these are deliberately well inside what the joints could reach.
#
# Sign follows the right-hand rule about each positive axis, the same
# convention ik_solver uses for the joints:
#   roll  about +x: POSITIVE lifts the LEFT side (so "tilt left" is negative)
#   pitch about +y: POSITIVE drops the NOSE     (so "tilt forward" is positive)
#   yaw   about +z: POSITIVE turns LEFT / counter-clockwise seen from above
#
# Yaw does not eat into leg extension the way pitch does -- it sweeps the
# feet around the body rather than reaching them further from it. It DOES
# scrub the feet across the floor, which is inherent to yawing on planted
# feet, not a bug, and is part of why this is a static gesture rather than
# something the gait does.
#
# THESE ARE SIZED BY THE COMBINATION, NOT BY EACH AXIS ALONE. Solved against
# SAFE_RANGE_DEG_BY_JOINT_TYPE over every corner of the envelope at stand
# heights 115-150mm, which is what test_full_pose_stays_in_safe_range
# re-checks. On its own each axis could go much further -- roll to 27deg,
# yaw to 26deg, pitch to 14deg -- but a stick pushed into a corner commands
# all three at once and they stack.
#
# PITCH IS THE TIGHT ONE, and not for the obvious reason. Nose-down raises
# the REAR hips, and their feet are already planted 55mm AHEAD of them
# (STANCE_X_OFFSET_MM, the CoM correction), so the rear thigh has to swing
# forward of vertical to reach -- straight into hip_fe's lower bound of 0.
# That bound is a judgment call rather than a measured hardstop (see
# SAFE_RANGE_DEG_BY_JOINT_TYPE); the real stop is 90deg the other way. If a
# deeper bow is wanted, the thing to establish on hardware is how far hip_fe
# may actually go negative -- raising the number here without that is how a
# gesture ends up leaning on a hardstop.
#
# THE ENVELOPE SHRANK BECAUSE STANCE_X_OFFSET_MM GREW. The old (12, 8, 12)
# was solved when the feet planted ~30mm forward of the hips. They now plant
# 55mm forward (STANCE_X_OFFSET_MM tracks COM_OFFSET_MM, which was
# hand-tuned up to +55), and that setback is spent out of exactly the same
# budget the pitch gesture needs. Re-solved against the current +55, in
# "degrees of room left at the worst corner of the sweep":
#
#   roll 12  pitch  8  yaw 12  ->  -13.46   ILLEGAL (rr_hip_fe)
#   roll 12  pitch  3  yaw 12  ->   -3.17   ILLEGAL
#   roll 12  pitch  1  yaw 12  ->   +0.57   legal, but knife-edge
#   roll  8  pitch  3  yaw  8  ->   +2.21   <- here
#   roll  8  pitch  4  yaw  8  ->   +0.40
#
# So the gestures are subtle now. That is the honest envelope, not a
# conservative one: at (15, 15, 12) the robot was being commanded into
# 49 out-of-range poses.
#
# TO GET THE BOW BACK, measure how far hip_fe may actually go NEGATIVE. It
# is the binding joint in every row above, and its lower bound of 0 in
# SAFE_RANGE_DEG_BY_JOINT_TYPE is a judgment call, not a measured hardstop
# -- the real stop is 90deg the other way. Every degree hip_fe can safely
# go below zero comes straight back as pitch. Do not widen that bound by
# guessing; a pose holds its extreme indefinitely, unlike a stride.
#
# Re-run test_full_pose_stays_in_safe_range after any change here.
MAX_BODY_ROLL_DEG = 8.0
MAX_BODY_PITCH_DEG = 3.0
MAX_BODY_YAW_DEG = 8.0

# Per-tick blend toward the commanded pose, like GaitEngine's
# locomotion_smoothing. Lower is smoother and laggier. This one matters more
# than it looks: releasing L2 commands "level" in a SINGLE tick, so what is
# tuned here is not the gesture going on -- it is the whole gesture coming
# off at once, at unlimited servo speed.
#
# An exponential blend is fastest on its very first tick, so that peak is
# what to size against. Measured at the full (12, 8, 12) envelope, standing
# at 140mm, in peak foot speed on release:
#     0.20 -> 445 mm/s   0.12 -> 309 mm/s   0.08 -> 232 mm/s   0.05 -> 169
# For scale, one swing arc already moves a foot at 309 mm/s -- but that is
# ONE airborne foot, while a pose release moves all four PLANTED ones
# against the ground at once. 0.08 sits comfortably under that, with a 250ms
# time constant, which still reads as immediate on the stick.
BODY_POSE_SMOOTHING = 0.08


# -- bark ------------------------------------------------------------------

# Shortest gap between two barks, seconds. CIRCLE on the pad is one press,
# one bark -- this is not a repeat rate, it is the guard that stops a mashed
# button firing barks over the top of each other.
#
# sounds/dog-bark.mp3 is 1.03s long, so 1.1 is just past the end of one bark:
# short enough that a deliberate second press still lands, long enough that
# two never overlap. Playback is fire-and-forget through a detached process,
# so nothing else prevents the overlap.
BARK_MIN_GAP_S = 1.1


# -- eyes (OLED) -----------------------------------------------------------

# Two 0.96" SSD1306 128x64 panels mounted PORTRAIT, keyed by the ROBOT's own
# left/right eye. A panel that does not answer is skipped, so one eye runs
# fine on its own (and none at all just prints a hint).
#
# On QBi_PHAT V0 each eye has its OWN I2C bus, so both stay at the factory
# 0x3C -- no address resistor to move:
#   left  eye: J10 -> /dev/i2c-0 (GPIO0/1,  dtoverlay=i2c0-pi5,baudrate=400000)
#   right eye: J11 -> /dev/i2c-3 (GPIO6/7,  dtoverlay=i2c3-pi5,baudrate=400000)
# Header order on J10/J11: GND, VCC (3.3 V), SCL, SDA. Neither shares a bus
# with the IMU or the INA226 (bus 1) any more.
# (Before the PHAT both sat on bus 1 with the IMU, the second moved to 0x3D.)
#
# "pins" is which side the module's 4-pin header is on, looking at the robot
# from the FRONT. The wrong one shows that eye upside down, which is easy to
# miss on a symmetric eye -- check with:
#   python3 -m qbi_eyes.qbi_eyes --test-pattern
# "left" is confirmed on the left eye (pre-PHAT). The right eye's is NOT
# confirmed: no panels on the PHAT yet (2026-12-06).
EYES_PANELS = {
    "left": {"bus": 0, "address": 0x3C, "pins": "left"},
    "right": {"bus": 3, "address": 0x3C, "pins": "right"},   # mounted the other way round (2026-12-12)
}

# Panel brightness, 0-255. Moderate on purpose: these OLEDs burn in, and the
# white of the eye sits on the same pixels for hours.
EYES_CONTRAST = 0x7F

# Frame rate while something moves. Resting eyes draw nothing at all, and a
# slow bus costs frames, never speed -- every animation is time-based.
EYES_FPS = 30.0

# The Linux *abstract* socket the running eyes listen on. The leading NUL
# means there is no file: nothing to clean up after a crash, no permissions.
EYES_SOCKET = "\0qbi_eyes"


# -- lidar (SLAMTEC RPLidar C1) ---------------------------------------------

# The PHAT's J9 header: UART4 on GPIO12/13 (dtoverlay=uart4-pi5). The lidar
# lives there for good (2026-12-06); the USB adapter (CP2102N) was only a
# preliminary test and is no longer looked for. To try another port anyway,
# pass RPLidarC1(port=...).
LIDAR_PORT = "/dev/ttyAMA4"
LIDAR_BAUD = 460_800

# Scan mode 1 is "DenseBoost", the C1's own typical mode: 5000 samples/s in
# 84-byte capsules of 40, so 10.5 kB/s against 25 kB/s for Standard mode.
LIDAR_SCAN_MODE = 1

# Yaw of the lidar's zero mark relative to the robot's +x, degrees, CCW
# positive. NOT MEASURED YET: the map is right but may be rotated until the
# lidar is mounted and this is set.
LIDAR_YAW_OFFSET_DEG = 0.0


# -- IMU (BNO085 on the PHAT's U7 header) -------------------------------------

# Yaw of the SENSOR's frame relative to the robot's, degrees, CCW positive
# about +z: the direction the sensor's +x points, measured from the robot's
# +x (forward). 180 = sensor +x points BACKWARD and +y RIGHT, z still up --
# the Pi sits with its USB ports facing the back of the robot (2026-12-06).
# bno085.py rotates the quaternion, accel and gyro by this, so everything
# downstream is in the robot's REP-103 frame. Changing it invalidates
# imu_mounting.json: re-run `qbi_imu_view --level`.
IMU_MOUNT_YAW_DEG = 180.0


# -- control loop and coordinated motion -----------------------------------

# The rate the whole input -> gait -> IK -> bus loop runs at.
CONTROL_HZ = 50.0
CONTROL_DT = 1.0 / CONTROL_HZ

# Control ticks between servo telemetry polls. 1 = poll every tick.
#
# WRITES and READS do not need the same rate and never did. Position commands
# ARE the gait, so they go out every tick. Reads feed the safety monitor and
# the --servo-log CSV: temperature moves on a timescale of tens of seconds.
#
# Each poll is ONE sync-read of a whole chain (SERVO_CHAINS, 3 servos), so
# every servo comes round once per len(SERVO_CHAINS) polls:
#
# poll every   polls/s   per servo   samples in the 5s dropout grace
#          1     50.0      12.5Hz         62
#          2     25.0      6.25Hz         31
#          4     12.5      3.13Hz         16     <- here
#          8      6.2      1.56Hz          8
#
# (Before sync-read it was one servo per poll: 1.04Hz per servo at 4.)
# Bus cost, measured 2026-12-05 at 250k with the 12-servo sync-write: a poll
# tick takes 7.8ms of the 20ms, a tick without one 4.4ms. A chain whose
# servos are all silent costs its full wait instead, ~5ms.
#
# NOTE this does NOT make a marginal bus work. A failed read fails per-BIT;
# doing fewer of them buys fewer failures, not any successes.
SERVO_POLL_EVERY_N_TICKS = 4

# Which servos share a daisy chain (a cable run from one J4-J8 header), as
# joint INDICES into JOINT_NAMES. Used twice: each telemetry poll sync-reads
# one chain, and the servo monitor reports a chain whose servos ALL went
# silent together as one cable/header fault instead of three servo faults.
#
# One chain per leg, CONFIRMED by the user 2026-12-06: 11-12-13 front left,
# 21-22-23 front right, 31-32-33 rear left, 41-42-43 rear right. If the
# wiring ever changes, fix it here; nothing else needs to change.
SERVO_CHAINS = {
    "FL": [0, 1, 2],
    "FR": [3, 4, 5],
    "RL": [6, 7, 8],
    "RR": [9, 10, 11],
}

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
#
# 0 DISABLES the coordination entirely and puts every joint back on one
# shared Goal_Velocity -- which is the bowed foot path the whole paragraph
# above exists to describe. It is not a "no limit" value like SERVO_SPEED=0.
SYNC_MOVE_FRACTION = 0.8

# Degrees each camera frame is rotated (clockwise) to make it upright, as the
# camera is mounted, ON TOP OF what libcamera already does: the device tree
# gives the IMX708 `rotation = 180`, so libcamera turns every frame 180
# itself. Checked 2026-12-12: raw sensor frames need 90, libcamera frames
# (what camera.py reads) need 270. The rotated frame is portrait. Every
# camera script defaults to this; --rotate overrides it.
CAMERA_ROTATE_DEG = 270
