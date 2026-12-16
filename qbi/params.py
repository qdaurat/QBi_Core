"""QBi's parameters: the one place every tunable number lives.

Data only -- no functions, no imports. Edit it directly; the code that uses a
value owns the behaviour around it (e.g. joint-type lookups are in
qbi.hardware.servo_driver). The calibration tools rewrite CALIB_OFFSETS and
MOTOR_DIRS in place.

Frames: REP-103 body frame, +x forward, +y LEFT, +z up. Legs are indexed
FL, FR, RL, RR = 0..3; joints per leg are hip_aa, hip_fe, knee.
"""

# ==== servo bus ============================================================

# The Pi's own UART through the QBi_PHAT (dtoverlay=uart0-pi5, no ",ctsrts").
# /dev/ttyAMA0 must not carry a serial console. --port /dev/ttyUSB0 selects
# the USB adapter instead (no direction pin needed).
SERIAL_PORT = "/dev/ttyAMA0"
BAUD_RATE = 250_000

# Half-duplex direction pin: HIGH = Pi drives the bus, LOW = released so a
# servo can reply. GPIO17 (BUS_DIR) on gpiochip4, the Pi 5's header chip.
BUS_DIRECTION_GPIO = 17
BUS_DIRECTION_CHIP = 4

# Extra hold after our last byte before releasing the bus, microseconds.
BUS_TX_TAIL_US = 0.0

# Longest a single bus read may block, seconds. Keep it well under one
# control tick (20 ms): a failed read costs the whole timeout.
BUS_READ_TIMEOUT_S = 0.005

# Return_Delay_Time (EEPROM, units of 2 us) written by
# `qbi.factory.bus_bringup --set-return-delay`. The servos measurably answer
# ~40-80 us after our stop bit whatever it is set to.
BUS_RETURN_DELAY = 250

# Goal speed written with every position. 0 = UNLIMITED (not stopped). A
# limit makes the joints lag the gait and the robot jitters in place.
SERVO_SPEED = 0

SERVO_IDS = [11, 12, 13, 21, 22, 23, 31, 32, 33, 41, 42, 43]
JOINT_NAMES = [
    "fl_hip_aa", "fl_hip_fe", "fl_knee",
    "fr_hip_aa", "fr_hip_fe", "fr_knee",
    "rl_hip_aa", "rl_hip_fe", "rl_knee",
    "rr_hip_aa", "rr_hip_fe", "rr_knee",
]
JOINT_TYPES = ["hip_aa", "hip_fe", "knee"]

# One daisy chain per leg, as indices into JOINT_NAMES. Each telemetry poll
# sync-reads one chain; a chain that goes silent as a whole is reported as
# one cable fault.
SERVO_CHAINS = {
    "FL": [0, 1, 2],
    "FR": [3, 4, 5],
    "RL": [6, 7, 8],
    "RR": [9, 10, 11],
}

# Registers set away from factory in every servo's own EEPROM. A replacement
# servo arrives at the factory value: write these to it after a swap.
# Maximum_Acceleration is what limits gait speed (it caps the Acceleration
# register); the velocity limit made no measurable difference.
SERVO_TUNED_REGISTERS = {
    # register: (wanted, factory)
    "Maximum_Acceleration": (120, 50),
    "Maximum_Velocity_Limit": (80, 68),
}


# ==== calibration ==========================================================

# logical deg = (raw deg - CALIB_OFFSET) * MOTOR_DIR, plus KNEE_STRAIGHT_DEG
# on knees. Written by qbi.calibration.leg_calibration (range + direction)
# and qbi.calibration.zero_from_pose (zeros from the full crouch).
# MOTOR_DIRS is the only place joint direction is decided; that holds because
# all 12 servos have the same Phase register.
# The FL and RL knee servos (ids 13, 33) carry a Homing_Offset in EEPROM that
# moves their 0/4095 rollover out of the knee's travel; their offsets below
# include it. A replacement servo arrives at 0: recalibrate that knee.
CALIB_OFFSETS = [8.44, 102.13, -91.14, 8.17, -81.91, 9.32, 23.2, 91.67, -89.03, -1.85, -102.22, 5.19]
MOTOR_DIRS = [-1, -1, -1, -1, 1, 1, 1, -1, -1, 1, 1, 1]

# The IK's knee angle when the shin LOOKS straight. IK knee 0 is the knee
# axis -> foot line continuing the thigh; on this bent shin that is about
# this many degrees off. Applied live to every knee conversion, so changing
# it moves every knee without recalibrating.
KNEE_STRAIGHT_DEG = 30.0

# Safe range per joint type, logical degrees (see qbi.hardware.ik for signs):
#   hip_aa  about +x; +-30 is the wide-stance hardstop (left +, right -).
#   hip_fe  about +y, 0 = thigh straight down, backward +. 90 is the
#           hardstop; 0 is a judgment call, not a measured stop.
#   knee    about +y relative to the thigh, 0 = straight, folds to -180.
SAFE_RANGE_DEG_BY_JOINT_TYPE = {
    "hip_aa": (-30.0, 30.0),
    "hip_fe": (0.0, 90.0),
    "knee": (-180.0, 0.0),
}


# ==== geometry (mm) ========================================================

# Hip_aa axis to hip_aa axis, front-to-rear and left-to-right.
BODY_LENGTH_MM = 185.0
BODY_WIDTH_MM = 100.2
HIP_LINK_MM = 42.9
THIGH_MM = 90.0
SHIN_MM = 105

# hip_fe pivot relative to the hip_aa axis, +x forward, per leg (CAD: 20 mm
# toward the tail). Foot targets are relative to hip_aa; the leg triangle
# starts here.
HIP_FE_X_OFFSET_MM = (-20.0, -20.0, -20.0, -20.0)

# Each leg's hip_aa axis in the body frame (origin at the centre of the four
# axes). Used to rotate the body with the feet planted.
HIP_ORIGINS_MM = (
    (+BODY_LENGTH_MM / 2, +BODY_WIDTH_MM / 2, 0.0),   # FL
    (+BODY_LENGTH_MM / 2, -BODY_WIDTH_MM / 2, 0.0),   # FR
    (-BODY_LENGTH_MM / 2, +BODY_WIDTH_MM / 2, 0.0),   # RL
    (-BODY_LENGTH_MM / 2, -BODY_WIDTH_MM / 2, 0.0),   # RR
)

# Centre of mass in the body frame. x sets where the feet plant (see
# STANCE_X_OFFSET_MM); 0 = feet straight under the hip_aa axes. y and z are
# unused.
COM_OFFSET_MM = (0.0, 0.0, 0.0)


# ==== gait =================================================================

FL, FR, RL, RR = 0, 1, 2, 3
LEG_NAMES = ("FL", "FR", "RL", "RR")
LEFT_LEGS = (FL, RL)
FRONT_LEGS = (FL, FR)

# "trot": diagonal pairs (FL+RR, FR+RL). Two feet down = a support LINE, so
#         it rocks; but each swing gets half the cycle, which the
#         acceleration-limited servos need. The default.
# "walk": 4-beat crawl, one foot up at a time, always a support triangle.
#         Statically stable but slow.
GAIT = "trot"

# Minimum feet on the ground per gait, checked when the gait module loads.
GAIT_MIN_FEET_DOWN = {"walk": 3, "trot": 2}

# Trot: pairs half a cycle apart. Duty = fraction of the cycle a foot is
# down: 0.50 -> 50% in the air, no all-four-down moment; 0.60 -> 40% in the
# air and 10% all-down after each pair lands. Keep >= 0.5.
TROT_PHASES = (0.0, 0.5, 0.5, 0.0)
TROT_DUTY = 0.55
TROT_FREQ = 1.0          # Hz, one full cycle = both pairs stepped once

# Walk: swing order (phases a quarter cycle apart) and duty >= 0.75, or two
# swings overlap. Higher duty = longer all-down gap for the body shift.
SWING_ORDER = ("FL", "RR", "FR", "RL")
WALK_DUTY = 0.85
WALK_FREQ = 0.35         # Hz; bounded by how fast the knee can accelerate

# Body height, hip axis to ground.
STAND_HEIGHT_MM = 160.0
SIT_HEIGHT_MM = 70.0

# Foot placement relative to each hip_aa axis. Outboard by the hip link (hip_aa
# at 0); fore/aft tracks the CoM so the footprint is centred on it and a turn
# spins about the robot's middle.
STANCE_WIDTH_MM = HIP_LINK_MM
STANCE_X_OFFSET_MM = COM_OFFSET_MM[0]

# Sideways lean away from the foot about to lift (walk only, inside the
# all-down gap). 0 = off. Amplitude is clamped to what fits within the
# velocity/acceleration limits; GaitEngine.body_shift_limited_by says which.
BODY_SHIFT_Y_MM = 0.0
BODY_SHIFT_MAX_VEL_MM_S = 400.0
BODY_SHIFT_MAX_ACC_MM_S2 = 8000.0
BODY_SHIFT_PROFILE = "smootherstep"   # or "smoothstep" (jerkier start/stop)

# Full-command step sizes. Strafe is smaller: it is paid for by hip_aa.
MAX_STRIDE_MM = 45.0
MAX_STEP_HEIGHT_MM = 15.0
MAX_STRAFE_MM = 30.0
# Turning is a real rotation: degrees of body yaw per step cycle.
MAX_TURN_DEG = 15.0

# Angle of each leg's stroke when turning, degrees off fore/aft. None =
# derived from the stance (tangent to the circle the feet turn about), which
# is what keeps the feet from scrubbing. Pin a number only to detune.
TURN_STROKE_ANGLE_DEG = None

# Keep stepping while standing still with nothing commanded (a tuning aid).
# Fades in and out rather than switching.
MARCH_IN_PLACE = False
# Commanded travel below this counts as standing still.
MARCH_DEADBAND_MM = 0.5


# ==== body pose (static gestures, feet planted) ============================

# Full-command roll / pitch / yaw, degrees, right-hand rule about each body
# axis (roll + lifts the left side, pitch + drops the nose, yaw + turns
# left). Sized so all three at full deflection together stay in the safe
# ranges; pitch is bounded by hip_fe's lower limit of 0.
MAX_BODY_ROLL_DEG = 8.0
MAX_BODY_PITCH_DEG = 3.0
MAX_BODY_YAW_DEG = 8.0
# Per-tick blend toward the commanded pose; lower = smoother. Releasing the
# gesture drops the target to level in one tick, so this sets the return speed.
BODY_POSE_SMOOTHING = 0.08


# ==== control loop =========================================================

CONTROL_HZ = 50.0
CONTROL_DT = 1.0 / CONTROL_HZ

# Ticks between telemetry polls. Each poll sync-reads one chain, so at 4
# every servo is read ~3 times a second (temperatures move far slower).
SERVO_POLL_EVERY_N_TICKS = 4

# Fraction of a tick each joint is given to finish a coordinated move, so all
# joints of a leg arrive together (a lagging knee bows the foot path).
# 0 disables coordination; it is not "no limit" like SERVO_SPEED.
SYNC_MOVE_FRACTION = 0.8


# ==== sound ================================================================

# Shortest gap between two barks, seconds (dog-bark.mp3 is 1.03 s long).
BARK_MIN_GAP_S = 1.1


# ==== camera ===============================================================

# Clockwise rotation that makes frames upright, on top of the 180 libcamera
# already applies (the device tree gives the IMX708 rotation = 180). Raw
# sensor frames would need 90. The rotated frame is portrait.
CAMERA_ROTATE_DEG = 270
# libcamera's colour tuning. The module has no infrared filter (NoIR), which
# the sensor does not report, so libcamera would pick the plain imx708 file
# and every picture would come out purple. imx708_noir was picked over
# imx708_wide_noir by eye, from snapshots of the same scene.
CAMERA_TUNING = "imx708_noir"
# Port of the plain camera stream (qbi.vision.view): MJPEG at /stream.mjpg.
CAMERA_STREAM_PORT = 8080


# ==== eyes (two SSD1306 128x64 OLEDs, portrait) ===========================

# Keyed by the ROBOT's own left/right. Each eye has its own I2C bus on the
# PHAT (left J10 -> i2c-0, right J11 -> i2c-3), both at 0x3C. "pins" is the
# side the panel's header is on, seen from the front; the wrong one draws
# that eye upside down. Check with: python3 -m qbi.eyes.run --test-pattern
EYES_PANELS = {
    "left": {"bus": 0, "address": 0x3C, "pins": "left"},
    "right": {"bus": 3, "address": 0x3C, "pins": "right"},
}
# 0-255. Moderate because OLEDs burn in.
EYES_CONTRAST = 0x7F
EYES_FPS = 30.0
# Abstract UNIX socket the eyes listen on (leading NUL: no file).
EYES_SOCKET = "\0qbi_eyes"


# ==== battery sense (QBi_PHAT INA226) =====================================

# U3, an INA226 across the battery path. Only its voltage is trusted: the
# current reads ~56% high on board #1.
PACK_MONITOR_I2C_BUS = 1
PACK_MONITOR_I2C_ADDRESS = 0x40


# ==== app server (iPhone/Mac app, qbi.app) ================================

# Anything the app must agree with is also in qbi/app/PROTOCOL.md: change both.
APP_PROTOCOL_VERSION = 1
APP_WS_PORT = 8765
APP_CAMERA_PORT = CAMERA_STREAM_PORT
# The path the status tells the app; the MJPEG server answers it.
APP_CAMERA_PATH = "/view/stream.mjpg"
# Bonjour service the app looks for, advertised through avahi.
APP_BONJOUR_TYPE = "_qbi._tcp"
# WebSocket pings find a phone that vanished without saying goodbye.
APP_PING_INTERVAL_S = 2.0
APP_PING_TIMEOUT_S = 4.0
# Largest message the app may send (an audio frame is 64 KB at most).
APP_MAX_MESSAGE_BYTES = 1 << 16

# Status goes out on every change, and at least every APP_STATUS_PERIOD_S.
APP_STATUS_PERIOD_S = 1.0
# How often a child reports its state, and the server looks for changes.
APP_POLL_S = 0.2
APP_BATTERY_PERIOD_S = 2.0
# Median over this many readings, so one footfall's sag does not move the %.
APP_BATTERY_WINDOW = 9

# Sticks older than this read as centred: a dropped link stops the walk.
# The app sends 20 a second, so this is six missed in a row.
APP_DRIVE_STALE_S = 0.3
# One device drives at a time; another takes over by moving a stick once the
# driver's have been centred (or silent) this long.
APP_DRIVER_HOLD_S = 1.0
# Teleop with nobody connected sits down after this long.
APP_TELEOP_ORPHAN_S = 30.0

# Teleop's camera, sensor-side size (the rotated picture is 360x640). Plain
# pictures, no YOLO.
APP_CAMERA_WIDTH = 640
APP_CAMERA_HEIGHT = 360
APP_CAMERA_FPS = 30
# Hunt: search again once the person has been gone this long.
APP_HUNT_LOST_GRACE_S = 8.0

# Asked to quit, a script sits the robot down (~1.5 s), and loading YOLO
# cannot be interrupted (~10 s). Past these it gets SIGTERM, then SIGKILL.
APP_QUIT_TIMEOUT_S = 20.0
APP_TERM_TIMEOUT_S = 5.0

# The app's microphone: raw signed 16-bit little-endian, mono, at this rate.
APP_PCM_RATE = 16000
# ALSA buffer: rides out Wi-Fi jitter, short enough to talk over.
APP_ALSA_BUFFER_US = 200_000
# Audio queued beyond this is dropped, so one Wi-Fi stall is not lasting delay.
APP_MAX_QUEUED_AUDIO_S = 0.6
# A talk with no audio for this long is over.
APP_TALK_STALE_S = 2.0

# The app's sound buttons, in the order it shows them: name -> file in
# sounds/. A new entry is a new button; one whose file is missing is left out.
APP_SOUNDS = {"bark": "dog-bark.mp3", "faah": "fahhh.mp3",
              "stomp": "thud-sound.mp3", "quack": "duck-quack.mp3"}
# Shortest gap between two of the other sounds, so a mashed button stutters
# less (a bark keeps BARK_MIN_GAP_S).
APP_SOUND_MIN_GAP_S = 0.5

# The pack voltage `qbi_app --sim` shows.
APP_SIM_PACK_V = 7.9
