# QBi — Quadruped Robot

## Mission
QBi is a 12-DOF quadruped robot. Goal: walk around autonomously in a simple
manner, detect humans via camera, follow them, and bark. Primary use case is
harmless mischief (startling the household). Keep the tone in mind when
prioritizing features — reliability of "detect human → follow → bark" matters
more than polish elsewhere.

## This is a pure-Python repo — no ROS2
ROS2 was removed deliberately. There is no workspace, no `src/`, no
`package.xml`, no `colcon build`, no message bus. A separate repo holds the
ROS2 work. **Do not reintroduce rclpy, ament, launch files, or `src/`
nesting here.**

Every module is a plain Python package at the repo root, run with
`python3 -m <module>.<script>` from `QBi_Core/`.

Because there's no message bus, components compose by **importing each
other**, not by publishing topics. A behavior is one process that owns a
camera, a gait engine, and the servo bus.

## Hardware
- **Actuators**: 12x FeeTech STS3215 7.4V smart servos, serial bus protocol
  (not PWM), at 1,000,000 baud. Servo IDs are
  `11,12,13, 21,22,23, 31,32,33, 41,42,43` (leg x joint) — **not** 1-12.
- **Servo bus is now the Pi's own UART**, through the custom PCB:
  `/dev/ttyAMA0` (GPIO14/15), with an SN74AHCT126 buffer level-shifting
  3.3V→5V. Its output-enable is **GPIO4** (gpiochip4, `pinctrl-rp1`), so
  software owns the half-duplex turnaround — see `qbi_hardware/feetech/bus_direction.py`.
  Two consequences: the bus **echoes our own transmissions** back (the Pi's
  RX taps the same wire), and `/dev/ttyAMA0` ships as a **Linux serial
  console** that must be disabled or it fights the servos:
  `sudo systemctl disable --now serial-getty@ttyAMA0.service` plus removing
  `console=serial0,115200` from `/boot/firmware/cmdline.txt`.
  The old USB adapter still works — `--port /dev/ttyUSB0` auto-detects and
  skips direction control entirely.
- **Compute**: Raspberry Pi 5 (4 cores, 4GB), Ubuntu 24.04.
  Note it's Ubuntu, not Raspberry Pi OS: `python3-picamera2` has no apt
  candidate here, which is why vision uses GStreamer/libcamerasrc instead.
- **Vision**: Arducam Camera Module 3 Wide (IMX708) on the **CAM1** connector.
  Requires `dtoverlay=imx708,cam1` in `/boot/firmware/config.txt` (already
  applied). Frames are rotated **270** by default to match how the module is
  mounted — it was 180 until the camera was remounted.
- **IMU**: BNO085 9-axis on the Pi's SDA/SCL header pins, I2C bus 1,
  address 0x4b (falls back to 0x4a). Installed and working. **Needs
  `qbi_hardware.imu.qbi_imu_view --level` run once with the robot standing
  flat** -- the board is not square to the chassis (bench measurement: 79
  degrees off), so the reported attitude is nonsense until the mounting
  offsets are recorded. Nothing acts on that reading now (see
  `qbi_monitor`), so this costs telemetry accuracy, not safety.
- **Audio out**: USB speaker, ALSA **card 2** (`UACDemoV1.0`). Cards 0/1 are
  HDMI and there is no `~/.asoundrc`, so anything played without an explicit
  device goes to HDMI -- always resolve the card by name via
  `qbi_monitor.voice`.
- **Eyes**: 2x 0.96" SSD1306 128x64 OLEDs (Hosyond, white), mounted
  **portrait**, on I2C bus 1 alongside the IMU. Both ship at **0x3C**; the
  second needs its address resistor moved to 0x3D. Only one is fitted so
  far (0x3C, the left eye). The bus runs at the Pi's default **100 kHz**
  (no `i2c_arm_baudrate` in config.txt), which is what limits the eyes —
  see `qbi_eyes`.
- **Custom PCB**: user will provide a KiCad project later, for power
  delivery and fusing. The IMU is already wired to the header in the
  meantime.

## Repo layout
```
QBi_Core/
├── qbi_robot_parameters.py   THE source of truth, at the ROOT (not in a package)
├── qbi_hardware/       servo bus, IK, gait engine, IMU
│   ├── feetech/        raw STS3215 serial protocol (lowercase!)
│   └── imu/            BNO085 driver + qbi_imu_view.py
├── qbi_vision/         camera, detection, tracking
├── qbi_behavior/       teleop controller, looking-for-person, following-person
├── qbi_monitor/        battery, servo health, voice alerts
├── qbi_eyes/           animated OLED eyes; one process owns both panels
├── qbi_factory_setup/  one-off servo ID assignment / homing / camera calibration
├── qbi_dev_tests/      ALL tests and bench probes — nothing else holds tests
├── sounds/             dog-bark.mp3 (used) + spares
└── yolov8n.pt          stock YOLOv8-nano weights, committed
```

### Naming and placement rules — follow these, they are not suggestions
- **Anything runnable from bash is named `qbi_*.py`.** If it has a
  `main(argv=None)` and an argparse CLI, it gets the prefix. Library modules
  that are only ever imported keep bare names (`ik_solver.py`,
  `gait_engine.py`, `servo_driver.py`, `battery.py`, `voice.py`,
  `calibration_solver.py`, `vision_source.py`, `joystick_handler.py`).
- **Every test or bench script goes in `qbi_dev_tests/`, never in the
  working package.** When you write a new test, it goes there — do not put a
  `test_*.py` next to the code it tests. These are the one exception to the
  `qbi_` prefix rule: they keep `test_*` names and are run by path
  (`python3 qbi_dev_tests/test_gait_engine.py`), not with `-m`.
- **`qbi_robot_parameters.py` sits at the repo root**, so it is a plain
  top-level module: always `import qbi_robot_parameters as params`. Never a
  relative import — `from . import` / `from ..` for it is always wrong.
- **Cross-package imports are absolute** (`from qbi_hardware.gait_engine
  import GaitEngine`). Relative imports are only for siblings inside the
  same package (`from .camera import Camera`). A `..` anywhere in this repo
  is a bug: the packages are top-level, so it raises "attempted relative
  import beyond top-level package".
- Run everything from the repo root; that is what puts the root on `sys.path`.

### `qbi_hardware` — the foundation
- `../qbi_robot_parameters.py` — **the single source of truth** for serial
  config, link lengths, servo IDs, joint names, per-motor calibration
  offsets/directions, and per-joint-type safe ranges. Never hardcode any of
  these elsewhere; import from here. It lives at the repo root, **not**
  inside `qbi_hardware/`.
- `ik_solver.py` — `QBiKinematics.solve_leg_ik(x, y, z, leg_index)` returns
  `[theta1, theta2, theta3]` in degrees. Leg index 0=FL, 1=FR, 2=RL, 3=RR.
  Frame is relative to the **hip joint** and is **REP-103 right-handed**:
  **+x forward, +y LEFT, +z up**. y is a body direction, the same for all
  four legs — *not* a per-leg "outboard" one — so outboard is +y on FL/RL
  and −y on FR/RR. Unreachable targets are projected/clamped, never raised.
  **Each theta is a right-hand-rule rotation about a fixed body axis**, the
  same axis on both sides (so it maps straight onto a URDF):
  `theta1` hip_aa about **+x** (0 = hip link horizontal, foot straight down
  at |y|=L1; wider stance is **+** on the left legs, **−** on the right);
  `theta2` hip_fe about **+y**, 0 = thigh straight down, **backward
  positive**; `theta3` knee about **+y** relative to the thigh, 0 = leg
  straight, structurally **≤ 0** (knees-back build, so the shin only folds
  forward), reaching −180 at a full fold.
  This replaced a left-handed frame (y positive to the *right*) in which
  `theta2` counted forward as positive while `theta3` counted forward as
  negative. The rewrite flipped `theta1` and `theta2`; `theta3` was already
  right. `MOTOR_DIRS` for hip_aa and hip_fe flipped to match, so the
  physical robot and `CALIB_OFFSETS` are **unchanged** — no re-homing.
- `servo_driver.py` — `ServoDriver`, the ROS-free replacement for the old
  `hardware_node`. Owns the bus and the degrees↔steps conversion (safe-range
  clamp → motor direction → calibration offset → steps). Context manager;
  `__exit__` torque-disables. Round-robin `poll_one()` refreshes one servo
  per tick to stay within the 50Hz budget.
  **`params.SERVO_SPEED = 0` means UNLIMITED**, not stopped (it was
  `servo_driver.DEFAULT_SPEED` before moving into params). It was 1000, which
  clamped every joint below what a 1.5Hz trot needs — the robot jittered in
  place instead of walking. Don't raise it to "smooth" anything; a limit is
  what caused the jitter.
- `feetech/` — raw STS3215 serial protocol, **lowercase** (it was `Feetech/`).
  Don't bypass it. `bus_direction.py` owns who is currently driving the
  half-duplex wire: `NullDirection` (USB adapter, hardware auto-direction) vs
  `GpioDirection` (PCB, GPIO4 drives the buffer's OE). `port_handler.py`
  sequences the turnaround — take bus → write → `tcdrain` → optional
  `tx_tail_us` guard → release → **swallow the echo**. The protocol layer
  above is transport-agnostic and identical for both; only PortHandler knows
  which cable is in. `cli.py` is `python3 -m qbi_hardware.feetech.cli`.
- `imu/` — `bno085.py` (driver) + `qbi_imu_view.py` (the readout script).
  `imu_mounting.json` is written here by `--level` and is gitignored.

### `qbi_hardware` — gait
- `gait_engine.py` — `GaitEngine.update(dt)` returns 4 `(x, y, z)` foot
  targets in the IK's hip frame. Gaits are defined by `phases` + `duty` +
  `freq`. Two gaits only — `gait_schedule()` raises on anything else, and
  `bound` is gone: `walk` (4-beat crawl, `WALK_DUTY` 0.85, ONE foot up at a
  time so there is always a support triangle) and `trot` (diagonal pairs,
  duty 0.5, only ever a support *line* — it rocks, see `GAIT`). `walk` is
  the default and the one everything is tuned for. Differential steering via
  `stride_for_leg()`. Pure math — no I/O, fully unit-testable.
  The swing is a **cycloid**: a cubic Hermite in travel that enters and
  leaves at the stance's own speed, plus a raised-cosine arc that leaves and
  meets the ground at rest. Both halves matter — the earlier linear/half-sine
  pair stepped the foot's velocity at liftoff and touchdown, demanding
  5400–15600 °/s² of the knee against a ceiling near 1000, which is what
  bowed the foot path. `test_the_foot_does_not_jerk_at_liftoff_or_touchdown`
  pins it.
  There is no `qbi_controller/` package any more — the gait engine lives in
  `qbi_hardware/`, and the script that drives it lives in `qbi_behavior/`.
  `set_command(stride, turn, strafe)` — **mind the signs, they do not all
  agree.** `strafe` is +1 for LEFT, following the module's own +y-is-left
  frame; `turn` is +1 for RIGHT, which is a *negative* yaw rate, and is left
  that way only because both vision behaviors steer through it. `stride` and
  `strafe` are mm; **`turn` is DEGREES of body yaw per step cycle**
  (`MAX_TURN_DEG`), stored internally as radians.
- `stride_vector_for_leg()` + `_build_turn_levers()` — **turning is a real
  rotation, not skid steer.** Each leg gets an `(x, y)` step vector, and the
  turn's contribution is *tangential* to the circle the feet sweep. The three
  commands superpose as plain vectors, so a diagonal walk and a curved path
  both fall out for free with no special case.
  It used to be a fore/aft differential only — left legs longer, right legs
  shorter — which is **~50° off the tangent at every foot**, with the missing
  lateral part being the *bigger* half. The ground absorbed it as scrub.
  The tangent is a fixed angle per leg (`atan2(L/2, W/2 + stance_width)`,
  mirrored by **diagonal** pair: FL/RR one way, FR/RL the other) because the
  radius is fixed — "tangent to one circle" and "a fixed stroke angle per
  leg" are the same instruction. It is **derived, not hardcoded**, so it
  tracks the chassis: 49.7° at `BODY_WIDTH_MM` 73, exactly 45° at 101.
  `TURN_STROKE_ANGLE_DEG` pins it for hand-tuning; expect scrub proportional
  to how far off the derived value you go.
  The turn centre is the footprint centre, which *is* the CoM because
  `STANCE_X_OFFSET_MM` tracks `COM_OFFSET_MM[0]` — so all four feet share one
  radius and a spin happens about the robot's middle. Decouple those two and
  the robot spins off-centre.
  **No toe-out is possible**: `JOINT_TYPES` is hip_aa (roll about x), hip_fe
  and knee (both pitch about y). There is no hip YAW joint, so a leg's swing
  plane always contains the fore/aft axis and cannot be aimed along its arc.
  Lateral foot motion comes from hip_aa either way.
  `march_in_place` (`params.MARCH_IN_PLACE`, **off**) — whether the legs keep
  cycling while standing with nothing commanded. That was a TUNING aid for
  the sync/acceleration work and is done; `qbi_keyboard_teleop` turns it back
  on, everything else stands still. It is a fade, not a switch: `_march`
  ramps the step arc (and the sideways lean) in and out with the stride's own
  smoothing, so a foot already airborne when the stick centres is set down
  rather than dropped.
- `gait_engine.body_pose_targets()` — the **static gestures**: rotate the
  chassis (roll/pitch/yaw) while the feet stay planted. `p' = Rᵀ·f − h`,
  using `params.HIP_ORIGINS_MM` to get every foot into one body frame and
  back. **Rᵀ, not R** — it rotates the frame, not the points, and using R
  tilts the robot the wrong way while still looking plausible on some
  joints. Limits (`MAX_BODY_ROLL/PITCH/YAW_DEG`, now `(8, 3, 8)`) are sized
  by the *combined* envelope, not per axis: each axis alone could go much
  further, but a stick in a corner commands all three at once. Pitch is the
  tight one — nose-down raises the rear hips whose feet already plant 55mm
  ahead of them, which runs into `hip_fe >= 0`. That 55mm is why the
  envelope is as small as it is; see `COM_OFFSET_MM`.

### `qbi_vision`
- `camera.py` — GStreamer `libcamerasrc` via OpenCV, background thread that
  always keeps only the newest frame. `open()` discards frames for ~0.8s
  first: the IMX708's auto-exposure starts fully closed, so frame #1 is
  black. Auto-loads a saved calibration, rescaling K if the capture
  resolution differs from the calibrated one.
- `detector.py` — YOLOv8 filtered to COCO class 0. Thread-capped (default 2)
  so the gait loop keeps cores.
- `tracker.py` — deliberately *not* general multi-object tracking. Locks one
  person, prefers the nearest detection to last frame's position (so a
  passer-by can't steal the lock by being bigger), coasts through brief
  occlusions.
- `geometry.py` — bbox → **bearing** (reliable) + **closeness** (a proxy,
  bbox height / frame height). Deliberately not metres.
- `webstream.py` — stdlib MJPEG server. The Pi is headless over SSH, so
  `cv2.imshow` usually has nowhere to draw.
- `config/camera_intrinsics.yaml` — written by
  `qbi_factory_setup/qbi_calibrate_camera.py` and read by `camera.py`. The
  writer moved to `qbi_factory_setup`; the **file stayed here**, because the
  reader is what needs it at runtime.

### `qbi_monitor` — safety supervision
Composed into the controller in-process (no daemon, no IPC) and called once
per tick. Detectors are pure logic fed plain numbers, so the whole system is
testable without a robot.

**Scope: servos and the battery pack only.** `fall_detector.py` and
`stuck_detector.py` were deleted (2026-08-16) as overkill for the robot's
current use — do not reintroduce them or an `imu=`/`gait=` argument to
`SafetyMonitor`. Nothing acts on attitude any more: a robot on its side will
keep trying to walk until a servo overheats or you stop it. The IMU is still
read, but purely as telemetry for the status line.

- `safety.py` — `SafetyMonitor` + the fault state machine. **Policy: any
  fault kills torque immediately** (no crouch, no controlled descent),
  announces over the speaker, waits 60s, retries. Retry is *guarded* on the
  servos having actually cooled below their warn threshold, and capped at 3
  attempts. `_resume_after_fault()` in `qbi_controller_teleop` re-enables at
  the servos' MEASURED positions, never the stale goal, so nothing snaps.
  `SafetyMonitor.update()` takes no arguments but `now`.
- `battery.py` — 3-minute polling, warn at 20%, **terminal halt at 10%**.
  Battery-critical is the one fault that never retries: waking every 60s to
  brown out again would drag the 2S pack below 6.0V. Thresholds require
  several consecutive reads because voltage sags under load.
- `servo_health.py` — temperature (from each servo's own
  `Max_Temperature_Limit`), fault flags, and bus dropouts. The last one
  matters: `poll_one()` swallows read errors, so a loose connector otherwise
  just makes one leg quietly stop moving. This is now the *only* thing that
  can trip a non-battery fault.
- `voice.py` — finds the USB speaker **by name** in `/proc/asound/cards`.
  ALSA's default here is HDMI, which is where the bark was silently going.
  Playback is fire-and-forget; `say_and_wait()` only for terminal messages.
  Nothing generates speech: drop your own `sounds/voice/<name>.wav` in.
  Without audio the alerts just print, and nothing breaks.
- `qbi_check_battery.py` — standalone diagnostic.

### `qbi_behavior`
- `qbi_controller_teleop.py` — **the script that makes the robot move.**
  Fixed 50Hz loop: input → gait → IK → bus. `RobotController` is also the
  reusable class both behaviors drive. Pad map: left stick walks and
  strafes, right stick X turns, CROSS stand/sit, CIRCLE bark (one press, one bark),
  OPTIONS quit. **Hold L2 for the static gestures** — the sticks then tilt
  and yaw the body and locomotion is forced to zero, because the pose
  envelope is sized assuming no stride. `_read_input()` is the ONE place
  sticks are converted to body axes; every sign is spelled out there and
  pinned by tests, because getting one backwards reads as a mechanical
  fault, not a mapping one. The legs do **not** march in place here — a
  standing robot with the sticks centred is still.
  `main(argv, input_handler, defaults)` — `defaults` feeds
  `parser.set_defaults()`, so a wrapper script can change what a flag
  defaults to and the command line can still override it.
- `qbi_keyboard_teleop.py` — the same controller with stdin shaped like a
  gamepad, so a bad motion can be blamed on (or cleared of) the pad. WASD
  translates, `z`/`c` turns, `ijkl`/`uo` are the gestures (they imply L2,
  since a terminal cannot report a held modifier). Momentary: a key is
  "down" while auto-repeat keeps arriving. **Marching in place is ON here**
  (`defaults={"march_in_place": True}`) — this is the bench tool the
  foot-lift tuning is done from.
- `RobotController.ramp_from_measured()` — because servos run unlimited, the
  first command after torque-on would otherwise snap across the gap between
  the robot's real pose and the gait's. The ramp reads measured positions,
  commands those first, then steps to the gait pose with each joint moving
  at most `MAX_RAMP_STEP_DEG` per command. Called automatically by `run()`.
- `joystick_handler.py` — evdev gamepad reader on a background thread. Axis
  ranges come from the driver's `absinfo`, because the same DualShock 4
  reports sticks as 0..255 on some drivers and -32768..32767 on others.
- `vision_source.py` — runs camera+detector+tracker on a background thread at
  ~8Hz so the 50Hz gait loop never blocks on 100ms+ inference.
- `qbi_looking_for_person.py` — sweep-and-scan search; exits 0 on finding
  someone, so it composes with `&&`.
- `qbi_following_person.py` — proportional turn-and-approach on bearing and
  closeness, with a lost-target grace period. Optional bark.

### `qbi_eyes` — animated OLED eyes
One process (`qbi_eyes.py`, eventually started at boot) owns both panels;
everything else sends it one-line commands. **Stdlib only** — no PIL, no
numpy, nothing to pip install — and cheap: measured **0.15% of one core**
idling (blinks + glances) and **0.5%** with a mood change + blink every
1.3 s, 14 MB RSS, at `nice 10`.

- `renderer.py` — one eye is **128 rows of 64-bit ints**, every shape a run
  of set bits. The outline is a superellipse (`EYE_ROUNDNESS`: 2 = oval,
  3 = potato, 4 = rounded rectangle). The top lid is a tilted **arch**
  (`LID_BEND`), not a line. **No hard corners**: the white is drawn
  `SMOOTH_PX` smaller and grown back by bit-shift dilation (a morphological
  opening), which rounds every place a lid meets the outline. That costs
  ~0.5 ms a frame, so the white is `lru_cache`d — a glance, where only the
  pupil moves, is ~0.06 ms. A shut eye skips the smoothing so it stays a
  line. Portrait canvas 64x128, drawn as seen from the FRONT.
  **Canvas +x = your right = the robot's LEFT** (the REP-103 +y), so
  `gaze_x +1` / `look 1 0` sends both pupils to the robot's left. Lid slant
  is measured *outward*, so one mood mirrors between the eyes — but **gaze
  is not mirrored**: mirroring the image would make the pupils cross.
  Both are pinned by tests.
- `ssd1306.py` — the driver, straight to `/dev/i2c-N` (`os` + `fcntl`).
  Portrait row y *is* chip column y, so packing is a join and 8 slices.
  Orientation is done by the chip (segment remap / COM scan):
  `EYES_PANELS[eye]["pins"]` is the side the header is on, seen from the
  front — `"left"` is **confirmed upright** on the real panel. It sends only
  the changed windows, in 128-byte writes so the IMU can get a word in,
  exposes `.available`, and re-inits itself after a write error.
- `eye_shape.py` (the 8 numbers per eye), `moods.py`, `gestures.py` —
  **adding a mood or a gesture is one dict entry**; its `--<mood>` flag,
  `--play <gesture>` and socket command appear on their own. Gestures are
  `(seconds, overrides)` keyframes on top of the mood, ending on `{}`.
- `animator.py` — every change is an eased, time-based tween from the
  current pose, so a slow bus drops frames, never speed. **Resting eyes
  render nothing**: `step()` returns how long to sleep, and waiting on the
  socket is the sleep.
- `idle_life.py` — blink every 2–6 s (15% doubles), glance every 1.5–5 s,
  an idle gesture every 20–60 s. An external `look` pauses the wandering
  for 3 s; blinking never pauses.
- `command_link.py` — Linux **abstract** UNIX datagram socket
  (`params.EYES_SOCKET`, no file). `EyesClient.send()` is non-blocking and
  returns False when no eyes are running, so it is safe from the 50Hz loop.
  Commands: a mood, a gesture, `look X Y`, `center`.
- `qbi_eyes.py` — with no flags it runs the eyes. Run it again while they
  are up and it **forwards** `--<mood>` / `--play` / `--look` to the running
  process and exits. `--ascii` draws in the terminal (no panel), plus
  `--demo`, `--still`, `--test-pattern` (arrow UP + bar on the robot's left;
  run it for every new panel). SIGTERM closes the eyes and turns the panels
  off — an SSD1306 otherwise holds its last frame forever.
- **I2C at 100 kHz is the bottleneck, not the CPU.** A glance costs ~9 ms a
  frame, but a blink frame is up to 840 bytes = ~76 ms *per panel*, so with
  two panels a blink gets choppy (still the right length — tweens are
  time-based). `dtparam=i2c_arm_baudrate=400000` in
  `/boot/firmware/config.txt` would cut that 4x; not applied, because it
  changes the IMU's bus too.
- **Burn-in**: SSD1306s burn in on static white, hence the moderate
  `EYES_CONTRAST`. A sleep mode is the natural next mitigation.
- **Not done yet.** *Boot service*: `python3 -m qbi_eyes.qbi_eyes` from the
  repo root, `Restart=always`. `/dev/i2c-1` is `root:dialout` and the user
  is not in `dialout` — it opens today only through the login session's
  ACL, which a boot service will not have. *Behavior hooks*: nothing sends
  commands yet (natural ones: follow → `look <bearing>`, bark → `angry`,
  search → `look_around`, lost target → `confused`).

### `qbi_dev_tests` — every test and bench probe
Hardware-free (run these before landing anything): `test_monitor.py`,
`test_gait_engine.py`, `test_controller.py`, `test_behaviors.py`,
`test_bus_direction.py`, `test_ik_math.py`, `test_keyboard_teleop.py`,
`test_eyes.py`.

Need a robot: `test_uart_bus.py` (bus bring-up and tuning; `--gpio-only`
works with no servos), `test_reply_on_wire.py`, `test_servos_hear_us.py`,
`sweep_servo.py`, `hold_gpio4.py`, `test_joystick.py`,
`test_controller_stability_probe.py`.

The critical hardware-free test is `test_gait_engine.test_all_gaits_stay_in_safe_range`,
which sweeps every gait × stride × turn × height through the IK and asserts
nothing exceeds the safe ranges. **Run it after any gait change.**

## Conventions
- **Units**: degrees over module boundaries and IK output; millimetres for IK
  input/geometry; steps (0-4095, center 2048) only inside `ServoDriver` and
  the `feetech` layer.
- **Joint order**: `fl_hip_aa, fl_hip_fe, fl_knee, fr_*, rl_*, rr_*` — FL,
  FR, RL, RR; hip abduction/adduction, hip flex/extend, knee.
- **Leg indices**: 0=FL, 1=FR, 2=RL, 3=RR everywhere.
- **Runnable scripts are named `qbi_*.py`**, live at their package's top
  level, and have an `argparse` CLI plus a `main(argv=None)`. Tests are the
  exception: `test_*.py`, and they all live in `qbi_dev_tests/`.
- **Anything that can move the robot defaults to a dry run**; `--hardware`
  is opt-in. Preserve this.
- **`--hardware` also brings up the IMU and the safety monitor.** The IMU is
  telemetry only now (nothing in the monitor reads it), so `--no-imu` costs
  visibility, not protection. `--no-safety` opts out of the monitor.
- Drivers that talk to absent hardware **do not raise on construction** —
  they expose `.available` instead, so the rest of the stack stays runnable
  on a half-built robot.

## Python environment — fragile, read before touching
Vision deps are installed to `~/.local` via `pip --break-system-packages`,
**deliberately layered on top of the system OpenCV and numpy**:

- **System OpenCV 4.6.0** (`python3-opencv`) is the only build with
  GStreamer, which the camera pipeline requires. `pip install ultralytics`
  pulls `opencv-python` (GStreamer: NO), which shadows it and breaks the
  camera with no obvious error. If that happens:
  `pip3 uninstall -y --break-system-packages opencv-python`.
- **System numpy 1.26.4** must stay. Ultralytics pulls numpy 2.x, which the
  system OpenCV cannot import against (compiled for 1.x). torch 2.13.0+cpu
  and ultralytics 8.4 both work fine on 1.26.
- **torch must be the CPU build.** Plain `pip install ultralytics` resolves
  to the CUDA variant and downloads ~1.1GB of NVIDIA wheels that are useless
  on a Pi and nearly fill the SD card. Install from
  `--index-url https://download.pytorch.org/whl/cpu` first.

Sanity check after any pip operation:
```
python3 -c "import cv2, numpy; print(cv2.__version__, numpy.__version__)"
# want 4.6.0 1.26.4, and GStreamer YES in cv2.getBuildInformation()
```

## Measured performance (Pi 5, YOLOv8n @ 320px, 2 threads)
With detection and the gait loop running **concurrently**: camera 29.7 fps,
inference ~110ms/frame (~9 fps ceiling), control loop 50.00Hz with **0 missed
deadlines over 400 ticks**. The 2-thread cap is what buys that — re-measure
the control loop before raising it.

## Known issues / gaps
- **Servo bus reads are blocked by a hardware level problem (as of
  2026-08-14).** Diagnosed end to end: the loopback echo is perfect and a
  broadcast torque pulse stiffens all 12 legs (`qbi_dev_tests/
  test_servos_hear_us.py`), so the servos hear us and are surely replying --
  but their replies reach the Pi under the RP1's input thresholds. Replies
  are CONFIRMED present on the wire (flood A/B on the meter: 2.57V pinging a
  real id vs 3.09V pinging a ghost, repeatable) -- the fault is 100% on the
  receive side. Also fixed along the way: tcdrain returns ~3ms late on the
  PL011, so the bus release is now timed from the packet's wire time
  (port_handler.py), and Return_Delay_Time=250 / Response_Status_Level=1
  were written blind to all servos (EEPROM unlock/relock). The servos' internal pull-ups only reach ~3V (stiff, ~0.5k
  combined at 12 servos), and the PCB's 1k/2k RX divider both loads the line
  and divides that marginal high by 2/3. A 2k pull-up to 5V is already
  tacked on (line ~2.9V). Pending rework: R1/R2 -> 4.7k/8.2k and the 2.2k
  paralleled onto the 2k pull-up (~1k total -> ~2.2V at the Pi). Until the rework, the robot
  runs on the **USB adapter** (SERIAL_PORT is /dev/ttyUSB0 again; verified
  12/12 servos, 100% reliability, 4ms/tick = 20% of the 50Hz budget). The
  blind EEPROM writes from the deaf period all landed (Return_Delay=250,
  Response_Status_Level=1 confirmed by readback). Longer term (PCB v2): run the bus at 3.3V (LVC126 @ 3V3, no
  divider, pull-up to 3.3V) and move OE to GPIO17/RTS for kernel-timed
  direction.
- **Camera not calibrated yet** — intrinsics are FOV-estimated (94.2°
  horizontal from the 102° diagonal spec). Run `qbi_factory_setup.qbi_calibrate_camera` before
  trusting anything metric.
- **All four legs have now been homed** -- `CALIB_OFFSETS` and `MOTOR_DIRS`
  in `qbi_robot_parameters.py` hold solved values for all 12 joints (no
  longer the inherited zeros). Re-run
  `qbi_factory_setup/qbi_homing_procedure.py --legs <LEG>` after any servo
  or horn swap. That script solves **calib_offset
  only** — `MOTOR_DIRS` is taken as known and never written, because a
  two-pose measurement cannot resolve motor_dir for the knee (its hardstop
  and zero pose are ~180deg apart, and +180 ≡ -180 mod 360).
- **`MOTOR_DIRS` is the single source of truth for joint direction**, and
  that holds only because the servos are polarity-uniform: all 12 read
  Phase=12, and every one of their EEPROM registers is identical.
  **Re-check with `python3 qbi_dev_tests/test_servo_registers.py --audit`**
  (the rewrite of the deleted `audit_servo_eeprom.py`) — it flags any
  register that differs between servos. Homing trusts `MOTOR_DIRS` rather
  than solving it, so if a leg calibrates with a large two-estimate
  disagreement, a wrong entry there is a prime suspect.
- **Two servo registers are deliberately NOT at factory**, and they live in
  the servos' own EEPROM rather than in this repo:
  `Maximum_Acceleration` **120** (factory 50) and `Maximum_Velocity_Limit`
  **80** (factory 68). Both confirmed to survive a power cycle.
  `params.SERVO_TUNED_REGISTERS` records the wanted and factory values, and
  the plain `test_servo_registers.py` run checks the robot against it —
  **run it after any servo swap**, because a replacement arrives at the
  factory value and nothing else in the stack notices.
  `Maximum_Acceleration` is what gates gait speed: it is a *ceiling* on the
  SRAM `Acceleration` register, the factory 50 already sat at that ceiling
  (so sweeping reg 41 does nothing), and raising it took `WALK_FREQ` from
  0.25 to 0.5. `Maximum_Velocity_Limit` was measured to make **no**
  difference — these moves are acceleration-limited end to end and never
  reach a cruise velocity.
- **hip_aa's *hardstop targets* mirror between sides, hip_fe's and knee's
  do not.** The homing script flips hip_aa's targets for FR/RR
  (`hardstop_mirrors_between_sides()`). Note what mirrors: not the angle
  convention — that is one right-handed frame for the whole robot — but the
  hardstop's physical *location*, because hip_aa's stops sit at the
  wide/narrow stance extremes and "outboard" points opposite ways on the two
  sides. hip_fe and knee swing fore/aft, which both sides agree on.
- `THIGH_MM`/`SHIN_MM` (90/103) are not re-measured for the current leg
  build. Doesn't affect calibration, does affect IK accuracy when walking.
- **`COM_OFFSET_MM[0]` is hand-tuned, not measured.** It is +55 (feet plant
  55mm *forward* of the hips, via `STANCE_X_OFFSET_MM`), while the two
  recorded measurements say −18 (CAD) and −3.2 (kitchen scales, the
  procedure in `test_controller_stability_probe.py`). Both predate the
  current build. It is load-bearing — it sets where the whole support
  polygon sits, and it is what shrank the body-pose envelope to (8, 3, 8) —
  so re-run the scales before chasing any fore/aft tipping.
- **The body-pose gestures are subtle now.** `MAX_BODY_ROLL/PITCH/YAW_DEG`
  are (8, 3, 8), re-solved against the +55 stance offset. Pitch is nearly
  gone because `hip_fe`'s lower bound of 0 is a judgment call rather than a
  measured hardstop; measuring how far it may really go negative is what
  buys the bow back.
- No obstacle avoidance. The follow behavior will walk into furniture.
- Battery monitoring reads servo supply voltage as a proxy; there's no
  dedicated sense line, and the reading sags under load.
- Behaviors don't auto-switch — `--search-first` chains them manually.
- **No fall, tip-over or stuck detection** (removed 2026-08-16). A robot
  that goes over keeps trying to walk until a servo overheats. Deliberate —
  don't add it back without being asked.
- **All eight hardware-free suites pass** (189 tests). The previously noted
  `test_body_only_changes_sides_with_all_four_feet_down` failure is gone.
  Note it also passes *vacuously* whenever `BODY_SHIFT_Y_MM` is 0, since
  then the body never shifts at all — so a green run of that one only means
  something while the shift is switched on.

## Working on this repo
- Run everything from the repo root.
- Before any gait/IK/behavior/safety/bus change lands, run the eight
  hardware-free suites (189 tests) — all fast, none need a robot, camera, or
  IMU:
  `python3 qbi_dev_tests/test_monitor.py`,
  `python3 qbi_dev_tests/test_gait_engine.py`,
  `python3 qbi_dev_tests/test_controller.py`,
  `python3 qbi_dev_tests/test_behaviors.py`,
  `python3 qbi_dev_tests/test_bus_direction.py`,
  `python3 qbi_dev_tests/test_ik_math.py`,
  `python3 qbi_dev_tests/test_keyboard_teleop.py`,
  `python3 qbi_dev_tests/test_eyes.py`.
- `python3 qbi_dev_tests/test_uart_bus.py` brings up and tunes the servo
  bus; `--gpio-only` works with no servos attached.
- **A new test goes in `qbi_dev_tests/`**, named `test_*.py`, run by path,
  self-contained with `sys.path.insert(0, str(Path(__file__).resolve().parent.parent))`
  at the top so it can import the packages from the repo root.
- First hardware run of anything new: hold the robot off the ground.
- Closing `ServoDriver` torque-disables all servos — the robot **drops**.
  `RobotController.sit_and_stop()` lowers it first.
