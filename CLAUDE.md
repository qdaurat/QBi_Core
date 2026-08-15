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
  software owns the half-duplex turnaround — see `Feetech/bus_direction.py`.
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
  applied). Mounted upside-down, so frames are rotated 180 by default.
- **IMU**: BNO085 9-axis on the Pi's SDA/SCL header pins, I2C bus 1,
  address 0x4b (falls back to 0x4a). Installed and working. **Needs
  `qbi_imu.run_imu --level` run once with the robot standing flat** -- the
  board is not square to the chassis (bench measurement: 79 degrees off), so
  fall detection is nonsense until the mounting offsets are recorded.
- **Audio out**: USB speaker, ALSA **card 2** (`UACDemoV1.0`). Cards 0/1 are
  HDMI and there is no `~/.asoundrc`, so anything played without an explicit
  device goes to HDMI -- always resolve the card by name via
  `qbi_monitor.voice`.
- **Custom PCB**: user will provide a KiCad project later, for power
  delivery and fusing. The IMU is already wired to the header in the
  meantime.

## Repo layout
```
QBi_Core/
├── qbi_hardware/       servo bus, IK, geometry/calibration constants
├── qbi_controller/     gait engine, gamepad, run_controller.py
├── qbi_imu/            BNO085 driver + run_imu.py
├── qbi_vision/         camera, detection, tracking, calibration
├── qbi_behavior/       looking-for-person, following-person
├── qbi_monitor/        safety supervision, battery, voice alerts
├── qbi_factory_setup/  one-off servo ID assignment / homing
├── sounds/             dog-bark.mp3 (used) + spares
└── yolov8n.pt          stock YOLOv8-nano weights, committed
```

### `qbi_hardware` — the foundation
- `qbi_robot_parameters.py` — **the single source of truth** for serial
  config, link lengths, servo IDs, joint names, per-motor calibration
  offsets/directions, and per-joint-type safe ranges. Never hardcode any of
  these elsewhere; import from here. `STANDING_POSE_DEGS` /
  `STANDING_FOOT_XYZ` at the bottom are *derived*, not hand-tuned.
- `ik_solver.py` — `QBiKinematics.solve_leg_ik(x, y, z, leg_index)` returns
  `[theta1, theta2, theta3]` in degrees. Leg index 0=FL, 1=FR, 2=RL, 3=RR.
  Frame is relative to the **hip joint**: +x forward, +z up, y negative
  outboard for left legs and positive outboard for right legs. Unreachable
  targets are projected/clamped, never raised.
- `servo_driver.py` — `ServoDriver`, the ROS-free replacement for the old
  `hardware_node`. Owns the bus and the degrees↔steps conversion (safe-range
  clamp → motor direction → calibration offset → steps). Context manager;
  `__exit__` torque-disables. Round-robin `poll_one()` refreshes one servo
  per tick to stay within the 50Hz budget.
  **`DEFAULT_SPEED = 0` means UNLIMITED**, not stopped. It was 1000, which
  clamped every joint below what a 1.5Hz trot needs — the robot jittered in
  place instead of walking. Don't raise it to "smooth" anything; a limit is
  what caused the jitter.
- `Feetech/` — raw STS3215 serial protocol. Don't bypass it.
  `bus_direction.py` owns who is currently driving the half-duplex wire:
  `NullDirection` (USB adapter, hardware auto-direction) vs `GpioDirection`
  (PCB, GPIO4 drives the buffer's OE). `port_handler.py` sequences the
  turnaround — take bus → write → `tcdrain` → optional `tx_tail_us` guard →
  release → **swallow the echo**. The protocol layer above is transport-
  agnostic and identical for both; only PortHandler knows which cable is in.
  `test_bus_direction.py` — 15 tests against a fake serial + fake GPIO.
- `dev_test_scripts/` — hardware bench tests (need a robot) plus
  `test_ik_math.py`, which does not.

### `qbi_controller`
- `gait_engine.py` — `GaitEngine.update(dt)` returns 4 `(x, y, z)` foot
  targets in the IK's hip frame. Gaits are defined by `phases` + `duty` +
  `freq`: `trot` (diagonal pairs, duty 0.5), `walk` (4-beat, duty 0.75, three
  feet down), `bound` (front pair then rear pair). Differential steering via
  `stride_for_leg()`. Pure math — no I/O, fully unit-testable.
- `joystick_handler.py` — evdev gamepad reader on a background thread. Axis
  ranges come from the driver's `absinfo`, because the same DualShock 4
  reports sticks as 0..255 on some drivers and -32768..32767 on others.
- `run_controller.py` — **the script that makes the robot move.** Fixed 50Hz
  loop: input → gait → IK → bus. `RobotController` is also the reusable
  class the behaviors drive.
- `run_controller.ramp_from_measured()` — because servos run unlimited, the
  first command after torque-on would otherwise snap across the gap between
  the robot's real pose and the gait's. The ramp reads measured positions,
  commands those first, then steps to the gait pose with each joint moving
  at most `MAX_RAMP_STEP_DEG` per command. Called automatically by `run()`.
- `test_controller.py` — 11 hardware-free tests, mostly pinning that ramp
  down (it's a safety property otherwise only visible by watching a robot
  lurch).
- `test_gait_engine.py` — 14 hardware-free tests. The critical one is
  `test_all_gaits_stay_in_safe_range`, which sweeps every gait × stride ×
  turn × height through the IK and asserts nothing exceeds the safe ranges.
  **Run it after any gait change.**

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
- `calibrate_camera.py` — checkerboard calibration with coverage tracking.

### `qbi_monitor` — safety supervision
Composed into the controller in-process (no daemon, no IPC) and called once
per tick. Detectors are pure logic fed plain numbers, so the whole system is
testable without throwing the robot on the floor.

- `safety.py` — `SafetyMonitor` + the fault state machine. **Policy: any
  fault kills torque immediately** (no crouch, no controlled descent),
  announces over the speaker, waits 60s, retries. Retry is *guarded* on
  upright + still + cool, and capped at 3 attempts. `_resume_after_fault()`
  in run_controller re-enables at the servos' MEASURED positions, never the
  stale goal, so nothing snaps.
- `battery.py` — 3-minute polling, warn at 20%, **terminal halt at 10%**.
  Battery-critical is the one fault that never retries: waking every 60s to
  brown out again would drag the 2S pack below 6.0V. Thresholds require
  several consecutive reads because voltage sags under load.
- `fall_detector.py` — total tilt from vertical (`acos(cos roll·cos pitch)`,
  not roll/pitch separately), free-fall, impact. Every transition is
  debounced; a bound gait spikes tilt and must not trip it.
  `StillnessDetector` gates recovery on "nobody is holding the robot."
- `stuck_detector.py` — fuses servo overload flags (authoritative, fast) with
  commanded-vs-actual yaw and body motion (slower to confirm).
- `servo_health.py` — temperature (from each servo's own
  `Max_Temperature_Limit`), fault flags, and bus dropouts. The last one
  matters: `poll_one()` swallows read errors, so a loose connector otherwise
  just makes one leg quietly stop moving.
- `voice.py` — finds the USB speaker **by name** in `/proc/asound/cards`.
  ALSA's default here is HDMI, which is where the bark was silently going.
  Playback is fire-and-forget; `say_and_wait()` only for terminal messages.
- `make_voice_lines.py` — offline pico2wave generation into `sounds/voice/`
  (gitignored). Nothing runs TTS at runtime.
- `run_preflight.py` / `check_battery.py` — standalone diagnostics.
- `test_monitor.py` — 31 tests. The load-bearing ones: battery-critical never
  retries, retry blocked while fallen/held/hot, retries are finite.

### `qbi_behavior`
- `vision_source.py` — runs camera+detector+tracker on a background thread at
  ~8Hz so the 50Hz gait loop never blocks on 100ms+ inference.
- `qbi_looking_for_person.py` — sweep-and-scan search; exits 0 on finding
  someone, so it composes with `&&`.
- `qbi_following_person.py` — proportional turn-and-approach on bearing and
  closeness, with a lost-target grace period. Optional bark.
- `test_behaviors.py` — 16 hardware-free tests driving both behaviors from a
  stubbed vision source, so the steering/search logic is testable without a
  camera or a person.

## Conventions
- **Units**: degrees over module boundaries and IK output; millimetres for IK
  input/geometry; steps (0-4095, center 2048) only inside `ServoDriver` and
  the `Feetech` layer.
- **Joint order**: `fl_hip_aa, fl_hip_fe, fl_knee, fr_*, rl_*, rr_*` — FL,
  FR, RL, RR; hip abduction/adduction, hip flex/extend, knee.
- **Leg indices**: 0=FL, 1=FR, 2=RL, 3=RR everywhere.
- **Runnable scripts** are named `run_*.py` (or `qbi_*.py` for behaviors) and
  live at module top level with an `argparse` CLI and a `main(argv=None)`.
- **Anything that can move the robot defaults to a dry run**; `--hardware`
  is opt-in. Preserve this.
- **`--hardware` also brings up the IMU and the safety monitor.** That is
  deliberate -- fall detection needs the IMU, so any run that can move the
  robot gets it. `--no-imu` / `--no-safety` opt out.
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
  broadcast torque pulse stiffens all 12 legs (`dev_test_scripts/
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
  horizontal from the 102° diagonal spec). Run `calibrate_camera` before
  trusting anything metric.
- **All four legs have now been homed** -- `CALIB_OFFSETS` and `MOTOR_DIRS`
  in `qbi_robot_parameters.py` hold solved values for all 12 joints (no
  longer the inherited zeros). Re-run
  `qbi_factory_setup/QBi_homing_procedure.py --legs <LEG>` after any servo
  or horn swap. That script solves **calib_offset
  only** — `MOTOR_DIRS` is taken as known and never written, because a
  two-pose measurement cannot resolve motor_dir for the knee (its hardstop
  and zero pose are ~180deg apart, and +180 ≡ -180 mod 360).
- **`MOTOR_DIRS` is the single source of truth for joint direction**, and
  that holds only because the servos are polarity-uniform: all 12 read
  Phase=12, and every one of their 31 EEPROM registers is identical
  (verified 2026-08-14, `dev_test_scripts/audit_servo_eeprom.py`). Re-run
  that audit after a servo swap. Homing trusts `MOTOR_DIRS` rather than
  solving it, so if a leg calibrates with a large two-estimate disagreement,
  a wrong entry there is a prime suspect.
- **hip_aa mirrors between sides, hip_fe and knee do not.** The homing
  script flips hip_aa's hardstop targets for FR/RR. Anything else that
  hardcodes a hip_aa sign must do the same.
- `THIGH_MM`/`SHIN_MM` (90/101.7) are not re-measured for the current leg
  build. Doesn't affect calibration, does affect IK accuracy when walking.
- No obstacle avoidance. The follow behavior will walk into furniture.
- Battery monitoring reads servo supply voltage as a proxy; there's no
  dedicated sense line, and the reading sags under load.
- Behaviors don't auto-switch — `--search-first` chains them manually.
- `qbi_monitor/qbi_dashboard.py` (SSD1306 OLED) is standalone and untouched
  by the de-ROS work.

## Working on this repo
- Run everything from the repo root.
- Before any gait/IK/behavior/safety/bus change lands, run the six
  hardware-free suites (102 tests) — all fast, none need a robot, camera, or
  IMU:
  `python3 qbi_monitor/test_monitor.py`,
  `python3 qbi_controller/test_gait_engine.py`,
  `python3 qbi_controller/test_controller.py`,
  `python3 qbi_behavior/test_behaviors.py`,
  `python3 qbi_hardware/Feetech/test_bus_direction.py`,
  `python3 qbi_hardware/dev_test_scripts/test_ik_math.py`.
- `python3 qbi_hardware/dev_test_scripts/test_uart_bus.py` brings up and
  tunes the servo bus; `--gpio-only` works with no servos attached.
- `python3 -m qbi_monitor.run_preflight` checks every subsystem against real
  hardware and says which one is broken.
- First hardware run of anything new: hold the robot off the ground.
- Closing `ServoDriver` torque-disables all servos — the robot **drops**.
  `RobotController.sit_and_stop()` lowers it first.
