# QBi — Quadruped Robot

## Mission
QBi is a 12-DOF quadruped robot. Goal: walk around autonomously in a simple
manner, detect humans via camera, follow them, and bark. Primary use case is
harmless mischief (startling the household). Keep the tone in mind when
prioritizing features — reliability of "detect human → follow → bark" matters
more than polish elsewhere.

## Hardware
- **Actuators**: 12x FeeTech STS3215 7.4V smart servos, serial bus protocol
  (not PWM). Currently wired via USB-serial at `/dev/ttyUSB0`, 1,000,000 baud.
- **Compute**: Raspberry Pi 5.
- **Vision**: Arducam Raspberry Pi Camera Module 3 Wide (CSI/libcamera, not
  RealSense — see Known Issues).
- **Audio out**: USB speaker.
- **Custom PCB**: user will provide a KiCad project later, for power
  delivery, fusing, and a 9-axis IMU that mounts on the PCB. No IMU code
  exists yet anywhere in this repo — it's planned, not implemented.

## Repo layout
This is a ROS2 (ament_python) workspace living in `QBi_Core/`.

```
QBi_Core/
├── sounds/                    # mp3s: dog-bark.mp3 (used), duck-quack/fahhh/thud (unused, spare)
├── yolov8n.pt                 # stock Ultralytics YOLOv8-nano weights, committed to git
└── src/
    ├── qbi_controller/        # early demo node, largely superseded (see below)
    ├── qbi_hardware/          # servo driver, IK, gait nodes — the real control stack
    ├── qbi_monitor/           # battery/estop monitor + OLED dashboard
    ├── YOLO_stream_bark_test/ # standalone (non-ROS) camera+YOLO+bark demo script
    └── realsense-ros/         # dead: orphaned empty gitlink, unused, safe to remove
```

### `qbi_hardware` (the core package)
- `hardware_node.py` — `FeetechDriver` class implements the raw STS3215
  serial protocol (sync write to Goal Position @ addr 0x2A, read Present
  Position/Load/Voltage/Temp @ addr 0x38). `HardwareNode` ROS node: 12 servo
  IDs (1-12), joint names `{fl,fr,rl,rr}_{hip_aa,hip_fe,knee}`, hardcoded
  per-motor `calib_offsets`/`motor_dirs` (physically calibrated for this
  specific robot — don't regenerate generically). Subscribes
  `/qbi/joint_commands` (Float64MultiArray, 12 elements, degrees), publishes
  `/qbi/joint_states` (JointState @ 50Hz, round-robin polls 1 motor/tick to
  keep the bus fast enough). On shutdown, torque-disables all servos safely.
- `ik_solver.py` — `QBiKinematics`: analytic 3-DOF leg IK. Robot dims (mm):
  body L=170, W=85, hip link L1=42, thigh L2=80, shin L3=106.
- Gait/demo nodes (all publish to `/qbi/joint_commands` via IK @ 50Hz):
  `marching_node.py` (in-place trot), `pushup_node.py`, `wide_stance.py`.
- `walking_node.py` — most developed gait node. Subscribes `/joy`
  (sensor_msgs/Joy): left stick Y = stride, right stick X = turn, button 0
  (PS4 "X") toggles stand/sit. Differential steering
  (`stride_left/right = stride ∓ turn`), smoothed target blending, dynamic
  step height scaled by speed. This is the node to build actual walking on.
- `relax.py`, `lock_eeprom.py`, `calm_down.py` — standalone CLI utility
  scripts (not ROS nodes, not setup.py entry points except `relax`).
  `calm_down.py`'s "lower P gain" logic is currently a no-op bug
  (`p * 1` — multiplier never actually applied).
- Launch: `teleop.launch.py` brings up `joy_node` + `walking_node` +
  `hardware_node`. No camera/IMU/vision nodes launched anywhere yet.

### `qbi_controller`
- `controller_node.py` — early demo ("breathing" sine motion) publishing a
  **3-element** array while `hardware_node` expects 12. Inconsistent/stale,
  effectively superseded by `qbi_hardware`'s gait nodes. Treat as legacy
  unless told otherwise.

### `qbi_monitor`
- `monitor_node.py` — real ROS node: subscribes `/qbi/battery_voltage`
  (Float32), publishes `/qbi/estop` (Bool) if voltage < `MIN_VOLTAGE=6.8`.
  **Nothing currently publishes to `/qbi/battery_voltage`** — it's a stub
  waiting for a real source.
  `qbi_controller`'s estop subscriber also expects a 3-element safe pose,
  same mismatch as above.
- `battery_monitor.py` — standalone script (not a ROS node), reads real
  voltage off servo ID 1 (addr 0x3E) as a battery proxy, prints a CLI
  progress bar. Not wired into `monitor_node`'s topic — that's the gap to
  close to make estop-on-low-battery actually work.
- `qbi_dashboard.py` — standalone script driving a physical SSD1306 128x64
  I2C OLED (IP/CPU%/RAM%/temp), independent of ROS2.

### `YOLO_stream_bark_test` (vision + bark demo)
Not a ROS2 package — plain Python script, run manually in a venv, entirely
disconnected from the ROS2 side (no estop/joint integration yet). Current
pipeline:
1. Camera frames come from an external GStreamer pipeline
   (`libcamerasrc ! ... ! tcpserversink port=8888`, run manually beforehand),
   consumed via `cv2.VideoCapture("tcp://127.0.0.1:8888")`. Frame is flipped
   180° (camera mounted upside-down/reversed).
2. YOLOv8n inference per frame; COCO class 0 ("person") triggers bark logic
   with a 5s cooldown.
3. Bark playback: `mpg123 -a hw:0,0 <path>/dog-bark.mp3` via detached
   `os.system(... &)`.
4. Streams annotated MJPEG over Flask at `:5000/`.
- **Known path mismatch**: script hardcodes `~/qbi_genie/sounds/...` and a
  LAN IP (`10.0.0.189`) from wherever it was last deployed on the Pi — these
  won't match this repo's actual paths and will need updating per-deployment.
- This script is the seed for the "detect human → bark" feature but has no
  following/movement logic yet, and isn't integrated with `qbi_hardware`.

## Known issues / stubs (don't silently "fix" without asking — some are intentional tradeoffs, some are real gaps)
- `qbi_controller` 3-element vs `qbi_hardware` 12-element array mismatch.
- `/qbi/battery_voltage` has no publisher; estop-on-low-battery is dead code.
- `calm_down.py` PID adjustment is a no-op.
- `src/realsense-ros` is an orphaned, empty, unused gitlink (no
  `.gitmodules`) — leftover from evaluating RealSense before settling on the
  Arducam CSI camera. Safe to `git rm` if asked to clean up.
- No package has a real `<description>`/license in `package.xml` (still
  `TODO:` placeholders); no README at repo root.
- No custom unit tests anywhere — only unmodified ament boilerplate
  (copyright/flake8/pep257 checks).
- No IMU code yet (hardware isn't installed — comes with the future PCB).

## Roadmap toward the stated goal
Rough gap list from "current state" to "walks around, detects human, follows
it, barks":
1. Get `walking_node.py` actually moving the robot forward reliably (it's
   currently the most complete gait, teleop via joystick).
2. Bring the vision/YOLO pipeline into the ROS2 graph (a proper node instead
   of a standalone Flask script) so detection can drive motion commands.
3. Add a "follow" behavior: turn/walk toward detected person's bounding-box
   position instead of just triggering a bark.
4. Wire real battery voltage into `/qbi/battery_voltage` (adapt
   `battery_monitor.py`'s servo-voltage-read approach) so estop is real.
5. Once the PCB arrives: integrate 9-axis IMU (likely for balance/orientation
   feedback, not yet designed) and switch power/fusing to the custom board.
6. Resolve `qbi_controller` vs `qbi_hardware` array-length mismatch (retire
   or fix `qbi_controller`).

## Conventions observed in this repo
- ROS topics under `/qbi/*` namespace: `joint_commands`, `joint_states`,
  `estop`, `battery_voltage`.
- Joint order/names: `fl_hip_aa, fl_hip_fe, fl_knee, fr_hip_aa, fr_hip_fe,
  fr_knee, rl_hip_aa, rl_hip_fe, rl_knee, rr_hip_aa, rr_hip_fe, rr_knee`
  (FL, FR, RL, RR leg order; hip abduction/adduction, hip flex/extend, knee).
- Servo IDs 1-12 map 1:1 to the joint order above.
- Units: degrees over ROS topics/IK output; millimeters for IK
  input/geometry; steps (0-4095, center 2048) only inside `hardware_node`'s
  serial layer.
