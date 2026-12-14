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
  (not PWM), at `params.BAUD_RATE` = **250 000 baud**. They were really at 1 Mbaud
  until 2026-12-05 (params had said 250k since 51ded98 without the servos
  following); all 12 were moved to 250k that day and verified (Baud_Rate 2,
  Lock 1, Return_Delay 250). 1M is reachable only with the release margin
  at about -10 us (window -15..0, measured), which is why 250k was chosen. Servo IDs are
  `11,12,13, 21,22,23, 31,32,33, 41,42,43` (leg x joint) — **not** 1-12.
- **Servo bus is the Pi's own UART through the QBi_PHAT V0 HAT**:
  `/dev/ttyAMA0` (GPIO14/15, `dtoverlay=uart0-pi5`, **no `,ctsrts`** — that
  would hand GPIO17 to the UART as RTS). The bus is 5 V (R25 10k pull-up, D4
  clamp). NXU0101 translators: **U8** drives Pi TX onto the bus while
  **BUS_DIR = GPIO17** (J1 pin 11, gpiochip4 `pinctrl-rp1`) is HIGH; **U9**
  passes the bus to Pi RX all the time. R22 holds BUS_DIR low at boot, so the
  bus starts released. Software owns the half-duplex turnaround — see
  `qbi_hardware/feetech/bus_direction.py`. Two consequences: the bus
  **echoes our own transmissions** back, and `/dev/ttyAMA0` must not carry a
  Linux serial console (already off on this robot: getty disabled,
  `console=serial0,115200` removed from `/boot/firmware/cmdline.txt`).
  The old USB adapter still works — `--port /dev/ttyUSB0` auto-detects and
  skips direction control entirely.
  V1 board (history): SN74AHCT126 with OE on GPIO4 and a 1k/2k RX divider,
  whose marginal receive levels kept the robot on the USB adapter.
- **Compute**: Raspberry Pi 5 (4 cores, 8GB), Ubuntu 24.04.
  Note it's Ubuntu, not Raspberry Pi OS: `python3-picamera2` has no apt
  candidate here, which is why vision uses GStreamer/libcamerasrc instead.
- **Vision**: Arducam Camera Module 3 Wide (IMX708). **On this robot it is
  on CAM1** (`dtoverlay=imx708,cam1`, `camera_auto_detect=1`; checked
  2026-12-12, the sensor binds on `/dev/media0`) -- an earlier setup used
  CAM0 with `camera_auto_detect=0`. Needs Raspberry Pi's libcamera
  (`v0.8.0+rpt20261104`, source in `~/third_party/libcamera`, installed in
  `~/.local/libcamera`): **run `source ~/.local/libcamera/env.sh` before anything
  that opens the camera**, or Ubuntu's 0.2.0 loads and finds no camera.
  On this robot it was built 2026-12-12 by `~/third_party/build_libcamera.sh`
  (log next to it; PiSP pipeline + GStreamer plugin only, ~10 min on 3
  cores); `camera.py` then reads 1280x720 at 29 fps.
  Frames are rotated **`params.CAMERA_ROTATE_DEG` = 270 clockwise** on top
  of libcamera's own **180**: the device tree gives the IMX708 `rotation =
  180`, and libcamera applies it. Frames read raw off the sensor (bypassing
  libcamera) need 90 instead -- that is how it was briefly set to 90 on
  2026-12-12. Every camera script defaults to that parameter.
- **IMU**: BNO085 9-axis on I2C bus 1 (Pi SDA/SCL), address 0x4b (falls
  back to 0x4a). On the PHAT it solders to the U7 header (VCC on pad 1, the
  end toward J4). **Fitted 2026-12-05**: `i2cdetect -y 1` shows 0x40
  (INA226) and 0x4b; first stream 0 errors in 161 reads, accel 9.11 m/s²
  along the sensor's +z, raw roll/pitch -4.2/+2.9 deg, so it now sits near
  square to the board (the 79 deg was the old bench mounting). Library:
  `adafruit-circuitpython-bno08x` (pip `--user --break-system-packages`;
  pulls no numpy/OpenCV). The driver does NOT use Blinka's `board`/`busio`
  -- on a Pi 5 under Ubuntu `import board` demands libgpiod v2 bindings --
  but its own `imu/linux_i2c.py` over `/dev/i2c-N` (`BNO085(bus=1)`).
  **Mounted backward**: the Pi's USB ports face the robot's BACK, and the
  sensor's +x/+y point back/right (z up), so `params.IMU_MOUNT_YAW_DEG =
  180` (2026-12-06). `bno085.py` rotates the quaternion, accel and gyro by
  it, so every sample is in the robot's REP-103 frame: nose down = pitch
  +, left side up = roll +. **`--level` was run** (2026-12-05) and
  `imu_mounting.json` converted to the 180 mount (offsets negated; the file
  records `mount_yaw_deg`, and a file from another mount is ignored with a
  warning). It reads roll ~0, pitch +0.4 standing. Re-run `--level` after
  changing the mount yaw. Nothing acts on attitude now (see `qbi_monitor`).
- **Audio out**: USB speaker. Was ALSA card 2 (`UACDemoV1.0`); **since
  2026-12-12 it is card 0, `Device` ("USB PnP Audio Device")**, found by
  `voice.py`'s name hints either way. `voice.py` plays through
  `mpg123 -o alsa -a plughw:N,0` -- without `-o alsa` mpg123 tries JACK and
  segfaults silently. Volume is at max (`Speaker Playback Volume` 1008).
  Before that: cards 0/1 were HDMI and there is no `~/.asoundrc`, so anything played without an explicit
  device goes to HDMI -- always resolve the card by name via
  `qbi_monitor.voice`.
- **Lidar**: SLAMTEC RPLidar C1 (model 0x41, firmware 1.02) at 460800 baud
  on the PHAT's **J9** header (1 = 5 V, 2 = lidar TX, 3 = lidar RX, 4 = GND),
  wired to **`/dev/ttyAMA4`** (`dtoverlay=uart4-pi5`, GPIO12/13, 470R in
  series, R28/R29) = **`params.LIDAR_PORT`, the default** of `RPLidarC1()`.
  5000 samples/s, ~10 turns/s, health good, 0 bad capsules (F3.1,
  2026-12-05). It stays there for good: the USB adapter (CP2102N) was only a
  preliminary test, and `find_port()` / `LIDAR_PORT_GLOB` were removed
  (2026-12-06). Its yaw on the robot (`LIDAR_YAW_OFFSET_DEG`) is not measured.
- **Eyes**: 2x 0.96" SSD1306 128x64 OLEDs (Hosyond, white), mounted
  **portrait**. Both ship at **0x3C**. *Before the PHAT* they shared I2C
  bus 1 with the IMU, so the second needed its address resistor moved to
  0x3D; only one was fitted (0x3C, the left eye). Bus 1 runs at **400 kHz**
  (`dtparam=i2c_arm_baudrate=400000` in config.txt, since 2026-11-16 — the
  default 100 kHz made blinks choppy; the BNO085 is rated for 400 kHz).
  `/dev/i2c-*` is `root:i2c` on this image; the user was added to `i2c`
  on 2026-12-05 (`dialout` does NOT grant I²C here).
  **On the PHAT each eye has its own bus, both at 0x3C** (no address
  resistor move needed): left eye **J10 → `i2c-0`** (GPIO0/1, J1 pins
  27/28, `dtoverlay=i2c0-pi5,baudrate=400000`), right eye **J11 → `i2c-3`**
  (GPIO6/7, J1 pins 31/26, `dtoverlay=i2c3-pi5,baudrate=400000`). Header
  order GND, VCC (3.3 V), SCL, SDA. `params.EYES_PANELS` carries each
  eye's `bus` (2026-12-06); **no panel is fitted on the PHAT yet**, so the
  per-bus setup and the right eye's `pins` are untested on hardware.
- **Custom PCB: QBi_PHAT V0** (board rev 11.17, 2026-12-03), a HAT on the
  Pi's 40-pin header. Docs: `QBi_PHAT_bringup_guide.pdf` (step-by-step checks,
  probe points TP1–TP5) and `QBi_PHAT_design_guide.pdf` (every part and its
  arithmetic).
  - **Power path**: 2S LiPo → XT30 **J2** (keyed, **no reverse-polarity
    protection**) → 10 A MINI fuse F1/F2 → VBAT → **Q2** (AO4407A high-side
    switch) → **VSYS** (servo rail, J4–J8 pin 2). D1 is a bidirectional TVS.
  - **On/off**: **U1 LTC2955** pushbutton controller drives Q2. Button on
    **J3** (1 GND, 2 LED−, 3 LED+ = 5 V, 4 PB_N). Short press: on (and an
    interrupt to the Pi, GPIO22). **Hold 5.3 s: hardware force-off** (C2 =
    1 µF). **Low-battery cut-off at VSYS ≈ 5.6 V** (KILL divider R5/R6,
    VSYS ÷ 7 against 0.80 V). **Pi power-off**: GPIO27 high (gpio-poweroff
    overlay) → Q3 pulls KILL low.
  - **5 V**: **U4 AP64500** buck, 575 kHz (R13), from VSYS → **+5V_HAT**
    5.09–5.20 V → Pi through J1 pins 2/4. **Never plug the Pi's USB-C supply
    in while the HAT is fitted** (the supplies fight; it back-feeds the
    servo rail through U4).
  - **Battery monitor**: **U3 INA226** at **0x40** on I2C bus 1, 2 mΩ shunt
    **R7** in the battery path, VBUS = VSYS. Alert → GPIO24.
  - **J1 signals**: GPIO14/15 servo TX/RX, **GPIO17 BUS_DIR**, GPIO22 button
    (`~INT`), **GPIO23 button LED** (via Q7, `gpio=23=op,dh` lights it at
    boot), GPIO24 INA226 alert, **GPIO27 PWR_OFF**, GPIO12/13 lidar UART,
    GPIO0/1 + GPIO6/7 eye I²C, GPIO2/3 main I²C (INA226, IMU).
  **No cutout above the Pi's fan** — decided 2026-11-14 from
  `qbi_dev_tests/test_thermal.py` (12 min of stress-ng on all 4 cores):
  open cutout +16.6 C over idle, covered +20.2 C (68.0 C steady, 70.5 C
  peak), same fan step either way, no throttling. ~3.5 C for the cutout,
  against ~15 C of headroom to the 85 C throttle. Re-run it if the PCB's
  regulators end up warming the same air.

## QBi_PHAT bring-up record (board #1, 2026-12-05)
**Bring-up of the board is finished (A–F, 2026-12-05).** R7 is staying as
it is (decided 2026-12-05): the INA226 current reads ~56% high, so correct
it in software when `battery.py` starts using it (see Known issues).
Following `QBi_PHAT_bringup_guide.pdf`. **Stages A–D passed** (visual,
unpowered meter checks, first power on the bench supply, hardware off paths).
Stage E (with the Pi), on the bench supply at 7.4 V:
- **E0 (OS setup)**, done for Ubuntu rather than Raspberry Pi OS:
  - config.txt `[all]` block appended: `uart0-pi5`, `uart4-pi5`,
    `gpio-poweroff,gpiopin=27`, `gpio=23=op,dh`, `usb_max_current_enable=1`,
    `i2c0-pi5,baudrate=400000`, `i2c3-pi5,baudrate=400000`. Comments sit on
    their own lines (config.txt doesn't reliably support same-line ones).
  - **`dtparam=spi=on` commented out**: SPI0's CE1 is GPIO7, the right
    eye's SCL. Ubuntu ships with it on; Raspberry Pi OS doesn't.
  - Serial console removed from ttyAMA0 (cmdline + getty). Backups:
    `/boot/firmware/{config,cmdline}.txt.pre-phat`.
  - EEPROM `PSU_MAX_CURRENT=5000`. Installed `i2c-tools`, `gpiod`,
    `python3-lgpio`; user added to `i2c`.
  - Result: `/dev/ttyAMA0` (servos), `/dev/ttyAMA4` (lidar), `i2c-0`, `i2c-1`,
    `i2c-3` all present; `/dev/ttyAMA10` is the Pi 5's debug connector.
- **E1** pass: `EXT5V_V` 5.113 V, `get_throttled` 0x0, J1 pin 2 = 5.10 V.
- **E2**: 0x40 present, maker ID 0x4954, battery voltage matches the meter.
  **E2.4 FAIL** (current 56% high, R7, see Known issues). **E2.2** pass
  once fitted (2026-12-05): 0x4b present.
- **E3** pass: button line GPIO22 1 → 0 when pressed, alert GPIO24 = 1,
  GPIO27 / J1 pin 13 = 0 V, LED driver Q7 checked with a 2.2k resistor in
  place of the LED (J3 pin 2: 5.1 V off, 0 V on). The LED itself is unchecked
  until the button harness arrives.
- **E4** pass: TP5 5.1 V released / 0.02 V TX low / 5.1 V TX high, GPIO15
  reads each one back.
- **E5** pass: `sudo poweroff` switches the whole board off (VSYS 0 V). So
  `gpio-poweroff` works on this Ubuntu kernel (the guide lists it as an
  open item).
- **F1** pass (2026-12-05): one servo answers over the PHAT once the
  release margin was fixed, see Known issues.
- **F2 scan** pass (2026-12-05): all 12 robot servos on four daisy
  chains answer; 600/600 position reads at 250k. Raise the supply limit
  to 5 A before moving all 12 joints.
- **F3.1** pass: lidar on J9 / `/dev/ttyAMA4`. It stays there for good
  (USB was only a preliminary test).
- F3.2 (eyes) done by the user; G (battery) not recorded here.

Tooling notes for this image: **`pinctrl` doesn't exist on Ubuntu**. Use
libgpiod **v1.6** on `gpiochip4`: `gpioget gpiochip4 22`,
`gpioset --mode=wait gpiochip4 17=1 14=0` (without `--mode=wait` the pin
is released the moment the command exits). The header chip belongs to
`dialout`. Driving GPIO14/15/17 as GPIOs takes them off the UART until reboot.

## Repo layout
```
QBi_Core/
├── qbi_robot_parameters.py   THE source of truth, at the ROOT (not in a package)
├── qbi_hardware/       servo bus, IK, gait engine, IMU, lidar
│   ├── feetech/        raw STS3215 serial protocol (lowercase!)
│   └── imu/            BNO085 driver + qbi_imu_view.py
├── qbi_vision/         camera, detection, tracking
├── qbi_behavior/       teleop controller, looking-for-person, following-person
├── qbi_monitor/        battery, servo health, voice alerts
├── qbi_eyes/           animated OLED eyes; one process owns both panels
├── qbi_runstop_daemon/ PHAT button: runstop, clean shutdown, LED (boot service)
├── qbi_factory_setup/  one-off servo ID assignment / homing / camera calibration
├── qbi_hq/             leg calibration, one-joint jog, browser leg poser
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
  `__exit__` torque-disables. **`poll_group()`** sync-reads one chain
  (`params.SERVO_CHAINS`, 3 servos) per telemetry poll, round-robin; it
  returns the FRESH `(index, state)` pairs (None = no reply this time) and
  never raises. `poll_one()` is the older one-servo version, kept for bench
  scripts. `read_all_states()` is one sync-read of all 12 (~12.6 ms at 250k)
  plus an individual retry for any servo it missed (`retry_missing=False`
  shows the raw result).
  **`params.SERVO_SPEED = 0` means UNLIMITED**, not stopped (it was
  `servo_driver.DEFAULT_SPEED` before moving into params). It was 1000, which
  clamped every joint below what a 1.5Hz trot needs — the robot jittered in
  place instead of walking. Don't raise it to "smooth" anything; a limit is
  what caused the jitter.
- `feetech/` — raw STS3215 serial protocol, **lowercase** (it was `Feetech/`).
  Don't bypass it. `bus_direction.py` owns who is currently driving the
  half-duplex wire: `NullDirection` (USB adapter, hardware auto-direction) vs
  `GpioDirection` (PHAT, BUS_DIR = GPIO17 drives U8's output-enable;
  pin/chip default to `params.BUS_DIRECTION_GPIO/CHIP`, and `PortHandler`
  passes them through — it used to fall back to GPIO4 silently). `port_handler.py`
  sequences the turnaround — take bus → write → busy-wait the wire time
  + `TIMED_RELEASE_MARGIN_US` (10 µs; tight both ways, see Known issues;
  `tcdrain` is ~3 ms late on the Pi 5) → optional `tx_tail_us` → release → **swallow the echo**. The protocol layer
  above is transport-agnostic and identical for both; only PortHandler knows
  which cable is in. `cli.py` is `python3 -m qbi_hardware.feetech.cli`.
  **Sync-read** (`ProtocolPacketHandler.sync_read`, instruction 0x82, added
  2026-12-05): one broadcast request, the listed servos reply in turn.
  Replies are matched by id + length + checksum, never by position, so a
  missing or corrupt one costs only itself; measured on the real bus, the
  servos after a MISSING one still reply (~300 us later). It waits on its
  own deadline (`PortHandler.read_bytes_within`, wire time + 0.5 ms/servo
  + 1 ms), because the port's 5 ms timeout truncates a 12-servo reply
  train. `FeetechQBi.read_states(ids)` decodes them; every `ServoState` now
  carries `reply_error`, the reply header's error byte (same bits as
  Status), and `.faults` decodes both.
- `imu/` — `bno085.py` (driver) + `qbi_imu_view.py` (the readout script)
  + `qbi_imu_triad.py` (live 3D view in a browser, `http://<pi>:8082`: body
  box and X/Y/Z triad from roll/pitch/yaw, accel arrow that must point up
  at rest, `raw` toggle without the `--level` offsets; stdlib, SSE).
  `imu_mounting.json` is written here by `--level` and is gitignored.

- `lidar/` — `protocol.py` (pure DenseBoost capsule decoder, numpy, written
  from SLAMTEC's SDK), `rplidar_c1.py` (`RPLidarC1`: background reader,
  `.available`, `latest()` gives the newest full turn in the REP-103 frame),
  `occupancy_map.py` (log-odds grid, no odometry: it maps from where the robot
  stands). Checked against the official SDK's `ultra_simple`: 1 mm median
  difference over 347 of 360 degrees. The port closes on a helper thread: over
  the old USB adapter, closing after a scan stalled 5 s in the CP210x driver.

### `qbi_hardware` — gait
- `gait_engine.py` — `GaitEngine.update(dt)` returns 4 `(x, y, z)` foot
  targets in the IK's hip frame. Gaits are defined by `phases` + `duty` +
  `freq`. Two gaits only — `gait_schedule()` raises on anything else, and
  `bound` is gone: `walk` (4-beat crawl, `WALK_DUTY` 0.85, ONE foot up at a
  time so there is always a support triangle) and `trot` (diagonal pairs,
  only ever a support *line* — it rocks, see `GAIT`). **`trot` is the
  default since 2026-12-11**: `TROT_DUTY` 0.60 (each foot 40% in the air,
  all four down 10% after each pair lands; 0.50 = 50% in the air, no
  all-down window), `TROT_FREQ` 1.0 Hz (its own rate; `walk` keeps
  `WALK_FREQ`), body sway off (`BODY_SHIFT_Y_MM` 0). `walk` was the default
  before and what the older tuning was done on. Differential steering via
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
  the sync/acceleration work and is done. It is off everywhere (the
  keyboard teleop had it on until 2026-12-11);
  `--march-in-place` turns it on for a run. It is a fade, not a switch: `_march`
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
- `detector.py` — YOLOv8 filtered to COCO class 0. **Its `threads=` cap does
  not work on torch 2.15**: `torch.set_num_threads(1..4)` all use ~3 cores. What
  limits it is `OMP_NUM_THREADS` plus CPU affinity, both set BEFORE torch loads.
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
  matters: the polls swallow read errors, so a loose connector otherwise
  just makes one leg quietly stop moving. This is now the *only* thing that
  can trip a non-battery fault. Reports name servos as `joint (id N)` with
  last-reply time and misses in a row, name the hottest servo, and report a
  chain whose servos are ALL silent as one cable/header fault
  (`chains=`, fed `params.SERVO_CHAINS` by `SafetyMonitor` when the driver
  has the full robot).
- `servo_log.py` — `ServoLog`, one CSV row per servo sample, failed reads
  included (`ok=0`, telemetry empty). Columns include commanded vs measured
  degrees and their difference, load, voltage, temperature, current,
  Status, reply_error and decoded faults. Flushed at most once a second.
- `qbi_servo_status.py` — **read-only** live table of all 12 servos (one
  sync-read per refresh, `--once`, `--log PATH`, `--rate HZ`). Never writes
  a register, not even torque-off on exit. Owns the bus, so not alongside
  the controller -- during a walk use the controller's `--servo-log`.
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
  **`--servo-log PATH`** (with `--hardware`) writes every telemetry sample
  to CSV through `qbi_monitor.servo_log`, each next to the angle its joint
  was last commanded -- the record to read after a servo drops or overheats
  mid-walk. Telemetry is `poll_group()` every `SERVO_POLL_EVERY_N_TICKS`
  (4): each servo ~3 Hz, a poll tick measured at 7.9 ms median / 8.3 ms
  worst of the 20 ms on the real bus (3000/3000 samples ok).
  `main(argv, input_handler, defaults)` — `defaults` feeds
  `parser.set_defaults()`, so a wrapper script can change what a flag
  defaults to and the command line can still override it.
- `qbi_keyboard_teleop.py` — the same controller with stdin shaped like a
  gamepad, so a bad motion can be blamed on (or cleared of) the pad. WASD
  translates, `z`/`c` turns, `ijkl`/`uo` are the gestures (they imply L2,
  since a terminal cannot report a held modifier). Momentary: a key is
  "down" while auto-repeat keeps arriving. Marching in place is **off**
  here too since 2026-12-11 (it stands still with nothing pressed);
  `--march-in-place` turns it on for a run.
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
- **`qbi_find_follow_bark.py` — THE DEMO** (2026-12-12): `FindFollowBark`
  subclasses `FollowingPerson`. Searching = turn in place in bursts (1.2 s
  turn, 0.8 s pause so YOLO gets sharp frames), eyes `look_around`; found =
  eyes `surprised` + bark; following = eyes `angry`, `look` aimed at the
  person's head 5 Hz (`eye_aim`: eyes' +x is the robot's LEFT, the bearing's
  +offset is the image's RIGHT, so x = -offset); arrived = bark again
  (6 s cooldown); lost = `confused`, then searching again. Starts the eyes
  if none are running (`command_link.start_eyes`), and re-execs itself with
  `~/.local/libcamera/env.sh` loaded, so no `source` is needed. Dry run
  unless `--hardware`; `--stream` serves the annotated feed on :8080.
  Dry-run checked on the robot 2026-12-12 (camera, YOLO, eyes, speaker all
  up); not yet run with a person or on the floor.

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
- **Frame rate: a full 30 fps on the real panel at 400 kHz I2C** (measured
  2026-11-16), for glances, blinks and mood changes alike, even with two
  panels' worth of traffic. The slowest frame is a blink: 17 ms on one
  panel, 34 ms on two — right at the 33 ms frame budget, so two panels is
  the limit before blinks start dropping frames. At the default 100 kHz a
  blink frame took ~70 ms per panel (~13 fps on two panels); don't drop the
  `i2c_arm_baudrate` line (on the PHAT the eye buses get 400 kHz from
  their own `i2c0-pi5`/`i2c3-pi5` overlay lines instead). The two panels
  are still written one after the other from one thread; now that they are
  on separate buses, a thread per panel would halve a two-panel blink if it
  ever drops frames. Resting eyes send nothing — the panel holds the
  image by itself.
- **Burn-in**: SSD1306s burn in on static white, hence the moderate
  `EYES_CONTRAST`. A sleep mode is the natural next mitigation.
- **Not done yet.** *Boot service*: `python3 -m qbi_eyes.qbi_eyes` from the
  repo root, `Restart=always`, running as the user (who is now in
  `i2c` group, so `/dev/i2c-0` and `/dev/i2c-3` open without a login
  session — `dialout` does NOT grant I²C on this image). *Behavior hooks*: nothing sends
  commands yet (natural ones: follow → `look <bearing>`, bark → `angry`,
  search → `look_around`, lost target → `confused`).

### `qbi_runstop_daemon` — the PHAT button (runstop, shutdown, LED)
Behaviors still own the bus in-process (a stretch-style body server was
considered and rejected as too much machinery for one script). A small root
daemon, `qbi_runstop.py` (systemd `qbi-runstop`, SCHED_FIFO), owns GPIO22
(~INT) and GPIO23 (LED) and publishes the state in `/run/qbi/runstop` (mmap).
- **Press** = runstop at once (on press-down). **Short re-press** (< 1 s) =
  resume. **Hold 2 s** = `systemctl poweroff` + 5 Hz blink ("let go"); the
  LTC2955 still cuts power at ~5.3 s. 1–2 s releases do nothing.
- **Torque needs a live daemon** (the lease): `RunstopGuard` sits in front of
  every packet (`ProtocolPacketHandler.gate`, installed by
  `FeetechQBi.open()`) and allows position/EEPROM writes only while the
  daemon's heartbeat is < 0.5 s old and it says RUN. No daemon, a dead one
  or a hung one = runstop. Reads and torque-off always pass
  (`runstop_gate.py`). It must block position writes, not just send
  torque-off: **a goal-position write re-enables torque on the STS3215**, and
  nothing in this repo enables torque any other way.
- A watcher thread in the guard broadcasts torque-off (3x, then reads
  Torque_Enable back) and acks in `/run/qbi/bus_owner`, even when the script
  is idle at `input()`. No ack within 100 ms → the daemon SIGKILLs the owner
  and broadcasts itself (`bus_backstop.py`). The LED blinks 1 Hz **only once
  the stop is confirmed**; solid while stopped = it did not happen.
- The gate never reopens by itself: the app calls
  `ServoDriver.resume_after_runstop()`. `RobotController` does, then
  `ramp_from_measured()`, **keeping** stand/sit (restores the task). Bench
  scripts stay limp until restarted.
- The serial port opens **exclusive** (flock): one bus owner at a time.
- Bypass for factory/bench work: `QBI_NO_RUNSTOP=1` (or `--no-runstop` on
  the controller, `runstop=False` on `ServoDriver`/`FeetechQBi`).
- Constants live in `qbi_runstop_daemon/runstop_params.py`, **not** in
  `qbi_robot_parameters.py` (decided 2026-12-06: not expected to change).
- CLI: `--status`, `--trigger`, `--clear`, `--install`/`--uninstall` (root),
  `--no-button`.
- **Not done yet (2026-12-06)**: not installed as a service, not run on the
  real button or servos. The LED wants `dtoverlay=gpio-led,gpio=23,
  label=qbi_button,trigger=default-on` in place of `gpio=23=op,dh` in
  config.txt (the kernel then keeps the 5 Hz blink going through shutdown);
  without it the daemon toggles GPIO23 from a thread.

### `qbi_hq` — one-leg joint calibration
- `qbi_leg_calibration.py` (all legs FL, FR, RL, RR in turn; `--leg FL`,
  `--legs RL RR`, `--joints knee`, `--dry-run`) — torque off; per joint
  you hand-move it FIRST END -> MIDDLE -> SECOND END, each stage drawn on
  screen. The MIDDLE is the leg STRAIGHT DOWN; hip_aa and hip_fe read 0
  there, the knee **`params.KNEE_STRAIGHT_DEG` (+33)**: on the bent shin,
  "looks straight" is ~33 deg off the IK's straight (knee axis -> ball in
  line with the thigh), measured 2026-12-11. That parameter is LIVE --
  applied on top of `CALIB_OFFSETS` in every angle<->steps conversion
  (`ServoDriver`, `qbi_jog_joint.to_steps/to_logical`, the calibration
  tools) -- so changing it moves every knee with no recalibration; records
  note the value their stops were measured with (`knee_straight_deg`).
  The IK also takes `params.HIP_FE_X_OFFSET_MM` (-20): foot targets are
  relative to the hip_aa axis, the leg triangle starts at hip_fe, 20 mm
  toward the tail (CAD).
  It reads the servo continuously and unwraps the motion, so it solves
  **`MOTOR_DIRS` as well as `CALIB_OFFSETS`** (the knee's ~180 deg fold
  included, which two-pose homing cannot) -- the route after a servo swap
  that flipped polarity. Each end's logical sign comes from ik_solver's
  convention (hip_aa's flips on the right legs). Reports the measured
  stops, warns if the safe range reaches past them or the range crosses
  the servo's 0/4095 seam, saves `qbi_hq/leg_calibration/<LEG>.json`, and
  writes only that leg's entries into params after a y/N, right after
  each leg (stopping half-way keeps the legs done). A silent servo or a
  failed joint offers retry / redo / skip.
  First run on the robot 2026-12-11: every hip_fe and knee came out
  with zero at MID-TRAVEL (hip_fe ~-43..+50, knee ~180 deg split about
  0), i.e. the MIDDLE was taken halfway rather than at the IK zero, and
  FL/RL knees cross the seam. Fine for jogging; wrong for the IK/gait.
  Both fixed the same day: zeros by `qbi_zero_from_pose`, the seam by the
  knee servos' own `Homing_Offset` (see Known issues).
- `qbi_jog_joint.py [--legs FL] [--margin 5]` — live full-screen table
  (curses) of the joints: position READ from the servo, target, jog range,
  measured stops. Up/down picks a joint, left/right moves it by the step
  (1/2/5/0 = 1/2/5/10 deg), `g` types an exact angle, `z` goes to 0, `r`
  resumes after the runstop, `q` asks then quits (the robot drops). Range =
  the stops in those JSON records minus `--margin` (default 5 deg, keeps
  joints off the hardstops) and never across the servo seam; no record, or
  one from a different calibration than params, falls back to the per-type
  safe range. Arrows stop AT the limit; a typed angle outside is REFUSED.
  Keys pressed during a move are dropped, so a held arrow never queues
  moves. Writes raw steps itself (`ServoDriver.command()`'s per-type clamp
  can disagree with the measured stops). Servos that don't answer, and legs
  not in `--legs`, are never written (a position write turns torque on), so
  they stay limp. Logic is `JogSession` (tested by `test_jog_joint.py`).
  **Rules shared with the poser** (`JogSession.joint_state` / `goal_allowed`):
  readings are taken across the servo's 0/4095 rollover onto the measured
  side (FL/RL knees fully folded read -180, not +180); a joint whose
  position is past the rollover CANNOT be moved by the motor (any command
  turns it the long way, into the stop) -- it says "torque off, then unfold
  it by hand about N deg"; a joint resting in the margin next to a stop
  (e.g. hip_fe at 90 in the crouch) may move, but only toward the middle.

- `qbi_leg_poser.py [--hardware] [--legs FL] [--port 8083]` — browser page
  (stdlib HTTP, `http://<pi>:8083`): plan a leg pose, then EXECUTE. Nothing
  moves while planning. Side + rear views draw the leg now (grey) and
  planned (blue); drag the foot (IK) or click a preset, or edit / nudge
  joints; a plan with any joint out of range can't be executed. EXECUTE
  moves the leg's three joints together (eased, all arrive at once), then
  reads them back (OK within 3 deg). RELAX ALL = torque off; the next move
  starts from where the joints lie. Saved poses: `qbi_hq/poses.json`.
  **Simulated bus unless `--hardware`.** Backend `pose_session.py` (all the
  math; the page only draws its answers; `leg_points()` is the FK, pinned as
  the inverse of `solve_leg_ik`), page `leg_poser.html`. Shares limits,
  powered-joint rules and step writes with `qbi_jog_joint` (`JogSession`).
  **Foot mode (drag + presets) switches on per leg only when its records put
  zero at the IK zero**: knee upper stop <= 15 deg and hip_fe upper stop >=
  60 deg; otherwise joints-only, with the reason on the page (the 2026-12-11
  halfway-zero records fail both). No login: anyone reaching the port can
  move the leg. Tested by `test_leg_poser.py`. EXECUTE is greyed out
  until the plan can really run: every joint the plan MOVES is checked
  from where it is now (rollover, beyond stops, margin) as well as where
  it is going, each joint's row says what's wrong, and a joint the plan
  leaves alone never blocks (and is never rewritten). After RELAX ALL the
  page follows the leg as it is moved by hand.
  **Several legs at once**: each leg keeps its own plan when you switch
  tabs (a dot on the tab), "apply presets to every powered leg" plans a
  preset on all of them, and EXECUTE moves every leg with a change in ONE
  eased move (`PoseSession.execute_many`, `/api/execute` with `plans`);
  one blocked leg blocks the lot. More legs = more current at once.

- `qbi_zero_from_pose.py [--dry-run] [--legs FL]` — fixes the hip_fe and
  knee ZEROS from one recognisable pose, the full crouch: every thigh
  horizontal pointing back (hip_fe **+90**) and every knee folded flat
  (knee **-180**). Reads the servos (never writes them), moves only the
  offset so the pose reads +90 / -180, and shifts the recorded stops by the
  same amount; direction and range are kept. hip_aa untouched (the folded
  leg lies along its axis). Warns if a joint is > 10 deg from the stop the
  pose implies, or the other stop isn't near 0. Why: the 2026-12-11
  calibration got range and direction right but took zero halfway. A
  preview from the crouch readings that day put every knee's open stop at
  -1.1..+0.8 deg (the straight leg, unforced) and every hip_fe forward stop
  at +3..+10 deg (just behind vertical). **Applied on the robot
  2026-12-11** for all four legs (RR after its motor swap and recalibration).

### `qbi_dev_tests` — every test and bench probe
Hardware-free (run these before landing anything): `test_monitor.py`,
`test_gait_engine.py`, `test_controller.py`, `test_behaviors.py`,
`test_bus_direction.py`, `test_ik_math.py`, `test_keyboard_teleop.py`,
`test_eyes.py`, `test_lidar.py`, `test_sync_read.py`, `test_imu_mounting.py`,
`test_runstop.py`, `test_factory_id_setup.py`, `test_leg_calibration.py`, `test_jog_joint.py`, `test_leg_poser.py`, `test_zero_from_pose.py`.

Need a robot: `test_uart_bus.py` (bus bring-up and tuning; `--gpio-only`
and `--echo-only` work with no servos; also flags `,ctsrts` on the uart0
overlay), `test_reply_on_wire.py`, `test_servos_hear_us.py`,
`sweep_servo.py`, `hold_bus_dir.py`, `test_joystick.py`,
`test_controller_stability_probe.py`, `test_thermal.py` (Pi 5 thermal soak: CSV + PNG
per run, `--compare` overlays runs; needs apt `python3-matplotlib stress-ng`),
`test_perception_load.py` (CPU benchmark of camera + YOLO + lidar, `--serve` for
the live camera + map page; helpers in `perception_load/`).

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
- **Servo torque needs the runstop daemon** (`sudo systemctl start
  qbi-runstop`), or `QBI_NO_RUNSTOP=1` for bench/factory scripts. Without
  either, opening the bus works and reads work, but every write that could
  move or energise a servo is dropped.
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

## Measured performance (Pi 5, YOLOv8n @ 320px)
**Whole robot, servos dry (2026-12-05, `perception_runs/run_4/NOTES.md`,
`--plan robot`)**: camera + YOLO + lidar (AMA4) + map + stream + IMU + the 50 Hz
loop driving the real ServoDriver/SafetyMonitor on a simulated 250k wire
(`perception_load/dry_bus.py`): **296%** as shipped (YOLO 4.4 Hz), **138%** tuned
(YOLO 6.6 Hz); 0 missed gait ticks in 6000, work p99 10.6 / 8.1 ms, 62 C max,
no throttling. YOLO is what gives: the bus's GIL-holding busy-wait costs it
~20%, so vision in its own process is the fix if 8 Hz matters.

**Latest (2026-11-22, live camera, `qbi_dev_tests/perception_runs/run_3/REPORT.md`)**:
camera, YOLO, lidar, 5 Hz map, web stream and the 50 Hz gait together take
**285% of one core (71% of the Pi)** as shipped (1280x720 at 30 fps), where YOLO
slips to 6.7-7.5 Hz instead of its 8 Hz target. With a 640x360 15 fps capture and
YOLO on one pinned core they take **110% (27%)** and hold 8.0 Hz. 0 missed gait
deadlines either way. Nobody was in view, so these are CPU numbers only. The tuned
settings are NOT applied to `VisionSource` yet -- **parked on purpose**
(2026-12-06: no camera tuning needed yet). When it is: 640x360, 15 fps,
`OMP_NUM_THREADS=1` + YOLO pinned to one core, all set before torch loads
(`perception_load/scenarios.py` `TUNED`). `run_2` is the same benchmark on a
replayed clip (224% and 100%), without libcamera's own CPU.

Earlier measurement, before that:
With detection and the gait loop running **concurrently**: camera 29.7 fps,
inference ~110ms/frame (~9 fps ceiling), control loop 50.00Hz with **0 missed
deadlines over 400 ticks**.

## Known issues / gaps
- **Servo bus over the PHAT works** (2026-12-05): all 12 servos at 250k,
  3000/3000 telemetry samples. The two faults found in bring-up, for the
  record: (1) `PortHandler.TIMED_RELEASE_MARGIN_US` was 80 us, and the
  servo starts replying only ~40-80 us after our last stop bit
  (Return_Delay_Time is effectively ignored -- 0 and 250 behave the same),
  so U8 drowned every reply's first 0xFF. Now **10 us**, mid-window of a
  measured -20..+40 us at 250k. At 1M the window is only -15..0 us, which
  is why the bus stays at 250k (hardware RS-485 mode via `,ctsrts` would be
  the route to 1M). (2) The robot's servos were at 1M while params said
  250k; all moved to 250k. `test_rx_bytes.py` labels a reply missing its
  header "GARBAGE" -- read the bytes before believing that.
  **New servos ship at 1 Mbaud, ID 1**: `qbi_factory_setup/
  qbi_feetech_id_and_zero_set.py --joint <name>` scans both 250k and 1M by
  itself. A servo found at 1M gets its ID and 250k written **blind** (no
  reply checks), then everything is verified at 250k: replies at 1M over the
  PHAT are not dependable even mid-window (`PortHandler.MARGIN_AT_1M_US`
  = -7.5: 98/100 pings, 2026-12-10), and a missed check ping once reported
  a failed ID write that had worked. Run it only on a LOOSE servo: the
  sweep turns it through its whole range.
  `params.SERVO_CHAINS` is **confirmed** (2026-12-06): one daisy chain per
  leg, 11-12-13 FL, 21-22-23 FR, 31-32-33 RL, 41-42-43 RR.
  `BUS_TX_TAIL_US` and `BUS_READ_TIMEOUT_S` were tuned on V1 / USB.
- **INA226 current reads ~56% high** (0.778 A vs the bench supply's 0.500 A,
  guide E2.4; the voltage is right). Suspected a poorly soldered R7 shunt
  (2 mΩ), but **R7 is not being reflowed** (decided 2026-12-05). Scale the
  current by ~0.643 (0.500 / 0.778) in software when it is used, and
  re-measure that factor at a higher current first -- one bench point is
  not a calibration.
- **The eyes are not fitted on the PHAT yet.** `EYES_PANELS` now puts the
  left eye on `i2c-0` and the right on `i2c-3`, both 0x3C (2026-12-06), and
  with nothing connected `qbi_eyes` reports both buses and exits 1. When the
  panels go on: `i2cdetect -y 0` / `-y 3` should show 3c, then run
  `--test-pattern` and set the right eye's `pins` if it is upside down.
- **The camera only works with `~/.local/libcamera/env.sh` sourced.** Ubuntu's
  `libcamera0.2` has no PiSP pipeline, so it cannot drive a Pi 5 camera. Nothing
  sources the file automatically yet, so a boot service must. Person detection on
  live images are not confirmed (nobody was in view on
  2026-11-22). `camera.py`'s `_diagnose()` message still says CAM1.
- **Bearing on rotated frames: fixed 2026-12-12.** `CameraGeometry.from_camera()`
  now rotates K with the frame (`CameraGeometry.rotated`); it used to keep the
  sensor's landscape K, so a person dead centre of the portrait frame read -25
  degrees. `TargetBearing.head_frac` gives the head's height in the frame (eyes).
- **`unattended-upgrades` can eat a core for ~15 minutes at any time** (it used
  10m40s of CPU during a benchmark on 2026-11-22). Not disabled.
- **Camera not calibrated yet** — intrinsics are FOV-estimated (94.2°
  horizontal from the 102° diagonal spec). Run `qbi_factory_setup.qbi_calibrate_camera` before
  trusting anything metric.
- **Current calibration (2026-12-11)** came from `qbi_hq/qbi_leg_calibration.py`
  (range + direction, all legs; RR after its motor was replaced) and
  `qbi_hq/qbi_zero_from_pose.py` (hip_fe / knee zeros from the full crouch:
  +90 / -180). It replaced the homing script's values, which had every
  hip_fe zero ~90 deg off, knee zeros 70-110 deg off, and RL hip_aa
  counting backward. Records: `qbi_hq/leg_calibration/<LEG>.json`.
  **FL and RL knee servos (ids 13, 33) carry a non-zero `Homing_Offset`**
  (1096 and 1166 steps, in their EEPROM, 2026-12-11): it moves the servo's
  0/4095 rollover out of the knee's travel, which otherwise sat inside the
  full fold, so a folded knee could not be driven out. Their
  `CALIB_OFFSETS` (-90.0) already include it. Nothing in the repo writes
  that register; **a replacement servo arrives at 0**, so recalibrate that
  knee after a swap. The older homing route:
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
- Battery monitoring reads servo supply voltage as a proxy, which sags
  under load. The PHAT's INA226 (0x40, bus 1) now measures pack voltage and
  current directly; `qbi_monitor/battery.py` does not use it yet (its
  current needs the software correction above).
- Behaviors don't auto-switch — `--search-first` chains them manually.
- **No fall, tip-over or stuck detection** (removed 2026-08-16). A robot
  that goes over keeps trying to walk until a servo overheats. Deliberate —
  don't add it back without being asked.
- **All seventeen hardware-free suites pass** (341 tests, 2026-12-11). The previously noted
  `test_body_only_changes_sides_with_all_four_feet_down` failure is gone.
  Note it also passes *vacuously* whenever `BODY_SHIFT_Y_MM` is 0, since
  then the body never shifts at all — so a green run of that one only means
  something while the shift is switched on.

## Working on this repo
- Run everything from the repo root.
- Before any gait/IK/behavior/safety/bus change lands, run the seventeen
  hardware-free suites (341 tests) — all fast, none need a robot, camera, or
  IMU:
  `python3 qbi_dev_tests/test_monitor.py`,
  `python3 qbi_dev_tests/test_gait_engine.py`,
  `python3 qbi_dev_tests/test_controller.py`,
  `python3 qbi_dev_tests/test_behaviors.py`,
  `python3 qbi_dev_tests/test_bus_direction.py`,
  `python3 qbi_dev_tests/test_ik_math.py`,
  `python3 qbi_dev_tests/test_keyboard_teleop.py`,
  `python3 qbi_dev_tests/test_eyes.py`,
  `python3 qbi_dev_tests/test_lidar.py`,
  `python3 qbi_dev_tests/test_sync_read.py`,
  `python3 qbi_dev_tests/test_imu_mounting.py`,
  `python3 qbi_dev_tests/test_runstop.py`,
  `python3 qbi_dev_tests/test_factory_id_setup.py`,
  `python3 qbi_dev_tests/test_leg_calibration.py`,
  `python3 qbi_dev_tests/test_jog_joint.py`,
  `python3 qbi_dev_tests/test_leg_poser.py`,
  `python3 qbi_dev_tests/test_zero_from_pose.py`.
- `python3 qbi_dev_tests/test_uart_bus.py` brings up and tunes the servo
  bus; `--gpio-only` works with no servos attached.
- **A new test goes in `qbi_dev_tests/`**, named `test_*.py`, run by path,
  self-contained with `sys.path.insert(0, str(Path(__file__).resolve().parent.parent))`
  at the top so it can import the packages from the repo root.
- First hardware run of anything new: hold the robot off the ground.
- Closing `ServoDriver` torque-disables all servos — the robot **drops**.
  `RobotController.sit_and_stop()` lowers it first.
