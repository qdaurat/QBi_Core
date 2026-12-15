# QBi_core

A 12-DOF quadruped (Raspberry Pi 5, Ubuntu 24.04). The goal is the demo:
find a person → eyes look at them → walk up → bark. Reliability of that loop
matters more than polish elsewhere. README.md has the commands.

## Rules
- **One package, `qbi`.** Run everything from the repo root with
  `python3 -m qbi.<pkg>.<module>`. Absolute imports across packages
  (`from qbi.hardware.gait import GaitEngine`); relative only between siblings.
- **Pure Python, no ROS.** Components compose by importing each other; a
  program owns its camera, gait and servo bus in one process.
- **Every number lives in `qbi/params.py`** (always `import qbi.params as
  params`); every file location in `qbi/paths.py`. Don't hardcode either.
  The user edits params on the robot directly: change only the lines you mean
  to, never copy a whole file over the robot's.
- **Runnable programs**: demos in `qbi/demos/`, others in the package they
  serve (`qbi.eyes.run`, `qbi.calibration.jog`) with an argparse CLI and `main(argv=None)`.
  One-off build / repair tools that write servo EEPROM go in `qbi/factory/`
  (order in its `__init__`); add every runnable module to
  `tests/test_apps.py`, and one a person runs to `qbi/cli.py` and
  `pyproject.toml`'s scripts (the `qbi_<name>` commands).
- **Programs that move the robot move it by default**; `--dry-run` runs
  everything but the servos (`qbi/options.py` `add_dry_run`; `--hardware` is
  still accepted). Internal callers pass `--dry-run` explicitly, and tests
  always do (`tests/conftest.py` refuses to open the real servo port).
- **Tests** go in `tests/`, pytest, no hardware. `python3 -m pytest` before
  landing a gait / IK / bus / behavior / safety change.
  `tests/conftest.py` restores every param after each test.
- Comments say what and why, briefly. No dates, history or old names.
- Commit only when asked.

## Conventions
- Units: degrees between modules, mm for geometry, servo steps (0–4095)
  only inside `hardware/servo_driver.py` and `hardware/feetech/`.
- Frame: REP-103, +x forward, **+y LEFT**, +z up. Legs 0..3 = FL, FR, RL, RR;
  joints per leg hip_aa, hip_fe, knee. IK signs are in `hardware/ik.py`.
- `GaitEngine.set_command(stride, turn, strafe)`: strafe + = LEFT, but
  **turn + = RIGHT** (degrees of yaw per cycle).
- Eyes: canvas +x is the robot's LEFT; gaze is not mirrored between eyes,
  lid slant is.
- Logical angle = (raw − `CALIB_OFFSETS`)·`MOTOR_DIRS`, plus
  `KNEE_STRAIGHT_DEG` on knees (applied live everywhere).
- Drivers for absent hardware don't raise on construction; they expose
  `.available`.

## Hardware facts that bite
- **Servos**: 12× STS3215 at 250 000 baud, ids 11–13, 21–23, 31–33, 41–43
  (leg × joint), one daisy chain per leg. `/dev/ttyAMA0` through the QBi_PHAT;
  software owns the half-duplex turnaround on GPIO17 and swallows the echo
  (`hardware/feetech/port_handler.py`). `SERVO_SPEED = 0` means unlimited;
  a limit makes the gait jitter.
- **A goal-position write turns torque on.** The runstop gate
  (`runstop/gate.py`) therefore blocks position writes unless the
  `qbi-runstop` daemon is alive and says RUN. Bypass for bench work:
  `QBI_NO_RUNSTOP=1`. Closing `ServoDriver` turns torque off: the robot drops
  (`RobotController.sit_and_stop()` lowers it first).
- **FL and RL knee servos have a Homing_Offset in EEPROM**; a replacement
  arrives at 0 and needs that knee recalibrated. `SERVO_TUNED_REGISTERS`
  lists the other EEPROM values set away from factory.
- **Camera**: Camera Module 3 Wide NoIR (IMX708) on CAM1. The boot config
  loads its overlay on both connectors: `camera_auto_detect` alone misses
  it on some boots. NoIR is not reported by the sensor, so the colour tuning
  is forced (`CAMERA_TUNING`, imx708_noir); without it every picture is purple. Needs
  Raspberry Pi's libcamera from `~/.local/libcamera` (`source ~/.local/libcamera/env.sh`; the demo loads it
  itself). Frames are rotated `CAMERA_ROTATE_DEG` (270) on top of
  libcamera's own 180.
- **Python env is fragile**: apt OpenCV 4.6 (the only build with GStreamer)
  and numpy 1.26; torch (CPU index) and ultralytics from pip `--user`. If pip
  pulls `opencv-python` or numpy 2, the camera breaks silently —
  `./setup.sh python` puts it back, `./setup.sh check` reports it.
- **Speaker** is found by name in `/proc/asound/cards` and played with
  `mpg123 -o alsa -a plughw:N,0` (the default device is HDMI; without
  `-o alsa` mpg123 tries JACK and segfaults).
- **Eyes**: two SSD1306 on their own buses, left `i2c-0`, right `i2c-3`,
  both 0x3C. One process (`qbi.eyes.run`, the `qbi-eyes` service) owns
  them; everything else sends it commands over an abstract socket
  (`eyes/command_link.py`).
- **App server** (`qbi.app.server`, the `qbi-app-server` service) plays
  every sound for the programs it starts (the speaker is exclusive: app
  talk and a child's bark would lock each other out), and those programs
  own the servo bus and camera: one owner at a time, so put the app in idle
  before running another demo. `qbi/app/PROTOCOL.md` is the contract with
  an already-built app: only add to it (an older app ignores new fields).
  The app's sound buttons are `params.APP_SOUNDS`, sent in every status.
- **Never plug the Pi's USB-C supply in with the PHAT fitted.**
- No obstacle avoidance and no fall detection (deliberate): the demo walks
  into furniture, and a robot on its side keeps trying to walk.
