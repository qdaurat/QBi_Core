# QBi

A 12-servo quadruped on a Raspberry Pi 5. It finds a person with the camera,
looks at them with its OLED eyes, walks up to them and barks.

## Set up a robot

On the Pi (Ubuntu 24.04), from the repo root:

```bash
./setup.sh check       # what is and is not set up; changes nothing
./setup.sh             # everything: packages, python, boot, libcamera, audio, services
sudo reboot            # after the boot step
```

Steps can be run on their own: `./setup.sh packages python boot libcamera audio services`.

| step       | what it does |
|------------|--------------|
| `packages` | apt packages; adds you to `dialout i2c audio video` |
| `python`   | torch (CPU build) + ultralytics on top of apt's numpy 1.26 / OpenCV 4.6 |
| `boot`     | QBi_PHAT block in `/boot/firmware/config.txt` (servo + lidar UARTs, eye I2C buses, camera on CAM1, power-off pin, button LED), SPI off, no serial console on the servo UART |
| `libcamera`| builds Raspberry Pi's libcamera into `~/.local/libcamera` (~10 min) |
| `audio`    | USB speaker to full volume |
| `services` | `qbi-runstop` (the PHAT button) and `qbi-eyes` (both OLEDs) |

## Run

Everything runs from the repo root. Anything that can move the robot is a dry
run unless you pass `--hardware`. Servos only take commands while the runstop
service is running and not stopped (press the button to stop, short-press
again to resume, hold 2 s to shut down).

```bash
python3 -m qbi.apps.demo --stream            # the demo, dry run, video on :8080
python3 -m qbi.apps.demo --hardware          # the demo, really walking

python3 -m qbi.apps.walk_keyboard --hardware # walk with WASD, turn z/c, b barks, t stand/sit
python3 -m qbi.apps.leg_poser --hardware     # pose legs from a browser, :8083

python3 -m qbi.apps.eyes                     # run the eyes (the service does this)
python3 -m qbi.apps.eyes --angry             # ...or send a mood to the running eyes
python3 -m qbi.apps.eyes_gui                 # buttons for moods/gestures/gaze, :8084
```

Calibration (after a servo or horn swap):

```bash
python3 -m qbi.calibration.leg_calibration --leg FL   # direction + range, by hand, torque off
python3 -m qbi.calibration.zero_from_pose             # zeros from the full crouch
python3 -m qbi.calibration.jog                        # move one joint at a time
```

First hardware run of anything new: hold the robot off the ground.

## Layout

```
qbi/
  params.py        every tunable number (servo ids, calibration, gait, eyes, camera)
  paths.py         where files live
  apps/            the runnable programs above
  behavior/        RobotController (input -> gait -> IK -> servos), FollowingPerson
  hardware/        servo bus (feetech/), ServoDriver, IK, gait engine
  vision/          camera, YOLO person detector, tracker, bearing, MJPEG stream
  eyes/            eye renderer, moods, gestures, SSD1306 driver, command socket
  monitor/         safety: servo temperature/faults/dropouts, battery, speaker
  calibration/     calibration tools and the per-leg records
  runstop/         the button daemon and the bus gate it controls
tests/             pytest, no robot needed
setup.sh           robot setup
sounds/ models/    bark and YOLOv8n weights
```

## Tests

```bash
python3 -m pytest
```

No robot, camera or panels needed.
