# QBi

A 12-DOF quadruped that walks around, finds people, follows them, and barks at
them. Built on a Raspberry Pi 5.

**Pure Python. No ROS2.** Every module is a plain package you run with
`python3 -m`. Nothing to build, no workspace to source, no message bus.

## Layout

```
QBi_Core/
├── qbi_hardware/       servo bus, IK, robot geometry & calibration
├── qbi_controller/     gait engine, gamepad, the script that makes it walk
├── qbi_imu/            BNO085 9-axis IMU
├── qbi_vision/         camera, person detection, calibration
├── qbi_behavior/       look-for-person, follow-person
├── qbi_monitor/        battery watchdog, OLED dashboard
├── qbi_factory_setup/  one-off servo ID assignment and homing
└── sounds/             bark and friends
```

Run everything from the repo root.

## The scripts

| Command | What it does |
|---|---|
| `python3 -m qbi_controller.run_controller` | Drive the robot (gamepad or open-loop) |
| `python3 -m qbi_imu.run_imu` | Stream IMU orientation at a chosen rate |
| `python3 -m qbi_vision.run_camera_view` | Look at the camera feed |
| `python3 -m qbi_vision.run_person_detect` | Detect and track people |
| `python3 -m qbi_vision.calibrate_camera` | Checkerboard lens calibration |
| `python3 -m qbi_behavior.qbi_looking_for_person` | Turn in place until a person is found |
| `python3 -m qbi_behavior.qbi_following_person` | Walk toward a detected person |
| `python3 -m qbi_monitor.check_battery` | Ping the battery |
| `python3 -m qbi_monitor.run_preflight` | Check every subsystem before a run |

Every one takes `--help`. Anything that can move the robot **defaults to a dry
run** and needs `--hardware` to touch a servo.

## Start here

```bash
# 1. Does the camera work?
python3 -m qbi_vision.run_camera_view --probe

# 2. Watch the feed (browser, since the Pi is usually headless)
python3 -m qbi_vision.run_camera_view          # -> http://<pi>:8080/

# 3. Does the gait math hold up?
python3 qbi_controller/test_gait_engine.py

# 4. Dry-run the gait, no servos
python3 -m qbi_controller.run_controller --stride 0.5 --duration 5

# 5. For real. Hold the robot off the ground the first time.
python3 -m qbi_controller.run_controller --hardware
```

## Controller

```bash
python3 -m qbi_controller.run_controller --hardware --imu
python3 -m qbi_controller.run_controller --hardware --stride 0.6 --duration 10
python3 -m qbi_controller.run_controller --hardware --gait walk
```

| Gamepad | |
|---|---|
| Left stick Y | forward / backward |
| Right stick X | turn |
| **✕** | stand / sit |
| **■** / **▲** / **●** | trot / walk / bound |
| **OPTIONS** | stop |

Without a gamepad, drive open-loop with `--stride` and `--turn` (both −1..1).

**Servo speed.** Joints run with `Goal_Velocity = 0`, which on these servos
means *unlimited*, not "don't move". Anything lower cannot keep up with a
1.5 Hz trot — a limit of 1000 made the robot jitter in place instead of
walking. `--speed N` slows the joints deliberately; it is not a smoothing
knob.

Because speed is unlimited, `run_controller` **ramps from the servos'
measured positions** into the gait's first pose at startup (`--ramp SEC`,
default 1.5, `0` disables). Without it the first command after torque-on
would execute at full speed across whatever gap exists between the robot's
real pose and the gait's — a genuine lurch.

**Gaits.** `trot` moves diagonal pairs together — fast and the default.
`walk` is a 4-beat sequence with three feet down at all times — slow but
stable, and what the search behavior uses. `bound` moves the front pair then
the rear pair — fastest, least stable.

The loop is a hard 50 Hz: gamepad → gait engine → IK → servo bus.

### Watching servo effort

```bash
python3 -m qbi_controller.run_controller_plot --hardware          # browser
python3 -m qbi_controller.run_controller_plot --hardware --csv run.csv
python3 -m qbi_controller.run_controller_plot --hardware --windows  # needs a display
```

Same gait, same loop, plus live plots of **load against joint angle** — four
views (one per leg), three plots each. A cycling joint traces a *loop*: the
load at a given angle differs between loading and unloading, and the enclosed
area is energy lost to friction and backlash. Fat loop = a joint fighting
something; comparing the same joint across legs finds the mechanically worst
one fast.

Give it ~10 s to fill in. Reading a servo costs ~3 ms so all twelve can't be
read every tick; it round-robins a few per tick and the loops build up across
gait cycles. `--polls-per-tick` trades control budget for sample rate, and
the script prints the achieved loop rate so you can see the cost.

| | |
|---|---|
| `--csv FILE` | log every sample for offline analysis |
| `--plot-hz` | refresh rate (default 3 — rendering is expensive) |
| `--windows` | native windows instead of the browser |

## Vision

```bash
python3 -m qbi_vision.run_person_detect              # browser at :8080
python3 -m qbi_vision.run_person_detect --headless   # console only
python3 -m qbi_vision.run_person_detect --imgsz 320 --threads 2
```

Detection is capped to 2 threads by default so the gait loop keeps two cores.
Letting torch take all four makes the servo bus stutter, which looks like a
gait bug and isn't one.

Measured on this Pi 5 (YOLOv8n, 320 px, 2 threads), with detection and the
gait loop running **at the same time**:

| | |
|---|---|
| camera capture | 29.7 fps |
| inference | ~110 ms/frame (≈9 fps ceiling) |
| control loop under that load | 50.00 Hz, **0 missed deadlines** over 400 ticks |

So detection is the bottleneck for *seeing*, and it costs the gait loop
nothing. Don't raise `--threads` above 2 without re-measuring that last row.

Two numbers come out of the vision stack:

- **bearing** — horizontal angle to the person, radians, + to the right.
  Trustworthy; it's a pixel offset through the focal length.
- **closeness** — bbox height as a fraction of frame height, 0..1. A *proxy*,
  deliberately not converted to metres: that would assume a known person
  height and break the moment someone crouches or is cropped by the frame.

### Calibration

Until you calibrate, intrinsics are estimated from the Camera Module 3 Wide's
102° diagonal FOV (≈94° horizontal). Fine for steering, not for anything
metric.

```bash
python3 -m qbi_vision.calibrate_camera --auto   # then browse to :8080
python3 -m qbi_vision.calibrate_camera --review
```

## IMU

```bash
python3 -m qbi_imu.run_imu --level                # calibrate "level" -- do this first
python3 -m qbi_imu.run_imu                        # 50Hz, matching the gait loop
python3 -m qbi_imu.run_imu --rate 10 --raw
python3 -m qbi_imu.run_imu --format csv --out imu.csv --duration 30
```

BNO085 on the Pi's SDA/SCL pins, I²C address 0x4b (falls back to 0x4a).
Confirm with `i2cdetect -y 1`.

⚠️ **Run `--level` once, with the robot standing flat**, before trusting fall
detection. The sensor is never mounted perfectly square to the chassis — on
the bench this board reads **79° from vertical** while sitting flat, which
the fall detector would call a permanent tip-over. `--level` records the
offsets to `qbi_imu/imu_mounting.json` (gitignored — it's per-mounting).
Redo it whenever the IMU is remounted.

## Behaviors

```bash
# Turn in place until someone is found, then exit 0
python3 -m qbi_behavior.qbi_looking_for_person --hardware

# Walk toward whoever is in view, bark on arrival
python3 -m qbi_behavior.qbi_following_person --hardware --bark

# Search, then follow
python3 -m qbi_behavior.qbi_following_person --hardware --search-first --bark

# Watch what it sees while it does it
python3 -m qbi_behavior.qbi_following_person --hardware --stream
```

Because there's no message bus, a behavior is one process that owns the
camera, the gait engine, and the servo bus. Detection runs on its own thread
at ~8 Hz while the gait loop keeps ticking at 50 Hz — the gait never blocks
on inference.

## Hardware notes

- **Servos** — 12× FeeTech STS3215 at 1 Mbaud, on the Pi's UART
  (`/dev/ttyAMA0`) through the custom PCB. IDs are
  `11,12,13, 21,22,23, 31,32,33, 41,42,43` (leg × joint), *not* 1–12.
  The USB adapter still works: `--port /dev/ttyUSB0`.

### Servo bus over the PCB

The PCB puts the servos on the Pi's own UART behind an SN74AHCT126 buffer
whose output-enable is **GPIO4** — so software has to take and release the
bus around every packet, and the Pi **hears its own transmissions** echo
back. Both are handled inside `PortHandler`; nothing above it changes.

`/dev/ttyAMA0` ships as a Linux serial console, which will fight the servos
for the wire. Disable it once:

```bash
sudo systemctl disable --now serial-getty@ttyAMA0.service
sudo sed -i 's/console=serial0,115200 //' /boot/firmware/cmdline.txt
sudo reboot
```

Then bring the bus up and tune it:

```bash
python3 qbi_hardware/dev_test_scripts/test_uart_bus.py --gpio-only  # no servos
python3 qbi_hardware/dev_test_scripts/test_uart_bus.py              # full check
python3 qbi_hardware/dev_test_scripts/test_uart_bus.py --set-return-delay
python3 qbi_hardware/dev_test_scripts/test_uart_bus.py --sweep      # tune tx_tail_us
```

If reads are lossy, `--set-return-delay` first (it makes the servos wait
before answering, widening the turnaround window), then `--sweep` to find the
smallest `tx_tail_us` that gives a perfect read rate. Put the result in
`BUS_TX_TAIL_US` in `qbi_robot_parameters.py`.

### Homing

```bash
python3 qbi_factory_setup/QBi_homing_procedure.py --legs FL   # one leg
python3 qbi_factory_setup/QBi_homing_procedure.py --dry-run   # never write
python3 qbi_factory_setup/QBi_homing_procedure.py             # all four
```

Two poses per joint with torque off. Solves **calib_offset only** —
`MOTOR_DIRS` is taken as known and never written, because two poses ~180°
apart can't resolve the knee's direction (+180 ≡ −180 mod 360). Each pose
gives an independent estimate; a disagreement over 5° is flagged rather than
averaged away, because that's the signature of a real mistake.
- **Camera** — Arducam Camera Module 3 Wide on **CAM1**. Needs
  `dtoverlay=imx708,cam1` in `/boot/firmware/config.txt`. Check with
  `python3 -m qbi_vision.run_camera_view --probe`.
- **Camera is mounted upside-down**, so frames are rotated 180° by default.
  `--rotate 0` if you remount it.
- **IMU** — BNO085 on I²C bus 1.
- **Battery** — 2S LiPo, 7.4 V nominal. No dedicated sense line yet, so the
  monitor reads the servos' supply voltage as a proxy.

All calibration and geometry lives in
[qbi_hardware/qbi_robot_parameters.py](qbi_hardware/qbi_robot_parameters.py).
That file is the single source of truth — don't hardcode joint limits,
offsets, or link lengths anywhere else.

## Safety monitor

Any run with `--hardware` brings up the IMU and a safety supervisor. **On any
fault it kills servo torque immediately** — no crouch, no controlled descent.
The robot drops where it stands so you can pick it up. It says what happened
over the speaker, waits 60 seconds, and restarts.

Watched: falls and tip-overs, being picked up, impacts, getting stuck, servo
overheating, servo fault flags, dead servos on the bus, and battery level.

**Restarting is guarded.** Re-enabling torque snaps 12 servos toward their
last goal, so the retry waits until the robot is *upright*, *still* (nobody
holding it), and *cool* — and then re-enables at the servos' measured
positions rather than the stale goal, so nothing lurches. It gives up after
3 attempts rather than cycling all night under the sofa.

| Battery | What happens |
|---|---|
| ≤ 20 % | says "battery low", keeps running |
| ≤ 10 % | says "battery critical, charge now", kills torque, **exits** |

A flat pack is the one fault that **never** auto-retries — waking up every
60 seconds to brown out again would drag a 2S LiPo below 6.0 V and damage
the cells. Checked every 3 minutes, and every threshold must hold across
several reads so voltage sag during a hard trot can't fake it.

Override with `--no-safety`, `--retry-after`, `--max-retries`.

### Voice alerts

```bash
sudo apt install libttspico-utils            # one-time
python3 -m qbi_monitor.make_voice_lines      # generates sounds/voice/*.wav
python3 -m qbi_monitor.check_battery --test-audio
```

Volume is an ALSA system setting, not something the code manages:

```bash
amixer -c 2 set PCM 60%     # card looked up by name in voice.py
sudo alsactl store          # survive a reboot
```

The diagnostics leave it alone unless you pass `--volume PCT`.

Speech is generated **once, offline** — nothing runs a TTS engine during a
fault. Drop your own recording at `sounds/voice/<name>.wav` (or `.mp3`) to
override any line; `make_voice_lines --list` shows the names. Without audio
the alerts just print, and nothing breaks.

Playback finds the USB speaker **by name**, because ALSA's default on this Pi
is HDMI — which is where the bark was silently going before.

### Other safety properties

- Everything that moves defaults to a dry run.
- `ServoDriver` clamps every commanded angle to the per-joint safe range from
  `qbi_robot_parameters.py` before it reaches a servo.
- `test_gait_engine.py` checks all gaits × speeds × heights against those same
  ranges, so a gait change can't quietly start driving joints into hardstops.
- Closing the driver torque-disables the servos. **The robot goes limp** —
  catch it, or let it sit down first.
- First hardware run of anything new: hold the robot off the ground.

## Dependencies

```bash
# Control + IMU
pip3 install --break-system-packages evdev adafruit-circuitpython-bno08x

# Vision -- CPU torch FIRST, or pip pulls ~1.1GB of useless NVIDIA CUDA wheels
pip3 install --break-system-packages --index-url https://download.pytorch.org/whl/cpu \
    torch torchvision
pip3 install --break-system-packages ultralytics
pip3 uninstall -y --break-system-packages opencv-python numpy   # see below

sudo apt install v4l-utils            # for the --probe diagnostic
```

**Two traps worth knowing about**, both of which silently break the camera:

1. Installing `ultralytics` pulls `opencv-python` from pip, which is built
   **without GStreamer** and shadows the system build. The camera pipeline
   then fails with no obvious cause. Uninstall it — the system OpenCV
   (`python3-opencv`, 4.6.0) is the one you want.
2. It also pulls `numpy` 2.x, which the system OpenCV can't import against
   (it was compiled for 1.x). Uninstall that too and let the system's
   1.26.4 serve everything; torch 2.13 and ultralytics 8.4 are both fine
   on it.

Verify both at once:

```bash
python3 -c "import cv2, numpy; print(cv2.__version__, numpy.__version__, \
[l.strip() for l in cv2.getBuildInformation().split(chr(10)) if 'GStreamer' in l])"
# want: 4.6.0 1.26.4 ['GStreamer:                   YES (1.24.1)']
```

## Tests

```bash
python3 qbi_monitor/test_monitor.py                     # safety: falls, faults, battery
python3 qbi_controller/test_gait_engine.py              # gait math + safe ranges
python3 qbi_controller/test_controller.py               # startup ramp, loop behaviour
python3 qbi_behavior/test_behaviors.py                  # steering / search logic
python3 qbi_hardware/Feetech/test_bus_direction.py      # half-duplex turnaround
python3 qbi_hardware/dev_test_scripts/test_ik_math.py   # IK invariants
```

102 tests, all hardware-free — no servos, no camera, no IMU. The bench scripts in
[qbi_hardware/dev_test_scripts/](qbi_hardware/dev_test_scripts/) do need a
robot attached.
