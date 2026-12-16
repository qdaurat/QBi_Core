# QBi_Core — quick guide

Quadruped on a Pi 5. Finds a person, eyes look at them, walks up, barks.

Every program moves the robot; add `--dry-run` to run it without the servos.

## The app service (qbi-app-server)

The phone / Mac app talks to `qbi_app`, which the `qbi-app-server` service
runs (installed by `./setup.sh`):

    sudo systemctl start qbi-app-server      # start it now
    sudo systemctl stop qbi-app-server       # stop it
    sudo systemctl restart qbi-app-server    # after a git pull or params edit
    sudo systemctl enable qbi-app-server     # start at every boot
    sudo systemctl disable qbi-app-server    # don't start at boot
    systemctl status qbi-app-server          # running?
    journalctl -u qbi-app-server -f          # its log, live

Or stop the service and run it yourself: `qbi_app` (Ctrl+C stops it).
Stop it before running `qbi_bark`, `qbi_walk` or `qbi_poser`: one program
owns the servos and camera at a time.

## Setup (once, on the robot)

    cd ~/repos/QBi_Core
    ./setup.sh check      # shows what's missing, changes nothing
    ./setup.sh            # installs everything (asks for sudo)
    sudo reboot

`./setup.sh` does: apt packages, torch + YOLO (and downloads the YOLOv8-nano
weights into `models/`), the `qbi_` commands, PHAT
boot config, builds the camera library (~10 min), speaker volume, and the
three services:
- `qbi-runstop` — the PHAT button. Servos won't move without it.
- `qbi-eyes` — runs both OLED eyes.
- `qbi-app-server` — the phone / Mac app's end (see below).

## The qbi_ commands (pip install)

`./setup.sh` installs them; by hand, from the repo root:

    python3 -m pip install --user --no-deps --no-build-isolation --break-system-packages -e .

Then `qbi` lists them and `qbi_bark --stream` is the same as
`python3 -m qbi.demos.bark --stream`; both work. Install once: `-e` points
the commands at this folder, so a `git pull` or a params edit needs no
reinstall. `--no-deps` keeps pip away from numpy and OpenCV (pip's builds
break the camera). If `qbi_bark` is "not found", log out and back in
(`~/.local/bin` joins PATH at login).

What pip needs in the repo: `pyproject.toml` (name, which packages, and the
`[project.scripts]` list that makes each `qbi_` command), and the `qbi/`
folder with an `__init__.py` in it and in every subfolder.

## Before every run

    systemctl is-active qbi-runstop     # must say "active"

Button: press = stop, short press again = resume, hold 2 s = shut down.
The robot moves unless you add `--dry-run`. First run of anything: hold the
robot off the ground.

## Demos

Find, follow, bark (the main demo):

    qbi_bark --stream

Turns around looking for a person, barks when it sees one, eyes follow
them, walks up, barks again. Video: http://<robot-ip>:8080
`--max-stride 0.6` = slower, `--no-bark` = quiet, Ctrl+C = sit + stop.

Walk with the keyboard:

    qbi_walk --stand

w/s forward/back, a/d sideways, z/c turn, b bark, t stand/sit, SPACE stop, q quit.
Pose a leg in the browser:

    qbi_poser

Open http://<robot-ip>:8083, drag the foot or pick a preset, EXECUTE.

Eyes:

    qbi_eyes --angry      # change mood (the qbi-eyes service runs the eyes)
    qbi_eyes_gui          # buttons in the browser, :8084

## Phone / Mac app

`qbi_app` is the robot's end of the iPhone/Mac app: drive with thumbsticks
and watch the camera (teleop), start the find-follow-bark hunt, bark, talk
through the speaker, runstop, battery %. The service that runs it: see the
top of this file. `qbi_app --dry-run` = the app works but nothing moves.

The app finds the robot by Bonjour (`_qbi._tcp`, via avahi) or its address.
Ports: WebSocket 8765, camera 8080 (teleop only; the hunt does not stream).
No password: home Wi-Fi only. Messages: `qbi/app/PROTOCOL.md`.

Try it with no robot (laptop, fake camera and hunt):

    qbi_app --sim

While a mode is running its program owns the servos and the camera: put the
app in idle (or stop the service) before `qbi_bark` or `qbi_walk`.

## Tuning the gait

Try settings with keyboard walking; nothing is saved:

    qbi_walk --stand --stand-height 160 --stride-mm 45

At start it prints the gait, the speed at full stride, and how close a full
command gets any joint to its limit (`!!` = past it: shorten the stride or
lower the body).

| option | default | does |
|---|---|---|
| `--stand-height MM` | 160 | body height; lower = more leg reach, less tipping |
| `--stride-mm MM` | 45 | step length; speed = stride x freq |
| `--freq HZ` | 1.0 (trot) | steps per second |
| `--duty F` | 0.55 (trot) | time each foot is down; 0.55 = all four down briefly each step (steadier), 0.5 = never |
| `--step-height-mm MM` | 15 | foot lift |
| `--gait walk` | trot | slow 4-beat crawl, never tips |

The demo takes the same options. When a setting works, put it in
`qbi/params.py` (`STAND_HEIGHT_MM`, `MAX_STRIDE_MM`, `TROT_FREQ`,
`TROT_DUTY`, `MAX_STEP_HEIGHT_MM`).

## Calibration (after swapping a servo)

    qbi_calibrate_leg --leg FL
    qbi_zero
    qbi_jog

## Building a new robot / after a servo swap

These write servo EEPROM or files. In order, skip what doesn't apply:

    qbi_bus_bringup                 # new PHAT: UART, BUS_DIR, echo, ping (--gpio-only = no servos)
    qbi_servo_id --joint fl_knee    # new servo, ALONE on the bus and loose: ID, 250k, centre, lock
    qbi_servo_registers             # check SERVO_TUNED_REGISTERS; it prints the --set line to fix
    #   ... mount the servos and legs ...
    qbi_calibrate_leg --leg FL
    qbi_zero
    qbi_calibrate_camera            # optional, checkerboard, view on :8080

Writes need the runstop daemon running, or `QBI_NO_RUNSTOP=1` in front.
A replacement FL/RL knee servo has no Homing_Offset: recalibrate that knee.

Diagnostics (read only):

    qbi_scan                        # which ids answer (--baud 1000000 for new servos)
    qbi_status                      # live table: temp, load, faults, silent servos
    qbi_battery                     # battery volts off the servos (--all per servo)

## Tests (no robot needed)

    python3 -m pytest

## License

MIT, see [LICENSE](LICENSE).

Person detection uses [Ultralytics](https://github.com/ultralytics/ultralytics)
YOLOv8 and its `yolov8n.pt` weights, which are under AGPL-3.0. They are not
part of this repository: `setup.sh` downloads them from Ultralytics.
