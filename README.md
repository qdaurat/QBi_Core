# QBi_core — quick guide

Quadruped on a Pi 5. Finds a person, eyes look at them, walks up, barks.

## Setup (once, on the robot)

    cd ~/repos/QBi_core
    ./setup.sh check      # shows what's missing, changes nothing
    ./setup.sh            # installs everything (asks for sudo)
    sudo reboot

`./setup.sh` does: apt packages, torch + YOLO, PHAT boot config, builds the
camera library (~10 min), speaker volume, and the two services:
- `qbi-runstop` — the PHAT button. Servos won't move without it.
- `qbi-eyes` — runs both OLED eyes.

Only one repo's runstop service at a time: running `./setup.sh services`
here replaces the old QBi_Core one.

## Before every run

    systemctl is-active qbi-runstop     # must say "active"

Button: press = stop, short press again = resume, hold 2 s = shut down.
No `--hardware` = dry run, nothing moves. First run of anything: hold the
robot off the ground.

## Demos

Find, follow, bark (the main demo):

    python3 -m qbi.apps.demo --hardware --stream

Turns around looking for a person, barks when it sees one, eyes follow
them, walks up, barks again. Video: http://10.1.10.208:8080
`--max-stride 1.0` = walk faster, `--no-bark` = quiet, Ctrl+C = sit + stop.

Walk with the keyboard:

    python3 -m qbi.apps.walk_keyboard --hardware --stand

w/s forward/back, a/d sideways, z/c turn, b bark, t stand/sit, SPACE stop, q quit.

Pose a leg in the browser:

    python3 -m qbi.apps.leg_poser --hardware

Open http://10.1.10.208:8083, drag the foot or pick a preset, EXECUTE.

Eyes:

    python3 -m qbi.apps.eyes --angry     # change mood (service runs the eyes)
    python3 -m qbi.apps.eyes_gui         # buttons in the browser, :8084

## Calibration (after swapping a servo)

    python3 -m qbi.calibration.leg_calibration --leg FL
    python3 -m qbi.calibration.zero_from_pose
    python3 -m qbi.calibration.jog

## Tests (no robot needed)

    python3 -m pytest
