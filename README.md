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

    python3 -m qbi.apps.bark_demo --hardware --stream

Turns around looking for a person, barks when it sees one, eyes follow
them, walks up, barks again. Video: http://10.1.10.208:8080
`--max-stride 0.6` = slower, `--no-bark` = quiet, Ctrl+C = sit + stop.

Walk with the keyboard:

    python3 -m qbi.apps.walk_keyboard --hardware --stand

w/s forward/back, a/d sideways, z/c turn, b bark, t stand/sit, SPACE stop, q quit.

Pose a leg in the browser:

    python3 -m qbi.apps.leg_poser --hardware

Open http://10.1.10.208:8083, drag the foot or pick a preset, EXECUTE.

Eyes:

    python3 -m qbi.apps.eyes --angry     # change mood (service runs the eyes)
    python3 -m qbi.apps.eyes_gui         # buttons in the browser, :8084

## Tuning the gait

Try settings with keyboard walking; nothing is saved:

    python3 -m qbi.apps.walk_keyboard --hardware --stand --stand-height 160 --stride-mm 45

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

    python3 -m qbi.calibration.leg_calibration --leg FL
    python3 -m qbi.calibration.zero_from_pose
    python3 -m qbi.calibration.jog

## Tests (no robot needed)

    python3 -m pytest
