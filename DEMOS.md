# QBi demos — quick commands

Run from `~/repos/QBi_Core`. No `--hardware` = dry run (servos don't move).
Runstop service must be running: `systemctl is-active qbi-runstop`.
Button: press = stop, short press again = resume, hold 2 s = shut down.

## Find, follow, bark (the main demo)
    python3 -m qbi_behavior.qbi_find_follow_bark --hardware --stream
Turns around looking for a person, barks when it sees one, eyes follow
them, walks up to them, barks again. Video at http://10.1.10.208:8080.
`--no-bark` = silent. Ctrl+C sits it down.

## Walk with the keyboard
    python3 -m qbi_behavior.qbi_keyboard_teleop --hardware --stand
w/s forward/back, a/d sideways, z/c turn, b bark, t stand/sit,
SPACE stop, q quit.

## Pose a leg from the browser
    python3 -m qbi_hq.qbi_leg_poser --hardware
Open http://10.1.10.208:8083, drag the foot or pick a preset, EXECUTE.

## Eyes
    python3 -m qbi_eyes.qbi_eyes              # run the eyes
    python3 -m qbi_eyes.qbi_eyes --angry      # change mood of the running eyes
    python3 -m qbi_eyes.qbi_eyes_gui          # buttons in the browser, :8084

## Bark once
    mpg123 -q -o alsa -a plughw:Device,0 sounds/dog-bark.mp3
