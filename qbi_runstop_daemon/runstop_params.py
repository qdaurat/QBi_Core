"""Constants for the runstop daemon and the bus-side guard.

Kept here rather than in qbi_robot_parameters.py on purpose: these are not
robot geometry or calibration, nobody is expected to tune them, and they
belong to this one feature. The servo port and BUS_DIR pin still come from
qbi_robot_parameters, because those are facts about the robot.
"""

# -- the button and its LED (QBi_PHAT V0) ------------------------------------
# GPIO22 = LTC2955 ~INT (J1 pin 15, R2 pull-up). While the board is on, a press
# pulls it low 32 ms after the press (the chip's own debounce) and it goes high
# the moment the button is released (LTC2955 datasheet, Operation, fig. 4).
BUTTON_INT_GPIO = 22
# GPIO23 = button LED through Q7 (J1 pin 16). High = lit. R27 pulls Q7's gate
# up, so the LED is ON whenever nothing drives the pin -- including before
# Linux boots and after this daemon exits.
BUTTON_LED_GPIO = 23
# Header GPIOs sit on gpiochip4 ("pinctrl-rp1") on a Pi 5.
BUTTON_GPIO_CHIP = 4
# Extra debounce on top of the LTC2955's 32 ms, in microseconds. Small, since
# the chip already debounces; it only filters edge noise on the trace.
BUTTON_DEBOUNCE_US = 5000

# Name of the kernel LED made by `dtoverlay=gpio-led,gpio=23,label=qbi_button`.
# The kernel's `timer` trigger then does the blinking, and keeps blinking
# through shutdown after every userspace process (this one included) is gone.
LED_SYSFS_NAME = "qbi_button"

# -- press timing --------------------------------------------------------------
# Held this long -> clean shutdown starts, LED goes to the fast blink. The
# LTC2955 cuts power in hardware at ~5.3 s (64 ms + 5.2 s/uF x C2 = 1 uF), so
# the user has ~3.3 s to see the fast blink and let go.
SHUTDOWN_HOLD_S = 2.0
# A press released before this resumes from a runstop. Between this and
# SHUTDOWN_HOLD_S a release does nothing: ambiguous, so stay stopped.
RESUME_MAX_PRESS_S = 1.0

# -- LED patterns (Hz) -----------------------------------------------------------
RUNSTOP_BLINK_HZ = 1.0
SHUTDOWN_BLINK_HZ = 5.0

# -- the daemon <-> bus-owner link -------------------------------------------------
# tmpfs directory made by systemd (RuntimeDirectory=qbi, group dialout, 0775).
# QBI_RUNSTOP_DIR in the environment overrides it (tests use a temp dir).
RUNSTOP_DIR = "/run/qbi"
STATE_FILE = "runstop"          # mmap'd, written only by the daemon
OWNER_FILE = "bus_owner"        # JSON, written only by the bus owner
# The daemon renews its heartbeat this often...
HEARTBEAT_S = 0.05
# ...and torque is allowed only while the heartbeat is younger than this. A
# dead, hung or starved daemon therefore reads as a runstop -- that is the
# "torque needs a live daemon" rule. 10 missed heartbeats.
LEASE_S = 0.5
# The bus owner's watcher thread polls the state this often. It is what makes
# an IDLE owner (a script sitting at input() with torque on) still comply.
WATCH_PERIOD_S = 0.005
# How long the daemon waits for the bus owner to confirm the torque-off before
# killing it and doing the torque-off itself. A healthy owner answers in a few
# ms (at worst one 12-servo sync-read, ~13 ms, holding the port lock).
ACK_TIMEOUT_S = 0.1
# After SIGKILL, how long to wait for the process to die and release the port.
KILL_WAIT_S = 0.3
# Torque-off is broadcast this many times: one 8-byte packet is ~0.3 ms at
# 250k, and nothing replies to a broadcast, so repetition is the only defence
# against one being corrupted.
TORQUE_OFF_REPEATS = 3

# Abstract UNIX datagram socket for --trigger / --clear / --status (no file,
# same pattern as qbi_eyes' EYES_SOCKET).
CONTROL_SOCKET = "\0qbi_runstop"

# Bypass for factory and bench work (ID assignment, register writes) when the
# daemon is not running. Prints a loud banner whenever it is used.
BYPASS_ENV = "QBI_NO_RUNSTOP"
