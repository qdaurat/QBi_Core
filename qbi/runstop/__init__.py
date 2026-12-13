"""QBi_PHAT power button: runstop, clean shutdown, LED.

`daemon` (a root systemd service) owns the button and LED and publishes the
runstop state in /run/qbi. `guard` and `gate` run inside whichever process
owns the servo bus, wired in by qbi.hardware.feetech.FeetechQBi.open().
`link` holds the files in between and the lease rule: torque only while a
live daemon says RUN.
"""
