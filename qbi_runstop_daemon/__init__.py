"""QBi_PHAT power button: runstop, clean shutdown, LED.

The daemon (qbi_runstop.py) owns the button and LED and publishes the
runstop state in /run/qbi. The bus side (runstop_guard.py, runstop_gate.py)
runs inside whichever script owns the servo bus, wired in by
qbi_hardware.feetech.FeetechQBi.open(). See runstop_link.py for the files
in between and the lease rule: torque only while a live daemon says RUN.
"""
