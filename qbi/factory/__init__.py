"""Building a new robot, or repairing one after a servo swap.

These tools write servo EEPROM or files, so run them deliberately, in order:

1. `bus_bringup`        a new PHAT: UART, BUS_DIR pin, echo, ping, timing
2. `servo_id`           each new servo, alone on the bus: ID, 250k, centre, lock
3. `servo_registers`    apply params.SERVO_TUNED_REGISTERS (the plain run checks)
4. mount the servos and legs
5. `qbi.calibration.leg_calibration`, then `qbi.calibration.zero_from_pose`
6. `calibrate_camera`   optional; writes paths.CAMERA_INTRINSICS

`scan` finds which IDs answer at a baud, for when something is missing.
"""
