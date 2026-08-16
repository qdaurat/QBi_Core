"""One-off bring-up tools: servo ID assignment, homing, camera calibration.

Run once per robot (or after a servo/horn swap), not as part of normal
operation. Everything here can write to hardware EEPROM or to
qbi_robot_parameters.py, so each script defaults to a dry run.
"""
