"""Servo telemetry to CSV: one row per servo sample, failed reads included.

Written by the controller (`--servo-log PATH`) and by qbi_servo_status
(`--log PATH`), with the same columns, so a log from a walk and a log from
the bench read the same way.

What it is for: after a run, answering "what was that servo doing just
before it dropped / overheated / stalled?". Every poll attempt is a row --
a failed read is `ok=0` with the telemetry columns empty -- so a dropout
shows up as a run of empty rows for one servo, its temperature climb as a
column you can plot, and a stall as `error_deg` growing while `load` pins.

Cheap enough for the 50Hz loop: rows go into Python's file buffer and are
flushed at most once a second, so the loop never waits on the SD card.
"""

import csv
import time

COLUMNS = [
    "t_s",            # seconds since the log was opened (monotonic)
    "wall_time",      # time.time(), to line the log up with anything else
    "tick",           # controller tick, or poll number for the status tool
    "index",          # joint index into params.JOINT_NAMES
    "joint",
    "id",             # bus id
    "ok",             # 1 = the servo answered this poll, 0 = it did not
    "commanded_deg",  # last commanded angle for this joint (controller only)
    "measured_deg",   # Present_Position in logical degrees
    "error_deg",      # commanded - measured
    "position_steps",
    "velocity",
    "load",           # signed, 0-1000 = 0-100% of max torque
    "voltage",        # V at the servo
    "temperature_c",
    "current",        # raw Present_Current units
    "status",         # Status register byte
    "reply_error",    # error byte from the reply header
    "faults",         # both decoded, e.g. "overload|overcurrent"
]


class ServoLog:
    """Appends servo samples to a CSV file."""

    FLUSH_EVERY_S = 1.0

    def __init__(self, path, joint_names, servo_ids, to_degrees=None):
        """to_degrees(index, steps) -> logical degrees; ServoDriver's
        steps_to_degrees. Without it measured_deg/error_deg stay empty."""
        self.path = str(path)
        self.joint_names = list(joint_names)
        self.servo_ids = list(servo_ids)
        self.to_degrees = to_degrees
        self.rows = 0
        self._file = open(self.path, "w", newline="")
        self._writer = csv.writer(self._file)
        self._writer.writerow(COLUMNS)
        self._t0 = time.monotonic()
        self._last_flush = self._t0

    def write(self, index, state, tick=0, commanded_deg=None, now=None):
        """One sample. state is a ServoState, or None for a failed read."""
        now = time.monotonic() if now is None else now
        joint = self.joint_names[index] if index < len(self.joint_names) else ""
        sid = self.servo_ids[index] if index < len(self.servo_ids) else ""
        row = [f"{now - self._t0:.3f}", f"{time.time():.3f}", tick, index,
               joint, sid, 0 if state is None else 1,
               _fmt(commanded_deg)]
        if state is None:
            row += [""] * (len(COLUMNS) - len(row))
        else:
            measured = (None if self.to_degrees is None
                        else self.to_degrees(index, state.position))
            error = (None if measured is None or commanded_deg is None
                     else commanded_deg - measured)
            row += [_fmt(measured), _fmt(error), state.position,
                    state.velocity, state.load, f"{state.voltage:.1f}",
                    state.temperature, state.current, state.status,
                    getattr(state, "reply_error", 0),
                    "|".join(state.faults)]
        self._writer.writerow(row)
        self.rows += 1
        if now - self._last_flush >= self.FLUSH_EVERY_S:
            self._file.flush()
            self._last_flush = now

    def close(self):
        if self._file.closed:
            return
        self._file.flush()
        self._file.close()


def _fmt(value):
    return "" if value is None else f"{value:.2f}"
