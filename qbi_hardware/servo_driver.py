"""Servo bus wrapper: logical joint degrees in, raw servo steps out.

All the calibration math (safe-range clamp -> motor direction -> calibration
offset -> steps) lives here, so every caller -- gait controller, behaviors,
bench scripts -- goes through exactly one implementation of it.

Frame/unit contract:
  - Callers speak LOGICAL DEGREES in ik_solver.py's convention, 12 values in
    qbi_robot_parameters.JOINT_NAMES order (FL, FR, RL, RR x aa/fe/knee).
  - Steps (0-4095, center 2048) exist only inside this file and the feetech
    package below it.
"""

import time

from .feetech import FeetechQBi
import qbi_robot_parameters as params

STEPS_PER_DEG = 4096.0 / 360.0
CENTER_STEPS = 2048


def joint_type(index):
    """Servo/joint index (0-11) -> joint type ("hip_aa"/"hip_fe"/"knee").

    The 12 joints are stored as 4 legs x 3 joints in a flat list, so the
    type is just the position within each group of three -- see
    qbi_robot_parameters.JOINT_NAMES for the ordering this relies on.
    """
    return params.JOINT_TYPES[index % 3]


def safe_range_deg(index):
    """Safe (lo, hi) in IK-logical degrees for one joint index.

    Deliberately a module-level function, not a ServoDriver method, so it can
    be reached without constructing a driver: ServoDriver clamps with it on
    the live command path below, and qbi_dev_tests/test_gait_engine.py sweeps
    the whole gait envelope against it. That test is hardware-free and
    imports it lazily, inside the one test that needs it, to keep pyserial
    off the suite's module-level import path.

    It lives here rather than in qbi_robot_parameters because that file is
    data only -- every name in it is a value you can read or edit without
    running anything. One shared implementation, though: the alternative is
    each caller writing `SAFE_RANGE_DEG_BY_JOINT_TYPE[JOINT_TYPES[i % 3]]`
    inline, and a duplicated `% 3` is exactly what drifts silently.
    """
    return params.SAFE_RANGE_DEG_BY_JOINT_TYPE[joint_type(index)]


class ServoDriver:
    """Owns the serial bus and the degrees<->steps conversion.

    Usable as a context manager, which is the recommended form -- __exit__
    disables torque so a crash mid-gait drops the robot limp instead of
    leaving 12 servos straining against whatever pose they died in.
    """

    def __init__(self, port=params.SERIAL_PORT, baud=params.BAUD_RATE,
                 tx_tail_us=params.BUS_TX_TAIL_US,
                 servo_ids=None, speed=params.SERVO_SPEED, verbose=True):
        self.servo_ids = list(servo_ids if servo_ids is not None else params.SERVO_IDS)
        self.joint_names = params.JOINT_NAMES
        self.calib_offsets = params.CALIB_OFFSETS
        self.motor_dirs = params.MOTOR_DIRS
        self.speed = speed
        self.verbose = verbose

        self.bus = FeetechQBi(port=port, baud=baud, tx_tail_us=tx_tail_us,
                              servo_ids=self.servo_ids)
        self._is_open = False

        # Round-robin read state: polling all 12 servos every tick is too slow
        # for a 50Hz bus, so we refresh one per tick and serve the rest from
        # cache -- same strategy the old ROS hardware_node used.
        self._state_cache = [None] * len(self.servo_ids)
        self._next_read_index = 0

        # Populated by command(); used by the clamp warning throttle.
        self._last_clamp_warn = 0.0

    # -- lifecycle ---------------------------------------------------------

    def open(self):
        self.bus.open()
        self._is_open = True
        if self.verbose:
            print(f"ServoDriver: bus open, {len(self.servo_ids)} servos "
                  f"{self.servo_ids}")
        return self

    def close(self, relax=True):
        """Close the bus. By default torque-disables every servo first."""
        if not self._is_open:
            return
        if relax:
            self.relax()
        try:
            self.bus.close()
        finally:
            self._is_open = False
            if self.verbose:
                print("ServoDriver: bus closed")

    def relax(self):
        """Torque-disable all servos (robot goes limp)."""
        for sid in self.servo_ids:
            try:
                self.bus.sync_write_torque(sid, False)
            except Exception as exc:
                print(f"ServoDriver: failed to relax servo {sid}: {exc}")

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    # -- commanding --------------------------------------------------------

    def degrees_to_steps(self, index, degrees):
        """Convert one joint's logical degrees to a raw servo step count.

        Applies the safe-range clamp BEFORE calibration, so the bound is
        expressed in the same logical frame the IK emits.
        """
        lo, hi = safe_range_deg(index)
        clamped = max(lo, min(hi, degrees))
        if clamped != degrees:
            self._warn_clamp(index, degrees, clamped, lo, hi)
        corrected = (clamped * self.motor_dirs[index]) + self.calib_offsets[index]
        return CENTER_STEPS + int(corrected * STEPS_PER_DEG)

    def steps_to_degrees(self, index, steps):
        """Inverse of degrees_to_steps (no clamp -- this reports reality)."""
        raw_deg = (steps - CENTER_STEPS) / STEPS_PER_DEG
        return (raw_deg - self.calib_offsets[index]) * self.motor_dirs[index]

    def command(self, joint_degrees, speed=None):
        """Write all 12 joint angles (logical degrees) to the bus at once.

        speed is Goal_Velocity in raw units; None uses params.SERVO_SPEED (0 =
        unlimited). Pass a positive value only to deliberately slow a move.
        """
        if len(joint_degrees) != len(self.servo_ids):
            raise ValueError(
                f"expected {len(self.servo_ids)} joint angles, "
                f"got {len(joint_degrees)}")
        steps = [self.degrees_to_steps(i, d) for i, d in enumerate(joint_degrees)]
        self.bus.sync_write_positions(
            self.servo_ids, steps,
            speed=self.speed if speed is None else speed)
        return steps

    def measured_degrees(self):
        """Every servo's CURRENT position in logical degrees, read fresh.

        Returns None if any servo doesn't answer -- a partial picture is
        worse than none here, because the caller uses this to decide where
        it is safe to start moving from.
        """
        states = self.read_all_states()
        if any(state is None for state in states):
            return None
        return [self.steps_to_degrees(i, state.position)
                for i, state in enumerate(states)]

    def _warn_clamp(self, index, requested, clamped, lo, hi):
        now = time.monotonic()
        if now - self._last_clamp_warn < 1.0:
            return
        self._last_clamp_warn = now
        print(f"ServoDriver: {self.joint_names[index]} commanded "
              f"{requested:.1f}deg clamped to {clamped:.1f}deg "
              f"(safe range {lo}..{hi})")

    # -- reading -----------------------------------------------------------

    def poll_one(self):
        """Refresh one servo's cached state. Call once per control tick.

        Returns the (index, ServoState) just refreshed, or (index, None) if
        the read failed. Read errors are non-fatal by design: a dropped
        packet must not stall the gait loop.
        """
        index = self._next_read_index
        sid = self.servo_ids[index]
        try:
            state = self.bus.read_state(sid)
            if state is not None:
                self._state_cache[index] = state
        except Exception:
            state = None
        self._next_read_index = (self._next_read_index + 1) % len(self.servo_ids)
        return index, self._state_cache[index]

    def read_all_states(self):
        """Blocking read of every servo. Too slow for the 50Hz loop -- this
        is for startup checks and diagnostics, not for use inside a gait."""
        states = []
        for sid in self.servo_ids:
            try:
                states.append(self.bus.read_state(sid))
            except Exception:
                states.append(None)
        self._state_cache = states
        return states

    def cached_states(self):
        """Latest known ServoState per servo (may be stale/None)."""
        return list(self._state_cache)

    def cached_positions_deg(self):
        """Latest known joint positions in logical degrees (None where unknown)."""
        out = []
        for i, state in enumerate(self._state_cache):
            out.append(None if state is None else self.steps_to_degrees(i, state.position))
        return out

    def battery_voltage(self):
        """Supply voltage read off the first servo, used as a battery proxy."""
        try:
            state = self.bus.read_state(self.servo_ids[0])
            return None if state is None else state.voltage
        except Exception:
            return None
