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

# Commanded travel at or below this (steps) counts as "not moving" for
# coordinated moves, so the joint keeps full holding authority instead of a
# scaled-down velocity. 1 step is 0.09deg -- below the servo's own
# resolution, so nothing real is excluded.
STATIONARY_STEPS = 1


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

        # Last steps written, so command(sync_time=...) can work out how far
        # each joint has to travel. None until the first write or an explicit
        # sync_baseline().
        self._last_steps = None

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

    def command(self, joint_degrees, speed=None, sync_time=None, accel=None):
        """Write all 12 joint angles (logical degrees) to the bus at once.

        speed is Goal_Velocity in raw units; None uses params.SERVO_SPEED (0 =
        unlimited). Pass a positive value only to deliberately slow a move.

        sync_time (seconds) turns on COORDINATED motion: instead of one
        shared velocity, each servo is given its own, sized so that every
        joint finishes its move in that time and they all arrive TOGETHER.

        Why that matters. Goal_Velocity is an absolute rate, so a shared
        value makes every joint turn at the same deg/s -- and a joint with
        twice the travel takes twice as long. The foot then cannot follow
        the straight line the IK asked for, because the thigh reaches its
        target and parks while the shin is still swinging. Measured on this
        robot: a commanded straight 25mm lift bowed 8.6mm backwards mid-move
        purely from hip_fe finishing 130ms before the knee. Velocity
        proportional to travel takes that to zero.

        This is ordinary joint-space linear interpolation -- the same
        time-scaling any CNC or industrial arm does for a coordinated move.

        accel writes the SRAM Acceleration register (0-254) alongside the
        move; None leaves whatever the servo already holds. It is worth a
        sweep: velocity scaling only governs the cruise, and the joints on
        this robot spend much of a swing still ramping. Fitted ceiling is
        ~432deg/s2, which the knee's demand crosses at WALK_FREQ 0.30 --
        exactly where the gait stops tracking. 0 does NOT mean "no limit"
        here, it means "defer to Acceleration_Multiplier".
        """
        if len(joint_degrees) != len(self.servo_ids):
            raise ValueError(
                f"expected {len(self.servo_ids)} joint angles, "
                f"got {len(joint_degrees)}")
        steps = [self.degrees_to_steps(i, d) for i, d in enumerate(joint_degrees)]

        if speed is None:
            speed = self.speed
        if sync_time is not None and sync_time > 0 and self._last_steps is not None:
            speed = self._sync_speeds(steps, sync_time, speed)

        self.bus.sync_write_positions(self.servo_ids, steps, speed=speed,
                                      accel=accel)
        self._last_steps = steps
        return steps

    def _sync_speeds(self, steps, sync_time, base_speed):
        """Per-servo Goal_Velocity so every joint lands at sync_time.

        Velocity is in raw steps/s, so a moving joint's is just its own
        travel divided by the time allowed.

        A joint that is NOT moving keeps `base_speed` instead of a scaled
        one. Velocity is a limit, not a demand, and a stationary joint still
        needs authority to HOLD its position against load -- scaling it to
        near-zero does not keep it still, it makes it soft. Measured: giving
        stationary hip_aa a velocity of 1 (0.09deg/s) let it sag 0.33deg,
        because correcting even that much would have taken 3.7 seconds. On
        the base speed it holds to 0.02deg. Coordination only means anything
        between joints that are actually moving.
        """
        out = []
        for now, before in zip(steps, self._last_steps):
            travel = abs(now - before)
            if travel <= STATIONARY_STEPS:
                out.append(base_speed)
            else:
                out.append(max(1, int(round(travel / sync_time))))
        return out

    def sync_baseline(self, steps=None):
        """Seed the 'where we were' reference sync_time scaling needs.

        Called with nothing, it reads the servos. Without a baseline the
        first command after open() has no travel to size velocities from, so
        command() falls back to the shared speed for that one write.
        """
        if steps is None:
            states = self.read_all_states()
            if any(state is None for state in states):
                return False
            steps = [state.position for state in states]
        self._last_steps = list(steps)
        return True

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
        # The FRESH result, not the cache. Returning the cache here made a
        # failed read indistinguishable from a good one the moment a servo
        # had replied even once, because the stale entry is not None -- which
        # silently blinded the dropout detector to exactly the servo it
        # exists to catch. The cache is still updated above for
        # measured_degrees() and friends, which do want last-known-good.
        return index, state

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
