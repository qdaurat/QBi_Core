"""ServoDriver: logical joint degrees in, raw servo steps out.

The one implementation of the calibration math (safe-range clamp -> zero
shift -> motor direction -> calibration offset -> steps). Callers speak
logical degrees in ik.py's convention, 12 values in params.JOINT_NAMES order
(FL, FR, RL, RR x hip_aa, hip_fe, knee); steps (0-4095, centre 2048) exist
only here and in the feetech package.
"""

import time

from qbi.hardware.feetech import FeetechQBi
from qbi import params

STEPS_PER_DEG = 4096.0 / 360.0
CENTER_STEPS = 2048

# Travel at or below this (steps, 0.09 deg each) counts as stationary in a
# coordinated move, so the joint keeps full holding authority.
STATIONARY_STEPS = 1


def joint_type(index):
    """Joint index (0-11) -> "hip_aa" / "hip_fe" / "knee"."""
    return params.JOINT_TYPES[index % 3]


def zero_shift_deg(index):
    """Added to a joint's calibrated angle: params.KNEE_STRAIGHT_DEG for a
    knee, 0 otherwise.

    A knee calibrated "straight by eye" sits KNEE_STRAIGHT_DEG off the IK's
    straight (knee axis -> foot in line with the thigh) because the shin is
    bent. Applied live in both conversions, so changing the parameter moves
    every knee without recalibrating.
    """
    if joint_type(index) == "knee":
        return float(params.KNEE_STRAIGHT_DEG)
    return 0.0


def safe_range_deg(index):
    """Safe (lo, hi) in logical degrees for one joint index.

    Module-level so the gait tests can sweep against it without a driver.
    """
    return params.SAFE_RANGE_DEG_BY_JOINT_TYPE[joint_type(index)]


class ServoDriver:
    """Owns the servo bus and the degrees<->steps conversion.

    As a context manager, __exit__ disables torque, so a crash mid-gait drops
    the robot limp instead of leaving 12 servos straining.
    """

    def __init__(self, port=params.SERIAL_PORT, speed=params.SERVO_SPEED,
                 verbose=True, runstop=True):
        self.servo_ids = list(params.SERVO_IDS)
        self.joint_names = params.JOINT_NAMES
        self.calib_offsets = params.CALIB_OFFSETS
        self.motor_dirs = params.MOTOR_DIRS
        # Goal_Velocity in raw units. 0 = UNLIMITED, not stopped. Any limit
        # here is below what a trot needs and makes the robot jitter in place.
        self.speed = speed
        self.verbose = verbose

        # runstop=True: torque only while the button daemon is alive and says
        # RUN (qbi.runstop). False / $QBI_NO_RUNSTOP=1 for bench work.
        self.bus = FeetechQBi(port=port, baud=params.BAUD_RATE,
                              tx_tail_us=params.BUS_TX_TAIL_US,
                              servo_ids=self.servo_ids, runstop=runstop)
        self._is_open = False

        # Telemetry polls one daisy chain (3 servos) per call, round-robin:
        # all 12 every 50 Hz tick would not fit.
        self.poll_groups = [list(c) for c in params.SERVO_CHAINS.values()]
        self._next_group = 0

        self._last_clamp_warn = 0.0

        # Last steps written, so command(sync_time=...) knows each joint's
        # travel. None until the first write or sync_baseline().
        self._last_steps = None

    # -- lifecycle -----------------------------------------------------------

    def open(self):
        self.bus.open()
        self._is_open = True
        if self.verbose:
            print(f"ServoDriver: bus open, {len(self.servo_ids)} servos "
                  f"{self.servo_ids}")
        return self

    def close(self, relax=True):
        """Close the bus, by default torque-disabling every servo first."""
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

    # -- runstop (qbi.runstop) -----------------------------------------------

    @property
    def _runstop_guard(self):
        return getattr(self.bus, "runstop_guard", None)

    @property
    def runstopped(self):
        """True while the runstop gate is shut: position writes are dropped
        and the servos have been told torque off."""
        guard = self._runstop_guard
        return guard is not None and guard.latched

    @property
    def runstop_clear(self):
        """True when the daemon would allow torque again (the gate stays
        shut until resume_after_runstop())."""
        guard = self._runstop_guard
        return guard is None or guard.clear_to_resume

    @property
    def runstop_reason(self):
        guard = self._runstop_guard
        return "" if guard is None else guard.reason

    def resume_after_runstop(self, measured_first=True):
        """Reopen the gate after the daemon says RUN again.

        With measured_first, the MEASURED positions are commanded at once, so
        torque engages where the robot lies instead of snapping to a stale
        goal. If any servo cannot be read the gate is shut again and this
        returns False: re-energising blind is worse than staying limp.
        """
        guard = self._runstop_guard
        if guard is None:
            return True
        if not guard.resume():
            return False
        if measured_first:
            current = self.measured_degrees()
            if current is None:
                guard.latch("resume aborted: not every servo answered")
                return False
            self.command(current)
        return True

    def latch_runstop(self, why):
        """Shut the gate from the application side (torque off at once)."""
        guard = self._runstop_guard
        if guard is not None:
            guard.latch(why)

    # -- commanding ----------------------------------------------------------

    def degrees_to_steps(self, index, degrees):
        """One joint's logical degrees -> raw steps, clamped to the safe
        range first (the range is in the IK's logical frame)."""
        lo, hi = safe_range_deg(index)
        clamped = max(lo, min(hi, degrees))
        if clamped != degrees:
            self._warn_clamp(index, degrees, clamped, lo, hi)
        corrected = ((clamped - zero_shift_deg(index)) * self.motor_dirs[index]
                     + self.calib_offsets[index])
        return CENTER_STEPS + int(corrected * STEPS_PER_DEG)

    def steps_to_degrees(self, index, steps):
        """Inverse of degrees_to_steps, unclamped: this reports reality."""
        raw_deg = (steps - CENTER_STEPS) / STEPS_PER_DEG
        return ((raw_deg - self.calib_offsets[index]) * self.motor_dirs[index]
                + zero_shift_deg(index))

    def command(self, joint_degrees, sync_time=None):
        """Write all 12 joint angles (logical degrees) in one packet.

        sync_time (seconds) makes the move COORDINATED: each servo gets its
        own Goal_Velocity, sized so every joint finishes in that time. With
        one shared velocity a joint with twice the travel arrives twice as
        late, and the foot bows off the line the IK asked for (measured: a
        straight 25 mm lift bowed 8.6 mm because hip_fe finished 130 ms
        before the knee).
        """
        if len(joint_degrees) != len(self.servo_ids):
            raise ValueError(
                f"expected {len(self.servo_ids)} joint angles, "
                f"got {len(joint_degrees)}")
        steps = [self.degrees_to_steps(i, d) for i, d in enumerate(joint_degrees)]

        speed = self.speed
        if sync_time is not None and sync_time > 0 and self._last_steps is not None:
            speed = self._sync_speeds(steps, sync_time, speed)

        self.bus.sync_write_positions(self.servo_ids, steps, speed=speed)
        self._last_steps = steps
        return steps

    def _sync_speeds(self, steps, sync_time, base_speed):
        """Per-servo Goal_Velocity (steps/s) so every joint lands at sync_time.

        A joint that is not moving keeps `base_speed`. Velocity is a limit,
        not a demand: scaled towards zero, a still joint does not hold, it
        goes soft (measured: hip_aa at velocity 1 sagged 0.33 deg).
        """
        out = []
        for now, before in zip(steps, self._last_steps):
            travel = abs(now - before)
            if travel <= STATIONARY_STEPS:
                out.append(base_speed)
            else:
                out.append(max(1, int(round(travel / sync_time))))
        return out

    def sync_baseline(self):
        """Read the servos as the 'where we were' for sync_time scaling.

        Without it the first command after open() has no travel to size
        velocities from and uses the shared speed. False if a servo is silent.
        """
        states = self.read_all_states()
        if any(state is None for state in states):
            return False
        self._last_steps = [state.position for state in states]
        return True

    def measured_degrees(self):
        """Every servo's current position in logical degrees, read fresh.

        None if any servo does not answer: the caller uses this to decide
        where it is safe to start moving from, and a partial picture is
        worse than none.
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

    # -- reading -------------------------------------------------------------

    def poll_group(self):
        """Sync-read the next chain in self.poll_groups. Call once per
        telemetry tick.

        Returns [(index, ServoState or None), ...], None for a servo that did
        not answer THIS time; a stale value would hide exactly the dropout
        the health monitor exists to catch. Never raises: a bus error comes
        back as the whole group missing, so it cannot stall the gait.
        """
        group = self.poll_groups[self._next_group]
        self._next_group = (self._next_group + 1) % len(self.poll_groups)
        try:
            states = self.bus.read_states([self.servo_ids[i] for i in group])
        except Exception:
            states = [None] * len(group)
        return list(zip(group, states))

    def read_all_states(self):
        """Every servo's state: one sync-read of all 12 (~12 ms at 250k).

        Too slow for the 50 Hz loop; for startup and measured_degrees(). A
        servo the sync-read missed gets one individual read, so a glitch is
        not mistaken for a dead servo.
        """
        try:
            states = self.bus.read_states(self.servo_ids)
        except Exception:
            states = [None] * len(self.servo_ids)
        for i, state in enumerate(states):
            if state is None:
                try:
                    states[i] = self.bus.read_state(self.servo_ids[i])
                except Exception:
                    states[i] = None
        return states

    def battery_voltage(self):
        """Supply voltage read off the first servo, a battery proxy."""
        try:
            state = self.bus.read_state(self.servo_ids[0])
            return None if state is None else state.voltage
        except Exception:
            return None
