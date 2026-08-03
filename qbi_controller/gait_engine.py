"""Quadruped gait generator.

Produces foot targets in the frame ik_solver.QBiKinematics.solve_leg_ik
expects: (x, y, z) in mm, relative to that leg's HIP JOINT, where
  x: + forward
  y: - outboard for LEFT legs (FL/RL), + outboard for RIGHT legs (FR/RR)
  z: + up, so a foot on the ground is negative

update() returns a list of 4 (x, y, z) tuples indexed by the leg convention
used everywhere else in this repo: 0=FL, 1=FR, 2=RL, 3=RR.

The engine is pure math -- no servos, no IK, no I/O -- so it can be unit
tested and dry-run without a robot attached.
"""

import math
import time

from qbi_hardware import qbi_robot_parameters as params

# Leg index constants, matching qbi_robot_parameters.JOINT_NAMES ordering.
FL, FR, RL, RR = 0, 1, 2, 3
LEG_NAMES = ("FL", "FR", "RL", "RR")
LEFT_LEGS = (FL, RL)

# Gait definitions.
#   phases: per-leg offset into the cycle (0..1), indexed FL, FR, RL, RR.
#   duty:   fraction of the cycle a foot spends on the ground. Higher = more
#           feet down at once = more stable but slower.
#   freq:   default cycle frequency in Hz.
#
# trot  -- diagonal pairs move together (FL+RR, then FR+RL). The default:
#          fast, self-balancing, and what the old walking_node did.
# walk  -- 4-beat lateral sequence FL, RR, FR, RL with a 0.75 duty, so three
#          feet are down at any moment. Slow but statically stable.
# bound -- front pair then rear pair. Fastest, least stable; mostly for fun.
GAITS = {
    "trot":  {"phases": (0.00, 0.50, 0.50, 0.00), "duty": 0.50, "freq": 1.5},
    "walk":  {"phases": (0.00, 0.50, 0.75, 0.25), "duty": 0.75, "freq": 1.0},
    "bound": {"phases": (0.00, 0.00, 0.50, 0.50), "duty": 0.45, "freq": 2.0},
}
DEFAULT_GAIT = "trot"


class GaitEngine:
    """Generates foot trajectories for a 12-DOF quadruped."""

    def __init__(self, gait=DEFAULT_GAIT, stand_height_mm=150.0,
                 sit_height_mm=70.0, stance_width_mm=None):
        # Body height is stored POSITIVE (distance hip->ground); the foot
        # target z is its negation. Keeping it positive here avoids a pile of
        # sign errors when blending toward "taller" or "shorter".
        self.stand_height = stand_height_mm
        self.sit_height = sit_height_mm
        self.stance_width = (stance_width_mm if stance_width_mm is not None
                             else params.HIP_LINK_MM)

        self.max_stride_mm = 60.0
        self.max_turn_mm = 40.0
        self.max_step_height_mm = 25.0

        # Smoothing factors per 50Hz tick. Lower = smoother but laggier.
        self.locomotion_smoothing = 0.10
        self.height_smoothing = 0.05

        # Below this combined speed the robot stops picking its feet up at
        # all, so "stick centered" means "stand still" rather than "march".
        self.min_speed_for_steps = 3.0

        self.set_gait(gait)

        self._target_stride = 0.0
        self._stride = 0.0
        self._target_turn = 0.0
        self._turn = 0.0

        self.standing = False
        self._target_height = self.sit_height
        self._height = self.sit_height

        self._phase_accum = 0.0
        self._last_update = None

    # -- configuration -----------------------------------------------------

    def set_gait(self, name):
        """Switch gait pattern. Unknown names are ignored (returns False)."""
        if name not in GAITS:
            return False
        spec = GAITS[name]
        self.gait_name = name
        self.phases = spec["phases"]
        self.duty = spec["duty"]
        self.frequency = spec["freq"]
        return True

    def set_stand(self, standing):
        """True = stand at stand_height, False = sit down."""
        self.standing = bool(standing)
        self._target_height = self.stand_height if self.standing else self.sit_height

    def toggle_stand(self):
        self.set_stand(not self.standing)
        return self.standing

    def set_command(self, stride, turn):
        """Set locomotion intent from normalized inputs in [-1, 1].

        stride: +1 full speed forward, -1 full speed backward.
        turn:   +1 full rate right, -1 full rate left.
        """
        self._target_stride = _clamp_unit(stride) * self.max_stride_mm
        self._target_turn = _clamp_unit(turn) * self.max_turn_mm

    # -- state readouts ----------------------------------------------------

    @property
    def stride_mm(self):
        return self._stride

    @property
    def turn_mm(self):
        return self._turn

    @property
    def body_height_mm(self):
        return self._height

    @property
    def speed(self):
        """Combined magnitude of translation + rotation, in mm of stride."""
        return abs(self._stride) + abs(self._turn)

    def stride_for_leg(self, leg):
        """Signed stride length this leg is currently taking, in mm.

        Differential steering lives here: a positive turn lengthens the left
        legs' stride and shortens the right's. Spinning in place (stride 0,
        turn full) gives the two sides equal magnitude and OPPOSITE sign.
        """
        return self._stride + (self._turn if leg in LEFT_LEGS else -self._turn)

    # -- the main tick -----------------------------------------------------

    def update(self, dt=None):
        """Advance one control tick and return 4 foot targets [(x, y, z), ...].

        dt is the elapsed time in seconds; if omitted it's measured from the
        wall clock. Passing dt explicitly makes the engine deterministic,
        which is what the dry-run and tests use.
        """
        if dt is None:
            now = time.monotonic()
            dt = 0.0 if self._last_update is None else now - self._last_update
            self._last_update = now

        # Blend toward the commanded targets so stick slams don't become
        # step changes at the servos.
        self._stride += (self._target_stride - self._stride) * self.locomotion_smoothing
        self._turn += (self._target_turn - self._turn) * self.locomotion_smoothing
        self._height += (self._target_height - self._height) * self.height_smoothing

        # Advance gait phase by elapsed time rather than absolute wall clock,
        # so changing self.frequency mid-run doesn't make the phase jump.
        self._phase_accum = (self._phase_accum + dt * self.frequency) % 1.0

        # Feet only leave the ground once there's real speed commanded, and
        # step height ramps in proportionally so slow walking isn't a march.
        if self.speed < self.min_speed_for_steps or not self.standing:
            step_height = 0.0
        else:
            ramp = min(1.0, self.speed / (2.0 * self.min_speed_for_steps))
            step_height = self.max_step_height_mm * ramp

        ground_z = -self._height
        targets = []
        for leg in (FL, FR, RL, RR):
            x, z = self._foot_xz(leg, self.stride_for_leg(leg),
                                 step_height, ground_z)
            y = -self.stance_width if leg in LEFT_LEGS else self.stance_width
            targets.append((x, y, z))
        return targets

    def _foot_xz(self, leg, stride, step_height, ground_z):
        """One leg's (x, z) for the current phase.

        Stance runs first (foot planted, sliding backward relative to the
        body), then swing lifts it and carries it forward again.
        """
        if not self.standing:
            # Sitting: park every foot directly under its hip.
            return 0.0, ground_z

        cycle = (self._phase_accum + self.phases[leg]) % 1.0
        half = stride / 2.0

        if cycle < self.duty:
            # STANCE: on the ground, travelling from +half to -half.
            p = cycle / self.duty if self.duty > 0 else 0.0
            return half - stride * p, ground_z

        # SWING: in the air, returning from -half to +half along a sine arc.
        swing_span = 1.0 - self.duty
        p = (cycle - self.duty) / swing_span if swing_span > 0 else 0.0
        x = -half + stride * p
        z = ground_z + math.sin(p * math.pi) * step_height
        return x, z


def _clamp_unit(value):
    return max(-1.0, min(1.0, value))
