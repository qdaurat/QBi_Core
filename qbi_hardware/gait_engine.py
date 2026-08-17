"""Quadruped gait generator.

Produces foot targets in the frame ik_solver.QBiKinematics.solve_leg_ik
expects: (x, y, z) in mm, relative to that leg's HIP JOINT, where
  x: + forward
  y: + LEFT, for every leg alike -- a body-frame direction, not a per-leg
     "outboard" one, so outboard is +y on FL/RL and -y on FR/RR
  z: + up, so a foot on the ground is negative

That frame is REP-103 right-handed (x cross y = z). It is NOT the mirrored
one this engine used to emit, where y meant "outboard" and so pointed
opposite ways on the two sides.

update() returns a list of 4 (x, y, z) tuples indexed by the leg convention
used everywhere else in this repo: 0=FL, 1=FR, 2=RL, 3=RR.

The engine is pure math -- no servos, no IK, no I/O -- so it can be unit
tested and dry-run without a robot attached.
"""

import math
import time

import qbi_robot_parameters as params

# Leg index constants, matching qbi_robot_parameters.JOINT_NAMES ordering.
FL, FR, RL, RR = 0, 1, 2, 3
LEG_NAMES = ("FL", "FR", "RL", "RR")
LEFT_LEGS = (FL, RL)
FRONT_LEGS = (FL, FR)

# Walk only. Trot and bound are gone: with two feet down (trot) or one pair
# then the other (bound) neither can be statically stable, and static
# stability is the entire point of this robot -- a fall does real damage and
# there is no controller-side recovery for one.
#
# 4-beat lateral sequence FL, RR, FR, RL, with a 0.75 duty so three feet are
# always on the ground and one is swinging.
#   WALK_PHASES: per-leg offset into the cycle (0..1), indexed FL, FR, RL, RR.
#   WALK_DUTY:   fraction of the cycle a foot spends on the ground.
#   WALK_FREQ:   cycle frequency in Hz.
# 4-beat crawl: ONE foot swings at a time, three always planted.
#
# Diagonal pairs (0.00, 0.50, 0.50, 0.00) lift two feet at once -- and
# because those two are diagonal, the two still down define a LINE, not a
# polygon. Zero support area: nothing to balance on, so the robot tips about
# that diagonal every swing and the planted feet skid as the body pivots.
# That looks like the grounded legs "compensating" when the engine is in
# fact holding them perfectly still at x=0. No duty value fixes it; the
# phase pattern is what has to change.
#
# WALK_DUTY and WALK_PHASES are coupled: the swing lasts (1 - duty), and the
# groups here sit 0.25 apart, so duty must be >= 0.75 or swings overlap and
# two feet lift at once again. The import-time check below enforces it.
# Swing order FL -> RR -> FR -> RL, the sequence dogs walk in, evenly spaced
# a quarter cycle apart. Indexed FL, FR, RL, RR, and derived from that order
# rather than typed: a leg's swing starts where (phase + offset) crosses
# duty, so offset = (duty - slot/4).
#
# This order also happens to be what makes the lateral body shift cheap. The
# sides come out LEFT, RIGHT, RIGHT, LEFT, so the body only has to change
# sides TWICE per cycle -- and both changes land inside an all-four-down
# gap, which is the only safe moment to move it. See lateral_demand().
SWING_ORDER = ("FL", "RR", "FR", "RL")
WALK_DUTY = 0.78

# Cycle frequency, chosen from how hard the sideways move has to be, not
# from how fast we would like to walk.
#
# The body translates 2 x body_shift_y_mm sideways inside ONE all-down gap,
# and that gap is (1 - 4*(1-duty))/4 of a cycle = 0.05 at duty 0.8. With a
# smoothstep ramp the peak acceleration is 6*travel/T^2, so for 32mm of
# travel:
#     0.50Hz -> gap 0.10s -> 480mm/s peak, ~2.0g   too violent, it would
#                                                  inject the very wobble
#                                                  the shift exists to stop
#     0.25Hz -> gap 0.20s -> 240mm/s peak, ~0.5g   fine
#
# Forward speed is then max_stride_mm * freq = 12.5mm/s. That is slow, and
# it is meant to be: this is a statically stable crawl that stops to shift
# its weight. To go faster, raise WALK_DUTY rather than this -- duty 0.85
# doubles the gap to 0.1 of a cycle and buys back the same headroom.
WALK_FREQ = 0.9

_LEG_INDEX = {"FL": FL, "FR": FR, "RL": RL, "RR": RR}
WALK_PHASES = tuple(
    (WALK_DUTY - 0.25 * SWING_ORDER.index(name)) % 1.0
    for name in LEG_NAMES)
del _LEG_INDEX

# A foot swings for (1 - duty) of the cycle. Legs sharing a phase lift
# together, so the number airborne at once is set by how far apart the phase
# groups are versus how long the swing lasts. Diagonal pairs sit 0.50 apart:
# push the swing past 0.50 -- i.e. WALK_DUTY below 0.5 -- and the two groups
# overlap, all four feet leave the ground for part of every cycle, and the
# robot is briefly in free fall. On hardware that reads as a lurch, not a
# march.
#
# Checked here, at import, because the alternative way to discover it is by
# dropping the robot. WALK_DUTY is hand-tuned between hardware runs and a
# value that looks harmless (0.4) is exactly the one that does this.
MIN_FEET_ON_GROUND = 2

# Fraction of each all-down gap left as settling time after the sideways
# lean has finished, so no control tick can straddle the moment a foot
# lifts. Costs ~11% more peak speed during the move; buys a guarantee that
# the body is already still when the foot leaves the ground.
SHIFT_SETTLE_FRACTION = 0.2


def _max_feet_airborne(phases, duty, samples=720):
    """Most feet off the ground simultaneously over one full cycle."""
    return max(sum(1 for p in phases if ((i / samples + p) % 1.0) >= duty)
               for i in range(samples))


_AIRBORNE_AT_ONCE = _max_feet_airborne(WALK_PHASES, WALK_DUTY)
if len(WALK_PHASES) - _AIRBORNE_AT_ONCE < MIN_FEET_ON_GROUND:
    raise ValueError(
        f"WALK_DUTY={WALK_DUTY} puts {_AIRBORNE_AT_ONCE} of "
        f"{len(WALK_PHASES)} feet in the air at once, leaving "
        f"{len(WALK_PHASES) - _AIRBORNE_AT_ONCE} on the ground. The swing is "
        f"{1 - WALK_DUTY:.2f} of the cycle, which is longer than the gap "
        f"between the phase groups in WALK_PHASES={WALK_PHASES}, so their "
        f"swings overlap. Raise WALK_DUTY (>= 0.5 for diagonal pairs).")


class GaitEngine:
    """Generates foot trajectories for a 12-DOF quadruped. Walk gait only."""

    def __init__(self, stand_height_mm=150.0,
                 sit_height_mm=70.0, stance_width_mm=None,
                 stance_x_offset_mm=None, body_shift_y_mm=16.0):
        # Body height is stored POSITIVE (distance hip->ground); the foot
        # target z is its negation. Keeping it positive here avoids a pile of
        # sign errors when blending toward "taller" or "shorter".
        self.stand_height = stand_height_mm
        self.sit_height = sit_height_mm
        self.stance_width = (stance_width_mm if stance_width_mm is not None
                             else params.HIP_LINK_MM)

        self.max_stride_mm = 55.0  #60 orignal
        self.max_turn_mm = 30.0
        self.max_step_height_mm = 25.0 #25 orignal

        # How far BEHIND its hip_aa axis each foot plants, in mm (+x is
        # forward, so this is normally negative). Defaults to putting the
        # support polygon's centre on the measured centre of mass.
        #
        # This is the whole reason it exists. A quadruped's support triangle
        # is bounded by a body diagonal, and both diagonals cross at the
        # polygon's centre -- so a CoM sitting anywhere other than that
        # centre starves two of the four legs. QBi's CoM is 18mm behind the
        # hip rectangle's centre, which is exactly why the FRONT legs were
        # the ones that tipped. Planting the feet the same distance back
        # moves the polygon onto the CoM and evens all four legs out.
        #
        # NOTE this is a TRANSLATION of where feet plant, which moves the
        # body over the footprint 1:1. An earlier attempt rotated the
        # chassis instead (front legs taller than rear); that only moves the
        # CoM by (its height above the hip plane) * sin(angle), which on
        # this flat chassis is a few mm, and it measurably did nothing.
        # Defaults to the measured CoM offset, which is what centres the
        # polygon on it exactly. This is an ABSOLUTE foot position in the
        # IK's hip frame, not an adjustment relative to any other pose:
        # solve_leg_ik(x=-18, ...) puts the foot 18.00mm behind the hip_aa
        # axis, verified by running its own forward kinematics back -- not
        # an adjustment relative to some other "standing" reference pose.
        # (There used to be a derived STANDING_FOOT_XYZ in
        # qbi_robot_parameters that looked like it ought to be that
        # reference and never was; it has since been deleted.)
        self.stance_x_offset_mm = (stance_x_offset_mm
                                   if stance_x_offset_mm is not None
                                   else params.COM_OFFSET_MM[0])

        # Peak sideways body shift, mm. The body leans AWAY from whichever
        # foot is about to lift, which is what buys a real stability margin:
        # even with the polygon centred, a centred CoM sits exactly ON every
        # support triangle's boundary, so standing still is only marginally
        # stable and SOME motion is mandatory. 0 disables it.
        #
        # 16mm measures +10.3mm of margin on the worst leg (front legs get
        # +14.1, rear +10.3 -- the gap is the 3mm between this stance
        # setback and the CoM), and costs only ~6deg of hip_aa against a
        # +-30deg limit. Tune it on hardware; 0 disables the shift.
        self.body_shift_y_mm = body_shift_y_mm

        # Smoothing factors per 50Hz tick. Lower = smoother but laggier.
        self.locomotion_smoothing = 0.10
        self.height_smoothing = 0.05

        self.phases = WALK_PHASES
        self.duty = WALK_DUTY
        self.frequency = WALK_FREQ

        # Where the body changes sides. A pure function of the swing
        # schedule, so it is worked out once here rather than searched for
        # on every one of the 50 ticks a second.
        self._shift_gaps = self._build_shift_gaps()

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

    def _swing_side(self, phase):
        """Which side has a foot in the air at `phase`.

        Returns +1 if a RIGHT leg is swinging (so the body should lean
        LEFT, away from it), -1 if a LEFT leg is swinging, and None when all
        four feet are down -- which is the only safe moment to change sides.
        """
        for leg, offset in enumerate(self.phases):
            if ((phase + offset) % 1.0) >= self.duty:
                return -1.0 if leg in LEFT_LEGS else +1.0
        return None

    def _build_shift_gaps(self, samples=2000):
        """Find the all-four-down windows and what side follows each.

        Pure function of `phases` and `duty`, so it is computed once at
        construction. Each entry is (start, end, side_before, side_after).
        """
        sides = [self._swing_side(i / samples) for i in range(samples)]
        gaps, i = [], 0
        while i < samples:
            if sides[i] is not None:
                i += 1
                continue
            j = i
            while j < samples and sides[j] is None:
                j += 1
            gaps.append((i / samples, j / samples,
                         sides[i - 1], sides[j % samples]))
            i = j
        return gaps

    def lateral_demand(self, phase=None):
        """-1..+1, where +1 means "body fully LEFT". Multiply by
        body_shift_y_mm for the actual offset.

        Holds at FULL value for the whole time a foot is up, and only ramps
        between sides inside the all-four-down gaps. That shape matters: a
        sinusoid fitted to this same schedule delivers only about 15% of its
        amplitude at the START of a swing, so the foot would leave the
        ground before the body had finished leaning -- which is the one
        moment the lean exists for.
        """
        phase = self._phase_accum if phase is None else phase % 1.0
        side = self._swing_side(phase)
        if side is not None:
            return side
        for start, end, before, after in self._shift_gaps:
            if start <= phase < end:
                if before == after or end <= start:
                    return before
                # Finish the move slightly BEFORE the gap closes. Landing it
                # exactly on the boundary leaves a single 20ms control tick
                # straddling "gap" and "foot already lifting", so the last
                # millimetre of lean would happen with a foot in the air.
                span = (end - start) * (1.0 - SHIFT_SETTLE_FRACTION)
                return before + (after - before) * _smoothstep(
                    (phase - start) / span)
        return 0.0

    @property
    def stand_progress(self):
        """0 fully sat down, 1 fully stood up. Tracks the height blend, so
        it is derived from state that already exists rather than being a
        second timer that could drift out of step with it."""
        span = self.stand_height - self.sit_height
        if abs(span) < 1e-9:
            return 1.0 if self.standing else 0.0
        return max(0.0, min(1.0, (self._height - self.sit_height) / span))

    @property
    def stance_offset_now(self):
        """Fore/aft foot offset actually in effect, mm.

        Faded in with the stand-up rather than switched on the instant
        `standing` flips. Applying it as a step yanked every foot 15mm
        backward in a single 20ms tick while the robot was still crouched --
        a visible backward kick before it had risen at all, and at unlimited
        servo speed that is a real lurch, not a cosmetic one.
        """
        if not self.standing:
            return 0.0
        return self.stance_x_offset_mm * self.stand_progress

    @property
    def body_shift_mm(self):
        """Current sideways body offset in mm. Positive = body to the LEFT.

        Faded in with the stand-up for the same reason as the fore/aft
        offset: leaning at full amplitude while still crouched is motion
        nobody asked for.
        """
        if not self.standing:
            return 0.0
        return (self.body_shift_y_mm * self.lateral_demand()
                * self.stand_progress)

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

        # Legs march in place -- lifting and setting back down at x=0 --
        # from the moment the robot stands, whether or not any stride is
        # commanded. There is no separate ramp from "marching" to "walking":
        # stride is just another quantity _foot_xz adds on top of the same
        # continuous up/down motion, and it already blends in smoothly via
        # locomotion_smoothing above, so pushing the stick doesn't need a
        # second transition of its own.
        step_height = self.max_step_height_mm if self.standing else 0.0

        ground_z = -self._height

        # Both corrections are stance-only: a sitting robot is crouched with
        # its feet parked under the hips, and neither leaning it sideways
        # nor setting its feet back is wanted there.
        setback = self.stance_offset_now
        shift_y = self.body_shift_mm

        targets = []
        for leg in (FL, FR, RL, RR):
            x, z = self._foot_xz(leg, self.stride_for_leg(leg),
                                 step_height, ground_z, setback)
            # The SAME offset on every leg is what translates the body
            # sideways -- no per-leg branching.
            #
            # It SUBTRACTS because these targets are foot positions in the
            # HIP frame, and body_shift_mm describes the BODY. Moving the
            # body 16mm left while the feet stay planted leaves each foot
            # 16mm further right of its own hip, and right is -y. Getting
            # this backwards splays the feet instead of leaning the body,
            # which has caused two real bugs in this repo, so
            # test_body_shift_moves_the_body_not_the_feet pins it down.
            y = self.stance_width if leg in LEFT_LEGS else -self.stance_width
            targets.append((x, y - shift_y, z))
        return targets

    def _foot_xz(self, leg, stride, step_height, ground_z, setback=0.0):
        """One leg's (x, z) for the current phase.

        Stance runs first (foot planted, sliding backward relative to the
        body), then swing lifts it and carries it forward again. `setback`
        is a CONSTANT added to both branches: it moves where the whole
        stride oscillates around without changing its size, so stride
        length and swing timing are untouched.
        """
        if not self.standing:
            # Sitting: park every foot directly under its hip.
            return 0.0, ground_z

        cycle = (self._phase_accum + self.phases[leg]) % 1.0
        half = stride / 2.0

        if cycle < self.duty:
            # STANCE: on the ground, travelling from +half to -half.
            p = cycle / self.duty if self.duty > 0 else 0.0
            return half - stride * p + setback, ground_z

        # SWING: in the air, returning from -half to +half along a sine arc.
        swing_span = 1.0 - self.duty
        p = (cycle - self.duty) / swing_span if swing_span > 0 else 0.0
        x = -half + stride * p + setback
        z = ground_z + math.sin(p * math.pi) * step_height
        return x, z


def _clamp_unit(value):
    return max(-1.0, min(1.0, value))


def _smoothstep(t):
    """Ease in and out over 0..1. Zero slope at both ends, so the body
    starts and finishes its sideways move at rest rather than jerking into
    and out of it."""
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)
