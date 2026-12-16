"""Quadruped gait generator: walk (4-beat crawl) and trot (diagonal pairs).

GaitEngine.update(dt) returns 4 foot targets (x, y, z) in mm, one per leg
(0=FL, 1=FR, 2=RL, 3=RR), in the frame QBiKinematics.solve_leg_ik expects:
relative to that leg's hip, +x forward, +y LEFT, +z up (a foot on the
ground is negative). Pure math, no I/O, so it runs and tests without a robot.

Also here: turning as a real rotation (each foot steps along its tangent),
static body gestures (body_pose_targets), an optional sideways body shift
(off by default) and a march-in-place fade.
"""

import math
import time

from qbi import params
from qbi.params import (
    FL, FR, RL, RR, LEG_NAMES, LEFT_LEGS,
    SWING_ORDER, WALK_DUTY, WALK_FREQ,
)

# Phase offsets of the crawl, derived from SWING_ORDER: a leg's swing starts
# where (phase + offset) crosses the duty, so offset = duty - slot/4.
WALK_PHASES = tuple(
    (WALK_DUTY - 0.25 * SWING_ORDER.index(name)) % 1.0
    for name in LEG_NAMES)

# Fraction of each all-four-down gap left still after the sideways shift
# ends, so no control tick straddles a foot lifting.
SHIFT_SETTLE_FRACTION = 0.2


def _max_feet_airborne(phases, duty, samples=720):
    """Most feet off the ground at once over one cycle."""
    return max(sum(1 for p in phases if ((i / samples + p) % 1.0) >= duty)
               for i in range(samples))


# -- body pose --------------------------------------------------------------


def rotation_matrix(roll_deg, pitch_deg, yaw_deg):
    """Body attitude as a 3x3 row-major matrix, R = Rz(yaw)Ry(pitch)Rx(roll).

    Intrinsic Z-Y-X, the same roll/pitch/yaw the IMU reports. Right-hand
    rule about each positive body axis: roll > 0 lifts the LEFT side,
    pitch > 0 drops the NOSE, yaw > 0 turns LEFT.
    """
    r, p, y = (math.radians(a) for a in (roll_deg, pitch_deg, yaw_deg))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp,     cp * sr,                cp * cr),
    )


def body_pose_targets(targets, roll_deg, pitch_deg, yaw_deg,
                      hip_origins=params.HIP_ORIGINS_MM):
    """Re-aim planted feet so the BODY takes the given attitude.

    `targets` are hip-frame foot positions (what update() produces). The feet
    stay where they are on the ground while the chassis rotates about the
    centre of the hip_aa rectangle. With h a hip's origin in the body frame
    (params.HIP_ORIGINS_MM) and f = h + p the foot, the new hip-frame target is

        p' = R^T * f - h

    R^T, not R: the FRAME rotates, not the point. R tilts the robot the wrong
    way while looking plausible on some joints.
    """
    m = rotation_matrix(roll_deg, pitch_deg, yaw_deg)
    posed = []
    for (px, py, pz), (hx, hy, hz) in zip(targets, hip_origins):
        fx, fy, fz = px + hx, py + hy, pz + hz
        # R^T * f: columns of R dotted with f.
        posed.append((
            m[0][0] * fx + m[1][0] * fy + m[2][0] * fz - hx,
            m[0][1] * fx + m[1][1] * fy + m[2][1] * fz - hy,
            m[0][2] * fx + m[1][2] * fy + m[2][2] * fz - hz,
        ))
    return posed


# -- schedules ----------------------------------------------------------------


def gait_schedule(name):
    """(phases, duty) for "walk" or "trot". Raises on anything else."""
    if name == "walk":
        return WALK_PHASES, WALK_DUTY
    if name == "trot":
        return tuple(params.TROT_PHASES), params.TROT_DUTY
    raise ValueError(
        f"GAIT={name!r} is not one of ('walk', 'trot')")


def check_schedule(name, phases, duty):
    """Raise if a schedule breaks its gait's support invariant
    (params.GAIT_MIN_FEET_DOWN: a crawl keeps 3 feet down, a trot 2).
    Returns the number of feet that stay down."""
    want = params.GAIT_MIN_FEET_DOWN[name]
    grounded = len(phases) - _max_feet_airborne(phases, duty)
    if grounded < want:
        raise ValueError(
            f"GAIT={name!r} with duty={duty} leaves only {grounded} feet on "
            f"the ground, but {name} requires {want}. The swing is "
            f"{1 - duty:.2f} of the cycle, which is longer than the gap "
            f"between the phase groups in {tuple(round(p, 3) for p in phases)}"
            f", so their swings overlap."
            + (" Raise the duty to >= 0.75 for a 4-beat crawl."
               if name == "walk" else ""))
    return grounded


# A bad schedule in params stops the program at import, not on the floor.
check_schedule(params.GAIT, *gait_schedule(params.GAIT))


class GaitEngine:
    """Foot trajectories for the 12-DOF quadruped."""

    def __init__(self, stand_height_mm=params.STAND_HEIGHT_MM,
                 stance_width_mm=params.STANCE_WIDTH_MM,
                 stance_x_offset_mm=params.STANCE_X_OFFSET_MM,
                 body_shift_y_mm=params.BODY_SHIFT_Y_MM,
                 turn_stroke_angle_deg=params.TURN_STROKE_ANGLE_DEG,
                 shift_max_vel_mm_s=params.BODY_SHIFT_MAX_VEL_MM_S,
                 shift_max_acc_mm_s2=params.BODY_SHIFT_MAX_ACC_MM_S2,
                 shift_profile=params.BODY_SHIFT_PROFILE,
                 march_in_place=params.MARCH_IN_PLACE,
                 gait=params.GAIT):
        # Heights are stored POSITIVE (hip to ground); foot z is the negation.
        self.stand_height = stand_height_mm
        self.sit_height = params.SIT_HEIGHT_MM
        self.stance_width = stance_width_mm

        self.max_stride_mm = params.MAX_STRIDE_MM
        self.max_strafe_mm = params.MAX_STRAFE_MM
        self.max_step_height_mm = params.MAX_STEP_HEIGHT_MM
        # Full-stick turn, DEGREES of body yaw per step cycle.
        self.max_turn_deg = params.MAX_TURN_DEG
        # None = derive each leg's tangent from the geometry; a number pins it.
        self.turn_stroke_angle_deg = turn_stroke_angle_deg

        # Full-stick body attitude for the static gestures, degrees.
        self.max_roll_deg = params.MAX_BODY_ROLL_DEG
        self.max_pitch_deg = params.MAX_BODY_PITCH_DEG
        self.max_yaw_deg = params.MAX_BODY_YAW_DEG

        # How far forward of its hip_aa axis every foot plants, mm (an
        # absolute x in the IK frame). Defaults to the CoM's x, which centres
        # the support polygon on the CoM: a CoM off-centre starves two legs.
        # A translation of the feet, not a chassis tilt, so it moves the body
        # over the footprint 1:1.
        self.stance_x_offset_mm = stance_x_offset_mm

        # Peak sideways body shift, mm; 0 = off. The body leans away from the
        # foot about to lift: a CoM centred in the polygon sits exactly ON
        # every support triangle's edge, so the lean is what buys margin.
        self.body_shift_y_mm = body_shift_y_mm

        # Comfort limits on the shift. It must fit inside an all-four-down
        # gap, so these shrink the amplitude, never stretch the time.
        self.shift_max_vel_mm_s = shift_max_vel_mm_s
        self.shift_max_acc_mm_s2 = shift_max_acc_mm_s2
        try:
            self._shift_ease, self._shift_vel_k, self._shift_acc_k = \
                SHIFT_PROFILES[shift_profile]
        except KeyError:
            raise ValueError(
                f"BODY_SHIFT_PROFILE={shift_profile!r} is not one of "
                f"{sorted(SHIFT_PROFILES)}") from None
        self.shift_profile = shift_profile

        # Whether the legs keep stepping while standing with nothing commanded.
        self.march_in_place = march_in_place

        # Blend factors per 50 Hz tick; lower = smoother but laggier.
        self.locomotion_smoothing = 0.10
        self.height_smoothing = 0.05
        # Slower for the body pose: at unlimited servo speed, releasing a
        # gesture would otherwise snap the whole body back level in one tick.
        self.pose_smoothing = params.BODY_POSE_SMOOTHING

        self.gait = gait
        self.phases, self.duty = gait_schedule(gait)
        check_schedule(gait, self.phases, self.duty)
        self.frequency = params.TROT_FREQ if gait == "trot" else WALK_FREQ

        # Pure functions of the schedule and geometry, computed once.
        self._shift_gaps = self._build_shift_gaps()
        self._shift_amplitude, self._shift_limited_by = \
            self._fit_shift_amplitude()
        self._turn_levers, self._turn_radius_mm = self._build_turn_levers()

        self._target_stride = 0.0
        self._stride = 0.0
        # RADIANS of body yaw per step cycle, positive = turning RIGHT.
        self._target_turn = 0.0
        self._turn = 0.0
        self._target_strafe = 0.0
        self._strafe = 0.0

        # 0..1 of the step arc currently taken; fades rather than switches.
        self._march = 0.0

        # Body attitude, degrees (roll, pitch, yaw).
        self._target_pose = (0.0, 0.0, 0.0)
        self._pose = (0.0, 0.0, 0.0)

        self.standing = False
        self._target_height = self.sit_height
        self._height = self.sit_height

        self._phase_accum = 0.0
        self._last_update = None

    # -- turning geometry ----------------------------------------------------

    def nominal_footprint(self):
        """Standing foot positions in the BODY frame, [(x, y), ...]: hip
        origin + stance x offset + stance width outboard."""
        return [
            (hip_x + self.stance_x_offset_mm,
             hip_y + (self.stance_width if leg in LEFT_LEGS
                      else -self.stance_width))
            for leg, (hip_x, hip_y, _hip_z) in enumerate(params.HIP_ORIGINS_MM)
        ]

    def _build_turn_levers(self):
        """Per-leg (x, y) stride per radian of yaw, and the turn radius.

        To rotate the body each planted foot must move TANGENTIALLY to a
        circle about the turn centre; a fore/aft-only differential is ~50 deg
        off that tangent here and the ground absorbs the rest as scrub. The
        centre is the footprint's centre, which is the CoM because
        stance_x_offset_mm tracks COM_OFFSET_MM, so a spin is about the
        robot's middle.

        For a foot at r = (rx, ry) from the centre, yaw +theta (CCW) moves it
        by (ry, -rx)*theta. The stance stroke runs +0.5 -> -0.5 (foot moves by
        MINUS the stride) and `turn` is positive to the RIGHT (theta < 0); the
        two negations cancel, so the stride lever is (ry, -rx).

        turn_stroke_angle_deg, if set, forces the stroke angle but keeps each
        leg's quadrant and the real radius.
        """
        footprint = self.nominal_footprint()
        centre_x = sum(x for x, _y in footprint) / len(footprint)
        centre_y = sum(y for _x, y in footprint) / len(footprint)

        levers, radii = [], []
        for foot_x, foot_y in footprint:
            rx, ry = foot_x - centre_x, foot_y - centre_y
            radius = math.hypot(rx, ry)
            radii.append(radius)

            if self.turn_stroke_angle_deg is None:
                levers.append((ry, -rx))
                continue

            # Signs from the derived lever: get a quadrant wrong and the feet fight.
            angle = math.radians(self.turn_stroke_angle_deg)
            levers.append((math.copysign(radius * math.cos(angle), ry),
                           math.copysign(radius * math.sin(angle), -rx)))

        # One angular rate for all legs, sized by the largest radius.
        return levers, max(radii)

    @property
    def turn_stroke_angles_deg(self):
        """Each leg's stance stroke axis, degrees from fore/aft, in (-90, 90].
        Diagonal pairs share a value; it tracks BODY_WIDTH_MM."""
        angles = []
        for tx, ty in self._turn_levers:
            angle = math.degrees(math.atan2(-ty, tx))
            angles.append((angle + 90.0) % 180.0 - 90.0)
        return angles

    # -- commands ------------------------------------------------------------

    def set_stand(self, standing):
        """True = stand at stand_height, False = sit down."""
        self.standing = bool(standing)
        self._target_height = self.stand_height if self.standing else self.sit_height

    def toggle_stand(self):
        self.set_stand(not self.standing)
        return self.standing

    def set_command(self, stride, turn, strafe=0.0):
        """Set locomotion from normalized inputs in [-1, 1].

        stride: +1 full speed forward.
        turn:   +1 full rate RIGHT (a NEGATIVE yaw rate).
        strafe: +1 full speed LEFT (+y, like every other y here).

        Mind the signs: `turn` alone is right-positive, because the vision
        behaviors steer through it. The three superpose as vectors (see
        stride_vector_for_leg), so diagonals and curves need no special case.
        """
        self._target_stride = _clamp_unit(stride) * self.max_stride_mm
        self._target_turn = _clamp_unit(turn) * math.radians(self.max_turn_deg)
        self._target_strafe = _clamp_unit(strafe) * self.max_strafe_mm

    def set_body_pose(self, roll=0.0, pitch=0.0, yaw=0.0):
        """Set body attitude from normalized inputs in [-1, 1], scaled by
        max_roll/pitch/yaw_deg. +roll lifts the LEFT side, +pitch drops the
        NOSE, +yaw turns LEFT.

        A static gesture: feet planted, chassis moves. The limits assume no
        stride, so callers zero locomotion while posing.
        """
        self._target_pose = (_clamp_unit(roll) * self.max_roll_deg,
                             _clamp_unit(pitch) * self.max_pitch_deg,
                             _clamp_unit(yaw) * self.max_yaw_deg)

    # -- state readouts ------------------------------------------------------

    @property
    def stride_mm(self):
        return self._stride

    @property
    def turn_deg(self):
        """Body yaw per step cycle, degrees. Positive = turning RIGHT."""
        return math.degrees(self._turn)

    @property
    def turn_radius_mm(self):
        """Distance of the outermost foot from the turn centre."""
        return self._turn_radius_mm

    @property
    def strafe_mm(self):
        """Sideways step length in effect. Positive = body LEFT."""
        return self._strafe

    @property
    def march_amount(self):
        """0..1 of the step arc the legs are taking."""
        return self._march

    @property
    def body_pose_deg(self):
        """(roll, pitch, yaw) actually held, degrees; faded in with the
        stand-up, so zero while sitting."""
        if not self.standing:
            return (0.0, 0.0, 0.0)
        return tuple(a * self.stand_progress for a in self._pose)

    @property
    def body_height_mm(self):
        return self._height

    @property
    def stand_progress(self):
        """0 fully sat, 1 fully stood; follows the height blend."""
        span = self.stand_height - self.sit_height
        if abs(span) < 1e-9:
            return 1.0 if self.standing else 0.0
        return max(0.0, min(1.0, (self._height - self.sit_height) / span))

    @property
    def stance_offset_now(self):
        """Fore/aft foot offset in effect, mm. Faded in with the stand-up:
        applied at once it kicks every foot in one tick while still crouched."""
        if not self.standing:
            return 0.0
        return self.stance_x_offset_mm * self.stand_progress

    @property
    def speed(self):
        """Translation + rotation in mm of foot travel (turn as the arc a
        foot sweeps, so the terms add)."""
        return (abs(self._stride) + abs(self._strafe)
                + abs(self._turn) * self._turn_radius_mm)

    def stride_vector_for_leg(self, leg):
        """(x, y) step vector of this leg, mm: stride and strafe are the same
        on every leg, turn adds this leg's tangential lever."""
        lever_x, lever_y = self._turn_levers[leg]
        return (self._stride + lever_x * self._turn,
                self._strafe + lever_y * self._turn)

    def _march_demand(self):
        """1.0 if the legs should be stepping, else 0.0.

        Read off the COMMANDED targets: the smoothed values decay
        geometrically and never reach zero, so they would never stop.
        """
        if not self.standing:
            return 0.0
        if self.march_in_place:
            return 1.0
        # Turn (radians) converted to foot arc, so one mm deadband fits all.
        travel = (abs(self._target_stride) + abs(self._target_strafe)
                  + abs(self._target_turn) * self._turn_radius_mm)
        return 1.0 if travel > params.MARCH_DEADBAND_MM else 0.0

    # -- sideways body shift -------------------------------------------------

    def _swing_side(self, phase):
        """+1 if a RIGHT leg is in the air (lean LEFT, away from it), -1 if a
        LEFT leg is, 0 if one of each (trot: no side to lean away from), None
        when all four are down -- the only safe moment to change sides."""
        sides = {(-1.0 if leg in LEFT_LEGS else +1.0)
                 for leg, offset in enumerate(self.phases)
                 if ((phase + offset) % 1.0) >= self.duty}
        if not sides:
            return None
        if len(sides) > 1:
            return 0.0
        return sides.pop()

    def _build_shift_gaps(self, samples=2000):
        """The all-four-down windows, as (start, end, side_before, side_after)."""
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

    def _shift_span_seconds(self):
        """Seconds the shift gets: the shortest side-changing all-down gap,
        minus the settle margin."""
        changing = [(end - start) for start, end, before, after
                    in self._shift_gaps if before != after]
        if not changing or self.frequency <= 0:
            return 0.0
        return (min(changing) / self.frequency) * (1.0 - SHIFT_SETTLE_FRACTION)

    def _fit_shift_amplitude(self):
        """(amplitude_mm, limited_by): the largest amplitude whose swap obeys
        both comfort limits. limited_by is None, "vel", "acc" or "no gap".

        The swap covers D = 2*amplitude in a fixed span T, with peaks
        vel_k*D/T and acc_k*D/T^2. Time is not free: running past the gap
        means shifting with a foot already up, so the amplitude gives.
        """
        wanted = abs(self.body_shift_y_mm)
        if wanted == 0.0:
            return self.body_shift_y_mm, None

        span = self._shift_span_seconds()
        if span <= 0.0:
            # No side-changing all-down gap (any trot): no legal shift at all.
            return 0.0, "no gap"

        by_vel = self.shift_max_vel_mm_s * span / self._shift_vel_k
        by_acc = self.shift_max_acc_mm_s2 * span ** 2 / self._shift_acc_k
        allowed = min(by_vel, by_acc) / 2.0

        if allowed >= wanted:
            return self.body_shift_y_mm, None
        return allowed, ("vel" if by_vel < by_acc else "acc")

    @property
    def body_shift_amplitude_mm(self):
        """Sideways amplitude in use, after the comfort limits."""
        return self._shift_amplitude

    @property
    def body_shift_limited_by(self):
        """None, "vel", "acc" or "no gap": what reduced the amplitude."""
        return self._shift_limited_by

    @property
    def body_shift_peaks(self):
        """(peak velocity mm/s, peak acceleration mm/s^2) of the shift."""
        span = self._shift_span_seconds()
        if span <= 0.0:
            return 0.0, 0.0
        travel = 2.0 * abs(self._shift_amplitude)
        return (self._shift_vel_k * travel / span,
                self._shift_acc_k * travel / span ** 2)

    def lateral_demand(self, phase=None):
        """-1..+1, +1 = body fully LEFT.

        Full value the whole time a foot is up; moves between sides only
        inside all-four-down gaps, so the lean is complete before a foot lifts.
        """
        phase = self._phase_accum if phase is None else phase % 1.0
        side = self._swing_side(phase)
        if side is not None:
            return side
        for start, end, before, after in self._shift_gaps:
            if start <= phase < end:
                if before == after or end <= start:
                    return before
                span = (end - start) * (1.0 - SHIFT_SETTLE_FRACTION)
                return before + (after - before) * self._shift_ease(
                    (phase - start) / span)
        return 0.0

    @property
    def body_shift_mm(self):
        """Sideways body offset in effect, mm, positive = LEFT. Faded in with
        the stand-up, and with the march: no foot lifting, nothing to lean for."""
        if not self.standing:
            return 0.0
        return (self._shift_amplitude * self.lateral_demand()
                * self.stand_progress * self._march)

    # -- the tick ------------------------------------------------------------

    def update(self, dt=None):
        """Advance one tick and return 4 foot targets [(x, y, z), ...].

        dt in seconds; omitted, it is measured from the clock. Pass it for
        deterministic runs (tests, dry runs).
        """
        if dt is None:
            now = time.monotonic()
            dt = 0.0 if self._last_update is None else now - self._last_update
            self._last_update = now

        # Blend toward the commands so stick slams are not steps at the servos.
        self._stride += (self._target_stride - self._stride) * self.locomotion_smoothing
        self._turn += (self._target_turn - self._turn) * self.locomotion_smoothing
        self._strafe += (self._target_strafe - self._strafe) * self.locomotion_smoothing
        self._height += (self._target_height - self._height) * self.height_smoothing

        # Fade the step arc so a foot in the air when the stick is released is
        # set down, not dropped. Snapped at the end so an idle robot is
        # exactly still.
        want_march = self._march_demand()
        self._march += (want_march - self._march) * self.locomotion_smoothing
        if abs(self._march - want_march) < 1e-6:
            self._march = want_march
        self._pose = tuple(
            now + (want - now) * self.pose_smoothing
            for now, want in zip(self._pose, self._target_pose))

        # Integrate phase so a frequency change does not jump it.
        self._phase_accum = (self._phase_accum + dt * self.frequency) % 1.0

        step_height = self.max_step_height_mm * self._march
        ground_z = -self._height
        setback = self.stance_offset_now
        shift_y = self.body_shift_mm

        targets = []
        for leg in (FL, FR, RL, RR):
            travel, lift = self._stroke(leg)
            # One stroke scaled onto this leg's step vector: the foot traces
            # one straight line in its direction of travel.
            step_x, step_y = self.stride_vector_for_leg(leg)
            x = travel * step_x + setback
            y_travel = travel * step_y
            # The shift SUBTRACTS: moving the BODY left leaves each planted
            # foot further right (-y) of its hip. Backwards splays the feet.
            y = self.stance_width if leg in LEFT_LEGS else -self.stance_width
            targets.append((x, y + y_travel - shift_y, ground_z + lift * step_height))

        # Body attitude last, over the finished stance (skipped at zero pose).
        roll, pitch, yaw = self.body_pose_deg
        if roll or pitch or yaw:
            targets = body_pose_targets(targets, roll, pitch, yaw)
        return targets

    def _stroke(self, leg):
        """(travel, lift) for this leg at the current phase, unitless.

        travel runs +0.5 -> -0.5 through the stance and back through the
        swing; times a step vector it is the foot path. lift is 0..1 of the
        swing arc, 0 while the foot is down.

        The swing is a cycloid: a cubic Hermite in travel that enters and
        leaves at the stance's own speed, plus a raised cosine in lift that
        leaves and meets the ground at rest. Any step in foot velocity at
        liftoff or touchdown demands far more acceleration than the servos
        have, and the foot path bows. If the toe catches early in the swing,
        raise MAX_STEP_HEIGHT_MM rather than steepen the lift.
        """
        if not self.standing:
            return 0.0, 0.0     # sitting: feet parked under the hips

        cycle = (self._phase_accum + self.phases[leg]) % 1.0

        if cycle < self.duty:
            p = cycle / self.duty if self.duty > 0 else 0.0
            return 0.5 - p, 0.0

        swing_span = 1.0 - self.duty
        p = (cycle - self.duty) / swing_span if swing_span > 0 else 0.0

        # Stance travel rate per unit of swing progress, to match at the ends.
        rate = -(swing_span / self.duty) if self.duty > 0 else 0.0

        # Hermite from -0.5 to +0.5 with slope `rate` at both ends; the
        # tangent term rate*p*(2p-1)*(p-1) vanishes at p=0 and p=1.
        travel = (-0.5 + (3.0 - 2.0 * p) * p * p
                  + rate * p * (2.0 * p - 1.0) * (p - 1.0))

        return travel, 0.5 * (1.0 - math.cos(2.0 * math.pi * p))


def _clamp_unit(value):
    return max(-1.0, min(1.0, value))


def _smoothstep(t):
    """Ease over 0..1 with zero slope at both ends."""
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def _smootherstep(t):
    """Ease over 0..1 with zero slope AND acceleration at both ends."""
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


# profile -> (ease, peak |velocity| factor, peak |acceleration| factor): a move
# of D over T peaks at factor*D/T and factor*D/T^2.
SHIFT_PROFILES = {
    "smoothstep": (_smoothstep, 1.5, 6.0),
    "smootherstep": (_smootherstep, 1.875, 10.0 / math.sqrt(3.0)),
}
