"""Quadruped gait generator.

Produces foot targets in the frame ik_solver.QBiKinematics.solve_leg_ik
expects: (x, y, z) in mm, relative to that leg's HIP JOINT, where
  x: + forward
  y: + LEFT
  z: + up, so a foot on the ground is negative

update() returns a list of 4 (x, y, z) tuples indexed by the leg convention
used everywhere else in this repo: 0=FL, 1=FR, 2=RL, 3=RR.

The engine is pure math -- no servos, no IK, no I/O -- so it can be unit
tested and dry-run without a robot attached.
"""

import math
import time

import qbi_robot_parameters as params

# Leg indexing and the walk schedule live in qbi_robot_parameters -- the
# single source of truth for anything another script might also need.
# Imported by name so the code below still reads as FL/LEFT_LEGS/WALK_DUTY,
# but there is exactly one place each is defined.
from qbi_robot_parameters import (  # noqa: E402
    FL, FR, RL, RR, LEG_NAMES, LEFT_LEGS, FRONT_LEGS,
    SWING_ORDER, WALK_DUTY, WALK_FREQ,
)

# Derived from SWING_ORDER + WALK_DUTY rather than typed out: a leg's swing
# starts where (phase + offset) crosses duty, so offset = (duty - slot/4).
# It is COMPUTED, which is why it lives here and not in qbi_robot_parameters
# -- that file holds values you can read without running anything.
WALK_PHASES = tuple(
    (WALK_DUTY - 0.25 * SWING_ORDER.index(name)) % 1.0
    for name in LEG_NAMES)

# Fraction of each all-down gap left as settling time after the sideways
# lean has finished, so no control tick can straddle the moment a foot
# lifts. Costs ~11% more peak speed during the move; buys a guarantee that
# the body is already still when the foot leaves the ground.
SHIFT_SETTLE_FRACTION = 0.2


def _max_feet_airborne(phases, duty, samples=720):
    """Most feet off the ground simultaneously over one full cycle."""
    return max(sum(1 for p in phases if ((i / samples + p) % 1.0) >= duty)
               for i in range(samples))


# -- body pose --------------------------------------------------------------
#
# Tilting the chassis while the feet stay planted is a whole-BODY operation,
# so it cannot be done leg by leg in the hip frames the rest of this module
# works in: each hip moves differently under the same rotation. The trip out
# to a shared frame and back is what these two functions are.


def rotation_matrix(roll_deg, pitch_deg, yaw_deg):
    """Body attitude as a 3x3 row-major matrix, R = Rz(yaw)Ry(pitch)Rx(roll).

    Intrinsic Z-Y-X -- the aerospace/ROS ordering, so these are the same
    roll/pitch/yaw the IMU reports and the same ones a URDF would consume.
    Each is a right-hand-rule rotation about its POSITIVE body axis, which in
    this REP-103 frame means:
        roll  > 0 lifts the LEFT side
        pitch > 0 drops the NOSE
        yaw   > 0 turns LEFT (counter-clockwise from above)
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

    `targets` are foot positions in each leg's own hip frame (what update()
    produces). Returns the same list, adjusted so that the feet stay exactly
    where they are on the ground while the chassis rotates about the centre
    of the hip_aa rectangle.

    The derivation, because the transpose is easy to get backwards. Write a
    foot's position in the BODY frame as f = h + p, where h is its hip's
    origin (params.HIP_ORIGINS_MM) and p is the hip-frame target. Rotating
    the body by R moves that hip origin to R*h, and a vector whose WORLD
    coordinates are fixed reads as R^T*v in the rotated body frame. So the
    foot the leg now has to reach is

        p' = R^T * f  -  h

    Note R^T, not R: we are rotating the FRAME, not the point. Using R here
    tilts the robot the wrong way, which looks plausible on three of the
    twelve joints and wrong on the rest.

    Pure function of its arguments -- no engine state -- so a caller that
    wants a one-off pose (a bow, a head tilt from a behavior) can use it
    without a GaitEngine.
    """
    m = rotation_matrix(roll_deg, pitch_deg, yaw_deg)
    posed = []
    for (px, py, pz), (hx, hy, hz) in zip(targets, hip_origins):
        fx, fy, fz = px + hx, py + hy, pz + hz
        # R^T * f, written out as columns of R dotted with f.
        posed.append((
            m[0][0] * fx + m[1][0] * fy + m[2][0] * fz - hx,
            m[0][1] * fx + m[1][1] * fy + m[2][1] * fz - hy,
            m[0][2] * fx + m[1][2] * fy + m[2][2] * fz - hz,
        ))
    return posed


def gait_schedule(name):
    """(phases, duty) for a named gait. Raises on an unknown name."""
    if name == "walk":
        return WALK_PHASES, WALK_DUTY
    if name == "trot":
        return tuple(params.TROT_PHASES), params.TROT_DUTY
    raise ValueError(
        f"GAIT={name!r} is not one of ('walk', 'trot')")


def check_schedule(name, phases, duty):
    """Refuse a schedule that breaks its own gait's support invariant.

    Checked at import, and again whenever a GaitEngine picks a gait, because
    the other way to find out is by dropping the robot. The minimum is
    PER GAIT: a crawl exists to keep a support triangle (3 feet), a trot
    only ever promises a line (2). Holding a crawl to the trot's number is
    how WALK_DUTY=0.5 slipped through -- it leaves two feet down, but the
    pairs come out LATERAL half the time, which is a pace.
    """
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


# Validate whatever gait is actually selected, at import. A schedule that
# breaks its own support invariant should stop the program here, not on the
# floor.
_ACTIVE_PHASES, _ACTIVE_DUTY = gait_schedule(params.GAIT)
_FEET_DOWN = check_schedule(params.GAIT, _ACTIVE_PHASES, _ACTIVE_DUTY)


class GaitEngine:
    """Generates foot trajectories for a 12-DOF quadruped. Walk gait only."""

    def __init__(self, stand_height_mm=params.STAND_HEIGHT_MM,
                 sit_height_mm=params.SIT_HEIGHT_MM,
                 stance_width_mm=params.STANCE_WIDTH_MM,
                 stance_x_offset_mm=params.STANCE_X_OFFSET_MM,
                 body_shift_y_mm=params.BODY_SHIFT_Y_MM,
                 max_stride_mm=params.MAX_STRIDE_MM,
                 max_turn_deg=params.MAX_TURN_DEG,
                 turn_stroke_angle_deg=params.TURN_STROKE_ANGLE_DEG,
                 max_strafe_mm=params.MAX_STRAFE_MM,
                 max_step_height_mm=params.MAX_STEP_HEIGHT_MM,
                 max_roll_deg=params.MAX_BODY_ROLL_DEG,
                 max_pitch_deg=params.MAX_BODY_PITCH_DEG,
                 max_yaw_deg=params.MAX_BODY_YAW_DEG,
                 shift_max_vel_mm_s=params.BODY_SHIFT_MAX_VEL_MM_S,
                 shift_max_acc_mm_s2=params.BODY_SHIFT_MAX_ACC_MM_S2,
                 shift_profile=params.BODY_SHIFT_PROFILE,
                 march_in_place=params.MARCH_IN_PLACE,
                 gait=params.GAIT):
        # Body height is stored POSITIVE (distance hip->ground); the foot
        # target z is its negation. Keeping it positive here avoids a pile of
        # sign errors when blending toward "taller" or "shorter".
        self.stand_height = stand_height_mm
        self.sit_height = sit_height_mm
        self.stance_width = stance_width_mm

        self.max_stride_mm = max_stride_mm
        self.max_strafe_mm = max_strafe_mm
        self.max_step_height_mm = max_step_height_mm

        # Full-stick body rotation, DEGREES of yaw per step cycle. Degrees
        # because turning is a real rotation now -- see _build_turn_levers().
        self.max_turn_deg = max_turn_deg
        self.turn_stroke_angle_deg = turn_stroke_angle_deg

        # Full-stick body attitude for the static gestures, degrees.
        self.max_roll_deg = max_roll_deg
        self.max_pitch_deg = max_pitch_deg
        self.max_yaw_deg = max_yaw_deg

        # How far forward of its hip_aa axis each foot plants, in mm (+x is
        # forward; the sign follows params.COM_OFFSET_MM, currently +55).
        # Defaults to putting the support polygon's centre on the centre of
        # mass.
        #
        # This is the whole reason it exists. A quadruped's support triangle
        # is bounded by a body diagonal, and both diagonals cross at the
        # polygon's centre -- so a CoM sitting anywhere other than that
        # centre starves two of the four legs. Planting every foot the same
        # distance off its hip translates the polygon onto the CoM and evens
        # all four legs out.
        #
        # Centring it is necessary but not sufficient: a CoM at the centre
        # sits exactly ON every support triangle's boundary, margin 0.00mm,
        # until body_shift_y_mm leans the body off-centre before each lift.
        #
        # NOTE this is a TRANSLATION of where feet plant, which moves the
        # body over the footprint 1:1. An earlier attempt rotated the
        # chassis instead (front legs taller than rear); that only moves the
        # CoM by (its height above the hip plane) * sin(angle), which on
        # this flat chassis is a few mm, and it measurably did nothing.
        # Defaults to params.COM_OFFSET_MM's x term, which is what centres
        # the polygon on it exactly. This is an ABSOLUTE foot position in
        # the IK's hip frame, not an adjustment relative to any other pose:
        # solve_leg_ik(x=55, ...) puts the foot 55.00mm forward of the
        # hip_aa axis, verified by running its own forward kinematics back
        # -- not an adjustment relative to some "standing" reference pose.
        # (There used to be a derived STANDING_FOOT_XYZ in
        # qbi_robot_parameters that looked like it ought to be that
        # reference and never was; it has since been deleted.)
        self.stance_x_offset_mm = stance_x_offset_mm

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

        # Comfort limits on the sideways move. See _fit_shift_amplitude:
        # the swap has to fit inside one all-four-down gap, so honouring
        # these means shrinking the AMPLITUDE, never taking longer.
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

        # Whether the legs cycle while standing with nothing commanded. See
        # params.MARCH_IN_PLACE -- it was a tuning aid, and it is off now.
        self.march_in_place = march_in_place

        # Smoothing factors per 50Hz tick. Lower = smoother but laggier.
        self.locomotion_smoothing = 0.10
        self.height_smoothing = 0.05
        # Body pose gets its own, slower blend. Releasing the pose modifier
        # commands "level" in a single tick, and at unlimited servo speed an
        # unsmoothed 12deg snap back is a whole-body lurch.
        self.pose_smoothing = params.BODY_POSE_SMOOTHING

        # Which feet lift together. Validated here as well as at import,
        # because a caller can ask for a gait the module-level check never
        # saw -- and a schedule that violates its own support invariant is
        # not something to discover on the floor.
        self.gait = gait
        self.phases, self.duty = gait_schedule(gait)
        check_schedule(gait, self.phases, self.duty)
        self.frequency = params.TROT_FREQ if gait == "trot" else WALK_FREQ

        # Where the body changes sides. A pure function of the swing
        # schedule, so it is worked out once here rather than searched for
        # on every one of the 50 ticks a second.
        self._shift_gaps = self._build_shift_gaps()

        # How much of body_shift_y_mm actually fits inside a gap without
        # exceeding the comfort limits. Computed once: a pure function of
        # the schedule and the limits.
        self._shift_amplitude, self._shift_limited_by = \
            self._fit_shift_amplitude()

        # Per-leg (x, y) mm of foot travel per RADIAN of body yaw. A pure
        # function of the stance geometry, so it is solved once here.
        self._turn_levers, self._turn_radius_mm = self._build_turn_levers()

        self._target_stride = 0.0
        self._stride = 0.0
        # RADIANS of body yaw per step cycle, positive = turning RIGHT.
        self._target_turn = 0.0
        self._turn = 0.0
        self._target_strafe = 0.0
        self._strafe = 0.0

        # 0..1: how much of the step arc the legs are currently taking. It
        # is what makes "stop cycling when idle" a fade rather than a
        # switch -- see _march_demand().
        self._march = 0.0

        # Body attitude in DEGREES, (roll, pitch, yaw). Kept as degrees all
        # the way through because that is what the limits, the IMU and every
        # status line speak; only rotation_matrix() converts.
        self._target_pose = (0.0, 0.0, 0.0)
        self._pose = (0.0, 0.0, 0.0)

        self.standing = False
        self._target_height = self.sit_height
        self._height = self.sit_height

        self._phase_accum = 0.0
        self._last_update = None

    # -- turning geometry ---------------------------------------------------

    def nominal_footprint(self):
        """Where the four feet rest in the BODY frame, standing, [(x, y), ...].

        Body frame is the IK's: +x forward, +y left, origin at the centre of
        the hip_aa rectangle. Each foot sits at its hip origin, plus the
        stance setback fore/aft, plus the stance width outboard.
        """
        return [
            (hip_x + self.stance_x_offset_mm,
             hip_y + (self.stance_width if leg in LEFT_LEGS
                      else -self.stance_width))
            for leg, (hip_x, hip_y, _hip_z) in enumerate(params.HIP_ORIGINS_MM)
        ]

    def _build_turn_levers(self):
        """Per-leg (x, y) mm of foot travel per radian of yaw, and the radius.

        WHY THIS EXISTS. For the body to rotate, each planted foot has to
        travel TANGENTIALLY to a circle about the turn centre. Turning used
        to be pure skid steer -- a fore/aft differential, left legs longer
        and right legs shorter, with no lateral component at all. At this
        robot's proportions that commanded direction is ~50deg off the
        tangent at every foot, and the missing lateral part is the LARGER of
        the two. The ground absorbed the difference as scrub, which is what
        made turning messy.

        The turn centre is the footprint's own centre, which is where the CoM
        sits by construction (stance_x_offset_mm tracks COM_OFFSET_MM), so
        spinning in place really does spin about the robot's middle.

        For a foot at radius r = (rx, ry) from that centre, a body yaw of
        +theta (counter-clockwise) moves the foot to (ry, -rx)*theta in the
        body frame. What is stored is the STRIDE lever, not the foot travel:
        _stroke() runs +0.5 -> -0.5 through the stance, so the foot displaces
        by MINUS the stride vector, and `turn` is positive to the RIGHT
        (clockwise, theta < 0). The two negations cancel and the lever is
        just (ry, -rx).

        Sanity check on the sign: FL has ry = +78.5, so a right turn gives it
        a positive x stride -- exactly what the old left-legs-get-+turn
        differential did. Steering direction is unchanged.

        The tangent is a fixed ANGLE per leg -- atan2(rx, ry), mirrored by
        diagonal pair -- because r is fixed. params.TURN_STROKE_ANGLE_DEG can
        pin that angle to override the geometry; the magnitude still comes
        from the real radius so the rotation rate stays honest.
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

            # Override: keep the derived quadrant (which leg leans which way
            # is not negotiable -- get it wrong and the feet fight) but force
            # the angle. Sign the mirroring off the derived lever so the
            # override is a magnitude-of-angle knob, not a way to invert a leg.
            angle = math.radians(self.turn_stroke_angle_deg)
            levers.append((math.copysign(radius * math.cos(angle), ry),
                           math.copysign(radius * math.sin(angle), -rx)))

        # One angular rate for all four legs, so the largest radius is what
        # sizes the command. With a rectangular footprint all four are equal
        # anyway; this only matters if the stance is ever made asymmetric.
        return levers, max(radii)

    @property
    def turn_stroke_angles_deg(self):
        """Each leg's stance stroke AXIS, degrees from straight fore/aft.

        Folded into (-90, 90], so this is the axis the foot slides along and
        not which way along it -- the direction flips with the turn sign and
        would only obscure the pattern. Diagonal pairs share a value:

            FL +49.7   FR -49.7   RL -49.7   RR +49.7      (current body)

        Reported so the number is checkable by eye against the geometry
        rather than re-derived, and because it TRACKS the body: widening
        BODY_WIDTH_MM to 101 makes it exactly 45deg, to 120 makes it 42.2.
        """
        angles = []
        for tx, ty in self._turn_levers:
            angle = math.degrees(math.atan2(-ty, tx))
            angles.append((angle + 90.0) % 180.0 - 90.0)
        return angles

    # -- configuration -----------------------------------------------------

    def set_stand(self, standing):
        """True = stand at stand_height, False = sit down."""
        self.standing = bool(standing)
        self._target_height = self.stand_height if self.standing else self.sit_height

    def toggle_stand(self):
        self.set_stand(not self.standing)
        return self.standing

    def set_command(self, stride, turn, strafe=0.0):
        """Set locomotion intent from normalized inputs in [-1, 1].

        stride: +1 full speed forward, -1 full speed backward.
        turn:   +1 full rate right, -1 full rate left.
        strafe: +1 full speed LEFT, -1 full speed right.

        All three superpose. stride+strafe is a diagonal walk; stride+turn is
        a curved path, with the instantaneous centre of rotation falling
        wherever the combination puts it. No special case is needed for any
        of that -- they are added as vectors in stride_vector_for_leg().

        MIND THE ODD ONE OUT. `strafe` follows this module's frame, where +y
        is left -- the same convention as body_shift_mm, the foot targets,
        and the IK. `turn` does NOT: it predates the frame work and is
        positive to the RIGHT, which is a negative yaw rate. It is left that
        way because qbi_following_person and qbi_looking_for_person both
        steer through it, and silently inverting them is worse than one
        documented inconsistency. Callers converting from a gamepad have to
        negate one stick axis or the other; qbi_controller_teleop spells out
        which and why.
        """
        self._target_stride = _clamp_unit(stride) * self.max_stride_mm
        self._target_turn = _clamp_unit(turn) * math.radians(self.max_turn_deg)
        self._target_strafe = _clamp_unit(strafe) * self.max_strafe_mm

    def set_body_pose(self, roll=0.0, pitch=0.0, yaw=0.0):
        """Set body attitude from normalized inputs in [-1, 1].

        Scaled by max_roll_deg / max_pitch_deg / max_yaw_deg. Signs are the
        right-hand rule about each positive body axis (see rotation_matrix):
        +roll lifts the LEFT side, +pitch drops the NOSE, +yaw turns LEFT.

        This is a STATIC gesture: the feet stay planted and the chassis
        moves. It composes with walking arithmetically, but nothing stops you
        pitching the body 12deg while trotting and discovering the leg is out
        of reach, so the teleop script zeroes locomotion while posing.
        """
        self._target_pose = (_clamp_unit(roll) * self.max_roll_deg,
                             _clamp_unit(pitch) * self.max_pitch_deg,
                             _clamp_unit(yaw) * self.max_yaw_deg)

    # -- state readouts ----------------------------------------------------

    @property
    def stride_mm(self):
        return self._stride

    @property
    def turn_deg(self):
        """Body yaw per step cycle, degrees. Positive = turning RIGHT."""
        return math.degrees(self._turn)

    @property
    def turn_radius_mm(self):
        """How far the outermost foot sits from the turn centre."""
        return self._turn_radius_mm

    def _march_demand(self):
        """1.0 if the legs should be cycling right now, else 0.0.

        Read off the COMMANDED targets, not the smoothed values: those decay
        geometrically and never reach zero, so a robot told to stop would
        keep stepping forever on a millimetre of leftover stride.
        """
        if not self.standing:
            return 0.0
        if self.march_in_place:
            return 1.0
        # Turn is in radians, the other two in mm, so it is converted to the
        # arc a foot actually travels before they are summed. Comparing a
        # raw radian against a millimetre deadband would make the turn stick
        # ~100x less sensitive than the other two.
        travel = (abs(self._target_stride) + abs(self._target_strafe)
                  + abs(self._target_turn) * self._turn_radius_mm)
        return 1.0 if travel > params.MARCH_DEADBAND_MM else 0.0

    @property
    def march_amount(self):
        """0..1 of the step arc the legs are currently taking.

        1 while walking, 0 standing still with march_in_place off, and
        somewhere between for the ~0.2s it takes to fade either way.
        """
        return self._march

    @property
    def strafe_mm(self):
        """Sideways step length currently in effect. Positive = body LEFT."""
        return self._strafe

    @property
    def body_pose_deg(self):
        """(roll, pitch, yaw) the body is actually holding, degrees.

        Faded in with the stand-up like the other corrections, so this is
        zero while sitting no matter what set_body_pose was handed."""
        if not self.standing:
            return (0.0, 0.0, 0.0)
        return tuple(a * self.stand_progress for a in self._pose)

    @property
    def body_height_mm(self):
        return self._height

    def _swing_side(self, phase):
        """Which side has a foot in the air at `phase`.

        Returns +1 if a RIGHT leg is swinging (so the body should lean
        LEFT, away from it), -1 if a LEFT leg is swinging, and None when all
        four feet are down -- which is the only safe moment to change sides.
        """
        sides = {(-1.0 if leg in LEFT_LEGS else +1.0)
                 for leg, offset in enumerate(self.phases)
                 if ((phase + offset) % 1.0) >= self.duty}
        if not sides:
            return None            # all four down: the only safe moment
        if len(sides) > 1:
            # A trot lifts one leg from EACH side at once, so there is no
            # "away from the lifting foot" to lean towards. Leaning either
            # way would unload a foot that is already in the air.
            return 0.0
        return sides.pop()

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

    def _shift_span_seconds(self):
        """Seconds the sideways move actually gets: the SHORTEST all-down gap
        where the body changes sides, minus the settle margin."""
        changing = [(end - start) for start, end, before, after
                    in self._shift_gaps if before != after]
        if not changing or self.frequency <= 0:
            return 0.0
        return (min(changing) / self.frequency) * (1.0 - SHIFT_SETTLE_FRACTION)

    def _fit_shift_amplitude(self):
        """Largest amplitude whose side-to-side swap obeys both limits.

        Returns (amplitude_mm, limited_by) where limited_by is None, "vel"
        or "acc".

        The move covers D = 2*amplitude in a fixed span T, and for the chosen
        ease its peaks are vel_k*D/T and acc_k*D/T^2. Both are linear in D,
        so the largest legal D is just the smaller of the two solved bounds.

        Time is NOT a free variable here. Spending longer than the gap means
        translating the body while a foot is already airborne, which is the
        exact failure the gap exists to prevent -- so amplitude is what
        gives. If that leaves less shift than you want, the fix is a bigger
        gap (raise WALK_DUTY, or lower WALK_FREQ), not a looser limit.
        """
        wanted = abs(self.body_shift_y_mm)
        if wanted == 0.0:
            return self.body_shift_y_mm, None

        span = self._shift_span_seconds()
        if span <= 0.0:
            # No all-four-down window where the body changes sides, so there
            # is nowhere legal to do the move at all. Report ZERO rather than
            # the requested amplitude: a trot never has such a gap, and a
            # crawl at duty 0.75 has one of exactly zero length. Returning
            # the request there would claim a stability margin that is not
            # being delivered.
            return 0.0, "no gap"

        by_vel = self.shift_max_vel_mm_s * span / self._shift_vel_k
        by_acc = self.shift_max_acc_mm_s2 * span ** 2 / self._shift_acc_k
        allowed = min(by_vel, by_acc) / 2.0          # D is 2 x amplitude

        if allowed >= wanted:
            return self.body_shift_y_mm, None
        return allowed, ("vel" if by_vel < by_acc else "acc")

    @property
    def body_shift_amplitude_mm(self):
        """Sideways amplitude actually in use, after the comfort limits."""
        return self._shift_amplitude

    @property
    def body_shift_limited_by(self):
        """None, "vel" or "acc" -- which limit reduced the amplitude."""
        return self._shift_limited_by

    @property
    def body_shift_peaks(self):
        """(peak velocity mm/s, peak acceleration mm/s^2) of the move as it
        is actually configured. Handy for a status line, and for checking a
        limit change did what you expected."""
        span = self._shift_span_seconds()
        if span <= 0.0:
            return 0.0, 0.0
        travel = 2.0 * abs(self._shift_amplitude)
        return (self._shift_vel_k * travel / span,
                self._shift_acc_k * travel / span ** 2)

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
                return before + (after - before) * self._shift_ease(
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
        # Scaled by _march for the same reason the step arc is: the lean
        # exists to unload whichever foot is about to lift, so with no foot
        # lifting there is nothing to lean for, and swaying a stationary
        # robot side to side is motion nobody asked for.
        return (self._shift_amplitude * self.lateral_demand()
                * self.stand_progress * self._march)

    @property
    def speed(self):
        """Combined magnitude of translation + rotation, in mm of foot travel.

        The turn is converted to the arc a foot sweeps, so the three terms
        are all in the same unit and can honestly be added.
        """
        return (abs(self._stride) + abs(self._strafe)
                + abs(self._turn) * self._turn_radius_mm)

    def stride_vector_for_leg(self, leg):
        """(x, y) step vector this leg is currently taking, in mm.

        All three commands superpose as plain vectors:

          stride  the same fore/aft component on every leg
          strafe  the same sideways component on every leg
          turn    a PER-LEG component, tangential to the circle the feet
                  turn about -- this is the one that used to be missing

        Turning used to be a fore/aft differential and nothing else, which
        is ~50deg off the tangent at every foot on this robot. The lateral
        part it left out is the bigger half, and the ground had to absorb it
        as scrub. See _build_turn_levers() for the derivation and the signs.
        """
        lever_x, lever_y = self._turn_levers[leg]
        return (self._stride + lever_x * self._turn,
                self._strafe + lever_y * self._turn)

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
        self._strafe += (self._target_strafe - self._strafe) * self.locomotion_smoothing
        self._height += (self._target_height - self._height) * self.height_smoothing

        # Fade the step arc in and out rather than switching it, so a foot
        # caught in the air when the stick is released is SET DOWN instead of
        # dropped. Snapped to the endpoint once it is within a micron of it:
        # unlike the blends above, this one MULTIPLIES the step height, and
        # an idle robot whose feet twitch at 10^-7 mm is harder to reason
        # about than one that is provably still.
        want_march = self._march_demand()
        self._march += (want_march - self._march) * self.locomotion_smoothing
        if abs(self._march - want_march) < 1e-6:
            self._march = want_march
        self._pose = tuple(
            now + (want - now) * self.pose_smoothing
            for now, want in zip(self._pose, self._target_pose))

        # Advance gait phase by elapsed time rather than absolute wall clock,
        # so changing self.frequency mid-run doesn't make the phase jump.
        self._phase_accum = (self._phase_accum + dt * self.frequency) % 1.0

        # How tall a step arc the legs are taking. Zero while sitting, zero
        # while standing idle (unless march_in_place is on), and full while
        # walking -- with _march doing the fading between.
        #
        # Note there is still no separate ramp from "stepping" to "walking":
        # stride is just another quantity scaled onto the same up/down
        # motion, and it blends in via locomotion_smoothing, so pushing the
        # stick does not need a transition of its own.
        step_height = self.max_step_height_mm * self._march

        ground_z = -self._height

        # Both corrections are stance-only: a sitting robot is crouched with
        # its feet parked under the hips, and neither leaning it sideways
        # nor setting its feet back is wanted there.
        setback = self.stance_offset_now
        shift_y = self.body_shift_mm

        targets = []
        for leg in (FL, FR, RL, RR):
            travel, lift = self._stroke(leg)
            # ONE stroke, scaled onto both axes by this leg's step vector.
            # That is what makes a diagonal walk, a turn, and any mixture of
            # them fall out for free: the foot traces a single straight line
            # in the direction of travel rather than two motions fighting.
            # For a turn that line is this leg's tangent, which is the whole
            # point of stride_vector_for_leg().
            step_x, step_y = self.stride_vector_for_leg(leg)
            x = travel * step_x + setback
            y_travel = travel * step_y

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
            #
            # y_travel carries the same sign logic and for the same reason:
            # a POSITIVE strafe walks the body LEFT, so the planted foot has
            # to slide RIGHT relative to its hip. _stroke() already runs from
            # +0.5 down to -0.5 through the stance, so multiplying by a
            # positive strafe gives exactly that. The turn's contribution to
            # step_y rides on the identical convention.
            y = self.stance_width if leg in LEFT_LEGS else -self.stance_width
            targets.append((x, y + y_travel - shift_y, ground_z + lift * step_height))

        # Body attitude goes on LAST, over the finished stance. It is a
        # rotation of the whole chassis about the hip rectangle's centre, so
        # it cannot be folded into the per-leg maths above -- each hip moves
        # differently under one rotation. Skipped entirely at zero pose, both
        # to keep the no-gesture path byte-identical to what it was before
        # poses existed and because it is 12 multiplies a leg.
        roll, pitch, yaw = self.body_pose_deg
        if roll or pitch or yaw:
            targets = body_pose_targets(targets, roll, pitch, yaw)
        return targets

    def _stroke(self, leg):
        """(travel, lift) for this leg at the current phase, both unitless.

        travel runs +0.5 -> -0.5 through the stance (foot planted, sliding
        backward relative to the body) and -0.5 -> +0.5 through the swing,
        so multiplying it by a step length in any direction gives that
        direction's component of the foot path. lift is 0..1 of the swing
        arc, zero the whole time the foot is down.

        Splitting this out of the position maths is what let strafing be
        added without touching the schedule: direction is the caller's
        business, timing is this function's.

        BOTH HALVES OF THE SWING MATCH THE STANCE AT THE ENDS. They used to
        be plain linear travel plus a half-sine arc, and both stepped:

          - travel ran at -1/duty through the stance and +1/(1-duty) through
            the swing, so the foot's horizontal velocity REVERSED
            instantaneously at liftoff and again at touchdown. At duty 0.85
            that is a jump of 7.9 stride-lengths per cycle, in one tick.
          - sin(p*pi) has slope +-pi at p=0 and p=1, so the foot also went
            from zero vertical speed to full lift rate instantly.

        A step in velocity is unbounded acceleration, and the servos are
        acceleration-limited: measured knee demand was 5400-15600 deg/s2 at
        the transitions against a usable ceiling of roughly 1000, versus a
        MEDIAN of about 1 deg/s2 through the rest of the cycle. The joints
        cannot follow it, and what you see instead is the foot path bowing
        off its commanded line four times per cycle -- and a planted foot
        being yanked, which is the robot shoving itself sideways at exactly
        the moment the gait is least able to absorb it.

        So the swing is a cubic Hermite in travel, entering and leaving at
        the stance rate (the foot is already moving backward at ground speed
        when it touches down -- no scrub), and a raised cosine in lift,
        which leaves and meets the ground at zero vertical speed. Together
        that is the usual cycloidal foot path.

        The cost is ground clearance EARLY in the swing: a raised cosine is
        at 0.10 of full height a tenth of the way through, where the old
        half-sine was at 0.31. It still reaches the same peak at mid-swing.
        If the toe starts catching on liftoff, raise MAX_STEP_HEIGHT_MM
        rather than going back to the half-sine.
        """
        if not self.standing:
            # Sitting: park every foot directly under its hip.
            return 0.0, 0.0

        cycle = (self._phase_accum + self.phases[leg]) % 1.0

        if cycle < self.duty:
            # STANCE: on the ground, travelling from +half to -half.
            p = cycle / self.duty if self.duty > 0 else 0.0
            return 0.5 - p, 0.0

        # SWING: in the air, returning from -half to +half.
        swing_span = 1.0 - self.duty
        p = (cycle - self.duty) / swing_span if swing_span > 0 else 0.0

        # Stance travel rate expressed per unit of SWING progress, so the
        # two halves can be matched: the stance covers -1 per duty of a
        # cycle, and one unit of p is (1 - duty) of a cycle.
        rate = -(swing_span / self.duty) if self.duty > 0 else 0.0

        # Cubic Hermite from -0.5 to +0.5 with that slope at both ends.
        # The tangent term is rate*(2p^3 - 3p^2 + p), factored; it vanishes
        # at p=0 and p=1 so the endpoints stay put, and its derivative is
        # rate*(6p^2 - 6p + 1), which is exactly `rate` at both.
        travel = (-0.5 + (3.0 - 2.0 * p) * p * p
                  + rate * p * (2.0 * p - 1.0) * (p - 1.0))

        return travel, 0.5 * (1.0 - math.cos(2.0 * math.pi * p))


def _clamp_unit(value):
    return max(-1.0, min(1.0, value))


def _smoothstep(t):
    """Ease in and out over 0..1. Zero SLOPE at both ends, so the body
    starts and finishes its sideways move at rest rather than jerking into
    and out of it.

    Its acceleration still STEPS from zero to peak at both ends, though --
    infinite jerk, and that snap is what you feel through the chassis.
    _smootherstep exists for that."""
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def _smootherstep(t):
    """Like _smoothstep, but zero ACCELERATION at both ends as well, so the
    body eases into and out of the move instead of snapping into it."""
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


# profile -> (function, peak |velocity| factor, peak |acceleration| factor)
# for a move of distance D over span T, peaks are factor*D/T and factor*D/T^2.
# Both are exact: smoothstep peaks at s'(0.5)=1.5 and |s''(0)|=6;
# smootherstep at s'(0.5)=1.875 and |s''((3-sqrt(3))/6)|=10/sqrt(3).
SHIFT_PROFILES = {
    "smoothstep": (_smoothstep, 1.5, 6.0),
    "smootherstep": (_smootherstep, 1.875, 10.0 / math.sqrt(3.0)),
}
