"""inverse kinematics solver for one 3-dof leg using the mechanical dimensions of QBi"""

import math
import time
from qbi_robot_parameters import BODY_LENGTH_MM, BODY_WIDTH_MM, HIP_LINK_MM, THIGH_MM, SHIN_MM

# --- ROBOT DIMENSIONS (mm) -- see qbi_robot_parameters.py, the source of truth ---
L = BODY_LENGTH_MM   # Body Length -- not currently used below, kept for future whole-body work
W = BODY_WIDTH_MM    # Body Width -- not currently used below, kept for future whole-body work
L1 = HIP_LINK_MM     # Hip Link (Side offset)
L2 = THIGH_MM        # Thigh Length
L3 = SHIN_MM         # Shin Length

class QBiKinematics:
    """Analytic 3-DOF leg IK, in a RIGHT-HANDED, REP-103 frame.

    FRAME CONVENTION (foot position relative to the HIP JOINT, mm). 
    Following ROS REP-103 right-handed convention.
    This is the single source of truth for what each sign means and is the SAME for all four legs. 
    Every caller and every calibration sign decision traces back here:
      x: POSITIVE = FORWARD (toward the robot's head), negative = backward.
      y: POSITIVE = LEFT, negative = right.  --
      z: POSITIVE = UP. The foot is below the hip, so z is always negative
         in practice (fully extended straight down: z = -(L2+L3)).

    JOINT ANGLE CONVENTION -- each theta is a right-hand-rule rotation about
    a FIXED body axis, the same axis for both sides. Nothing mirrors:
      theta1 (hip_aa): rotation about +x. 0 = hip link horizontal. Positive rolls the
                       foot toward +y (left), so a WIDER stance is POSITIVE
                       on the LEFT legs and NEGATIVE on the RIGHT legs.
      theta2 (hip_fe): rotation about +y. 0 = thigh straight down.
                       POSITIVE swings the leg BACKWARD (toward -x).
      theta3 (knee):   rotation about +y, relative to the THIGH. 0 = shin inline with the
                       thigh (leg fully straight). POSITIVE would swing the
                       shin backward.

    These three are consistent with each other in a way the old convention
    was not: previously theta2 counted a FORWARD swing as positive while
    theta3 counted a forward swing as negative, so the two hip/knee angles
    disagreed about which way was positive. Both now measure backward-
    positive about the same +y axis, which is also what a URDF with
    axis="0 1 0" on both joints would produce.

    Sign facts are enforced by qbi_dev_tests/test_ik_math.py.

    Unreachable targets never raise and never snap to a wild pose: targets
    inside the L1 cylinder are projected out to its surface, targets beyond
    full leg extension resolve to the straight leg pointing at the target
    (the acos clamps), and a warning is printed at most once per second.
    """

    _WARN_INTERVAL_S = 1.0

    def __init__(self):
        self._last_warn_time = 0.0

    def _warn(self, message):
        now = time.monotonic()
        if now - self._last_warn_time >= self._WARN_INTERVAL_S:
            self._last_warn_time = now
            print(f"ik_solver: {message}")

    def solve_leg_ik(self, x, y, z, leg_index):
        """
        Calculates joint angles for a single leg.
        Inputs:
            x, y, z: Desired foot position relative to the HIP JOINT (not body
                     center) -- see the class docstring for the sign convention.
                     y is POSITIVE LEFT for every leg.
            leg_index: 0=FL, 1=FR, 2=RL, 3=RR (picks which way the L1 hip link
                       points: +y on the left legs, -y on the right ones)
        Returns:
            [theta1, theta2, theta3] in DEGREES
        """

        # Which way this leg's rigid L1 hip link points along y. This is the
        # ONLY place leg_index enters the math -- the angle conventions
        # themselves are identical on both sides.
        outboard = -1.0 if leg_index in (1, 3) else 1.0

        # 1. SIDEWAYS (Hip AA), a rotation about the +x axis.
        #
        # Everything distal to the hip_aa joint -- the L1 link and the whole
        # thigh/shin plane hanging off its tip -- is one rigid body rotating
        # about x. So theta1 is just the angle between where that assembly
        # points at rest and where it has to point to put the foot at (y, z).

        yz_dist = math.sqrt(y**2 + z**2)

        # Target inside the hip-link cylinder is unreachable -- project it
        # radially out to the nearest reachable point on the cylinder surface
        # instead of bailing out to a wild fixed pose.
        if yz_dist < L1:
            if yz_dist < 1e-9:
                # Fully degenerate (foot AT the hip): no radial direction to
                # project along, so pick straight-outboard for this side.
                y = outboard * L1
                z = 0.0
            else:
                scale = L1 / yz_dist
                y *= scale
                z *= scale
            yz_dist = L1
            self._warn(f"target ({x:.0f}, {y:.0f}, {z:.0f}) inside hip-link "
                       f"cylinder, projected out to reachable surface")

        # Depth of the leg PLANE below the hip, i.e. how far down the thigh
        # and shin have to reach once the L1 offset is accounted for.
        # Negative because the plane is below the hip. L1/yz_dist <= 1 is
        # guaranteed by the projection above, so this stays real.
        z_eff = -math.sqrt(max(0.0, yz_dist**2 - L1**2))

        # A rotation about +x by theta1 maps the (y, z) plane onto itself,
        # advancing every vector's angle by theta1. At theta1 = 0 the leg
        # assembly's foot sits at (outboard*L1, z_eff); it has to end up at
        # (y, z). Both have length yz_dist, so the rotation between them is
        # the difference of their angles -- one atan2 each, no quadrant
        # branching and no separate left/right formula.
        theta1 = math.atan2(z, y) - math.atan2(z_eff, outboard * L1)
        # Fold into (-pi, pi]: the subtraction above can land at +-2pi near
        # the frame's wrap point, and a joint angle of 350deg is the same
        # pose as -10deg but blows straight through the safe-range clamp.
        theta1 = math.atan2(math.sin(theta1), math.cos(theta1))

        # 2. LEG PLANE (hip_fe and knee), both rotations about the +y axis.
        # A planar 2-link problem now: reach distance d from the hip_fe axis
        # to the foot, with the thigh L2 and shin L3.

        d = math.sqrt(x**2 + z_eff**2)
        if d > L2 + L3:
            self._warn(f"target ({x:.0f}, {y:.0f}, {z:.0f}) beyond full leg "
                       f"extension, clamping to straight leg toward it")
        # Floored to keep the phi_thigh division defined at the (degenerate)
        # foot-at-hip-pitch-axis pose.
        d = max(d, 1e-9)

        # KNEE (theta3), law of cosines:
        #   d^2 = L2^2 + L3^2 - 2*L2*L3*cos(interior angle at the knee)
        # The interior angle is pi when the leg is straight, so the JOINT
        # angle -- the deviation from straight -- is (interior - pi), which
        # is <= 0 and reaches -pi at a full fold. The leg is built knees-
        # back, so the shin always folds forward under the thigh: negative
        # about +y. There is no second solution to choose between.
        cos_knee = (L2**2 + L3**2 - d**2) / (2 * L2 * L3)
        cos_knee = max(-1.0, min(1.0, cos_knee))   # clamp: beyond-reach targets
        theta3 = math.acos(cos_knee) - math.pi

        # HIP_FE (theta2). Direction of the foot from the hip, measured about
        # +y so that BACKWARD is positive: straight down is 0, and a foot at
        # +x (forward) gives a negative angle.
        phi_foot = math.atan2(-x, -z_eff)

        # Interior angle at the hip between the thigh and the straight
        # hip-to-foot line. The shin folds forward, which puts the thigh
        # BACKWARD of that line -- positive about +y.
        cos_thigh = (L2**2 + d**2 - L3**2) / (2 * L2 * d)
        cos_thigh = max(-1.0, min(1.0, cos_thigh))
        phi_thigh = math.acos(cos_thigh)

        theta2 = phi_foot + phi_thigh

        return [math.degrees(theta1), math.degrees(theta2), math.degrees(theta3)]

# --- TEST CODE ---
if __name__ == "__main__":
    ik = QBiKinematics()

    # Test: Put foot directly under hip, 150mm down.
    # y = +42 is OUTBOARD for the front-left leg (y is positive LEFT).
    # Expect: Hip AA = 0, leg bends slightly.
    print("Testing Stand Position (0, 42, -150):")
    angles = ik.solve_leg_ik(0, 42, -150, 0) # Test Front Left (0)
    print(f"Result: {angles}")
    print(f"  > Hip AA:   {angles[0]:.1f}")
    print(f"  > Thigh:    {angles[1]:.1f}")
    print(f"  > Knee:     {angles[2]:.1f}")
