"""Analytic inverse kinematics for one 3-DOF QBi leg.

Frame (REP-103, right-handed, the same for all four legs). Foot position in
mm relative to that leg's HIP_AA AXIS:
  x  + forward (toward the head)
  y  + LEFT, so outboard is +y on FL/RL and -y on FR/RR
  z  + up; a foot is below the hip, so z < 0 (straight leg: z = -(L2+L3))
The hip_fe pivot sits params.HIP_FE_X_OFFSET_MM fore/aft of the hip_aa axis
(negative = toward the tail); solve_leg_ik takes it off x itself.

Joint angles, degrees. Each is a right-hand-rule rotation about a FIXED body
axis, the same axis on both sides, so nothing mirrors and the values map
straight onto a URDF:
  theta1 hip_aa  about +x. 0 = hip link horizontal (foot straight down at
                 |y| = L1). Positive rolls the foot toward +y, so a WIDER
                 stance is + on the left legs and - on the right legs.
  theta2 hip_fe  about +y. 0 = thigh straight down. BACKWARD is positive.
  theta3 knee    about +y, relative to the thigh. 0 = leg straight. Always
                 <= 0: the leg is built knees-back, so the shin only folds
                 forward; -180 is a full fold.

Unreachable targets never raise: targets inside the L1 cylinder are
projected onto it, targets beyond full extension give the straight leg
pointing at them, and a warning prints at most once a second.
"""

import math
import time

from qbi.params import HIP_LINK_MM, THIGH_MM, SHIN_MM, HIP_FE_X_OFFSET_MM

L1 = HIP_LINK_MM     # hip link, sideways offset from hip_aa to the leg plane
L2 = THIGH_MM
L3 = SHIN_MM


class QBiKinematics:
    """solve_leg_ik(x, y, z, leg_index) -> [theta1, theta2, theta3]."""

    _WARN_INTERVAL_S = 1.0

    def __init__(self):
        self._last_warn_time = 0.0

    def _warn(self, message):
        now = time.monotonic()
        if now - self._last_warn_time >= self._WARN_INTERVAL_S:
            self._last_warn_time = now
            print(f"ik: {message}")

    def solve_leg_ik(self, x, y, z, leg_index):
        """Joint angles [theta1, theta2, theta3] in degrees for a foot target.

        x, y, z: foot position in mm relative to the hip_aa axis (see the
        module docstring). leg_index: 0=FL, 1=FR, 2=RL, 3=RR; it only picks
        which way the L1 link points (+y left, -y right) and which
        HIP_FE_X_OFFSET_MM applies.
        """
        outboard = -1.0 if leg_index in (1, 3) else 1.0
        x = x - HIP_FE_X_OFFSET_MM[leg_index]     # the leg triangle starts at hip_fe

        # 1. hip_aa, about +x. Everything past the joint (L1 link plus the
        # thigh/shin plane) is one rigid body rotating about x.
        yz_dist = math.sqrt(y**2 + z**2)

        # Inside the hip-link cylinder is unreachable: project radially out.
        if yz_dist < L1:
            if yz_dist < 1e-9:
                # Foot AT the hip: no direction to project along.
                y = outboard * L1
                z = 0.0
            else:
                scale = L1 / yz_dist
                y *= scale
                z *= scale
            yz_dist = L1
            self._warn(f"target ({x:.0f}, {y:.0f}, {z:.0f}) inside hip-link "
                       f"cylinder, projected out to reachable surface")

        # Depth of the leg plane below the hip (negative: below).
        z_eff = -math.sqrt(max(0.0, yz_dist**2 - L1**2))

        # At theta1 = 0 the foot would sit at (outboard*L1, z_eff); it must
        # reach (y, z). Same length, so theta1 is the difference of their
        # angles -- one formula for both sides.
        theta1 = math.atan2(z, y) - math.atan2(z_eff, outboard * L1)
        # Fold into (-pi, pi]: 350 deg is -10 deg, but would blow through the
        # safe-range clamp.
        theta1 = math.atan2(math.sin(theta1), math.cos(theta1))

        # 2. hip_fe and knee, both about +y: a planar 2-link problem from the
        # hip_fe axis to the foot at distance d.
        d = math.sqrt(x**2 + z_eff**2)
        if d > L2 + L3:
            self._warn(f"target ({x:.0f}, {y:.0f}, {z:.0f}) beyond full leg "
                       f"extension, clamping to straight leg toward it")
        d = max(d, 1e-9)

        # Knee, law of cosines. The interior angle is pi when straight, so the
        # joint angle is (interior - pi): <= 0, -pi at a full fold. Knees-back
        # build, so there is no second solution.
        cos_knee = (L2**2 + L3**2 - d**2) / (2 * L2 * L3)
        cos_knee = max(-1.0, min(1.0, cos_knee))
        theta3 = math.acos(cos_knee) - math.pi

        # hip_fe: direction of the foot about +y (backward positive, so a
        # forward foot is negative), plus the interior angle between thigh and
        # hip-to-foot line. The shin folds forward, so the thigh lies BACKWARD
        # of that line: positive.
        phi_foot = math.atan2(-x, -z_eff)
        cos_thigh = (L2**2 + d**2 - L3**2) / (2 * L2 * d)
        cos_thigh = max(-1.0, min(1.0, cos_thigh))
        phi_thigh = math.acos(cos_thigh)
        theta2 = phi_foot + phi_thigh

        return [math.degrees(theta1), math.degrees(theta2), math.degrees(theta3)]
