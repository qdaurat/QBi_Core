"""Inverse kinematics tests. Pure math, no hardware.

1. SIGN FACTS: the conventions everything is calibrated against (see the
   qbi.hardware.ik docstring). A silently flipped sign shows up as a
   calibration or motor_dir mystery, so each one is pinned here.
2. ROUND-TRIP: an independent FK composed with the IK over thousands of
   random reachable poses reproduces the input angles.

Frame: REP-103, +x forward, +y LEFT, +z up; each theta a right-hand-rule
rotation about a fixed body axis. Outboard is +y on the left legs and -y on
the right, hence the outboard() helper.
"""

import math
import random

from qbi import params
from qbi.hardware.ik import QBiKinematics, L1, L2, L3

ik = QBiKinematics()

FL, FR, RL, RR = 0, 1, 2, 3  # leg indices: left legs 0/2, right legs 1/3
ALL_LEGS = (FL, FR, RL, RR)


def outboard(leg_index):
    """Sign of the outboard y direction: +1 on the left legs, -1 on the right."""
    return -1.0 if leg_index in (FR, RR) else 1.0


def forward_kinematics(t1_deg, t2_deg, t3_deg, leg_index):
    """Independent FK in the IK's convention.

    theta1 rolls the leg about +x; theta2 and theta3 rotate about +y,
    backward positive, theta3 relative to the thigh (so the shin is at
    theta2 + theta3). The leg triangle starts at the hip_fe pivot,
    HIP_FE_X_OFFSET_MM fore/aft of the hip_aa axis.
    """
    t1, t2, t3 = map(math.radians, (t1_deg, t2_deg, t3_deg))
    x = params.HIP_FE_X_OFFSET_MM[leg_index] - (L2 * math.sin(t2) + L3 * math.sin(t2 + t3))
    z_eff = -(L2 * math.cos(t2) + L3 * math.cos(t2 + t3))
    y0 = outboard(leg_index) * L1
    c, s = math.cos(t1), math.sin(t1)
    return x, y0 * c - z_eff * s, y0 * s + z_eff * c


def test_zero_pose_is_exact():
    """The straight leg (foot straight down at |y|=L1, outboard) is [0, 0, 0].

    Tolerance 1e-4 deg: here cos_knee is exactly -1, where acos amplifies
    rounding (still ~1000x below one servo step)."""
    for leg in ALL_LEGS:
        y = outboard(leg) * L1     # straight down from the hip_fe pivot
        for angle in ik.solve_leg_ik(params.HIP_FE_X_OFFSET_MM[leg], y, -(L2 + L3), leg):
            assert abs(angle) < 1e-4, f"zero pose not exact for leg {leg}"


def test_axes_are_right_hand_rule_about_fixed_body_axes():
    """Each theta is a right-hand-rule rotation about a FIXED body axis, the
    same on all four legs (hip_aa "1 0 0", hip_fe and knee "0 1 0" in URDF
    terms, no per-side fixups). Checked on every leg."""
    for leg in ALL_LEGS:
        base = forward_kinematics(0, 30, -60, leg)

        # +theta1 about +x carries the foot toward +y (LEFT) on EVERY leg.
        rolled = forward_kinematics(10, 30, -60, leg)
        assert rolled[1] > base[1] + 1.0, (
            f"leg {leg}: +theta1 moved the foot to y={rolled[1]:.1f} from "
            f"{base[1]:.1f} -- it must move LEFT (+y) on every leg")

        # +theta2 about +y swings the leg BACKWARD (-x) on EVERY leg.
        swung = forward_kinematics(0, 40, -60, leg)
        assert swung[0] < base[0] - 1.0, (
            f"leg {leg}: +theta2 moved the foot to x={swung[0]:.1f} from "
            f"{base[0]:.1f} -- it must move BACKWARD (-x)")

        # theta3 shares that axis, so a MORE NEGATIVE knee folds the shin
        # forward under the thigh, carrying the foot forward (+x).
        folded = forward_kinematics(0, 30, -80, leg)
        assert folded[0] > base[0] + 1.0, (
            f"leg {leg}: folding the knee moved the foot to "
            f"x={folded[0]:.1f} from {base[0]:.1f} -- it must fold FORWARD")


def test_hip_fe_sign_backward_positive():
    """At fixed z, moving the foot BACKWARD strictly increases theta2.
    (Not "positive for x < 0": a bent knee tilts the thigh, so the baseline
    shifts with z.) z = -150 is just a depth well inside the workspace."""
    z = -150
    for leg in ALL_LEGS:
        y = outboard(leg) * L1
        back, mid, fwd = (ik.solve_leg_ik(x, y, z, leg)[1]
                          for x in (-40, 0, 40))
        assert back > mid > fwd, (
            f"leg {leg}: theta2 should increase as the foot goes BACKWARD, "
            f"got back={back:.1f} mid={mid:.1f} fwd={fwd:.1f}")


def test_hip_aa_wide_stance_is_positive_left_negative_right():
    """Wider stance -> theta1 POSITIVE on the left legs, NEGATIVE on the
    right: one +x axis, but outboard points opposite ways."""
    for leg in ALL_LEGS:
        wide = ik.solve_leg_ik(0, outboard(leg) * 85, -150, leg)[0]
        if outboard(leg) > 0:
            assert wide > 1.0, f"left leg {leg}: wide stance gave {wide:.2f}, want positive"
        else:
            assert wide < -1.0, f"right leg {leg}: wide stance gave {wide:.2f}, want negative"


def test_knee_always_negative():
    """theta3 <= 0 for every reachable pose: knees-back, the shin only folds
    FORWARD (negative about +y). The knee's safe range relies on it."""
    rng = random.Random(0)
    for _ in range(2000):
        leg = rng.choice(ALL_LEGS)
        x = rng.uniform(-80, 80)
        y = outboard(leg) * rng.uniform(30, 100)
        z = rng.uniform(-185, -60)
        theta3 = ik.solve_leg_ik(x, y, z, leg)[2]
        assert theta3 <= 1e-9, f"positive knee angle {theta3} at ({x:.0f},{y:.0f},{z:.0f})"


def test_left_right_mirror():
    """Mirroring y and switching side negates theta1 and keeps theta2/theta3."""
    rng = random.Random(1)
    for _ in range(500):
        x = rng.uniform(-60, 60)
        y = rng.uniform(42, 100)          # +y = outboard on the LEFT legs
        z = rng.uniform(-180, -70)
        left = ik.solve_leg_ik(x, y, z, FL)
        right = ik.solve_leg_ik(x, -y, z, FR)
        assert abs(left[0] + right[0]) < 1e-9
        assert abs(left[1] - right[1]) < 1e-9
        assert abs(left[2] - right[2]) < 1e-9


def test_fk_round_trip():
    """IK(FK(angles)) == angles over random reachable poses, all four legs.

    Skips poses within 10% of the hip-link cylinder (yz_dist ~ L1), where
    the IK is ill-conditioned and rounding is amplified."""
    rng = random.Random(2)
    checked = 0
    for _ in range(5000):
        t1 = rng.uniform(-30, 30)
        t2 = rng.uniform(-40, 85)   # backward-positive: the safe range is 0..90
        t3 = rng.uniform(-150, -5)
        leg = rng.choice(ALL_LEGS)
        x, y, z = forward_kinematics(t1, t2, t3, leg)
        if z > -20 or math.sqrt(y**2 + z**2) < L1 * 1.1:
            continue
        solved = ik.solve_leg_ik(x, y, z, leg)
        err = max(abs(a - b) for a, b in zip(solved, (t1, t2, t3)))
        assert err < 1e-6, f"round-trip error {err:.2e} at ({t1:.1f},{t2:.1f},{t3:.1f}) leg {leg}"
        checked += 1
    assert checked > 3000, "too many poses skipped -- FK or filter is broken"


def test_unreachable_targets_never_crash():
    """Degenerate and unreachable targets (foot at the hip, inside L1,
    beyond reach) return finite angles, never raise."""
    nasty = [
        (0, 0, 0),        # foot exactly at the hip
        (0, 42, 0),       # on the L1 cylinder surface, d == 0
        (0, 5, -5),       # inside the L1 cylinder
        (0, 42, -500),    # far beyond full extension
        (300, 42, -50),   # far forward
    ]
    for x, y, z in nasty:
        for leg in ALL_LEGS:
            # Mirror y so the target stays on this leg's outboard side.
            angles = ik.solve_leg_ik(x, outboard(leg) * y, z, leg)
            assert all(math.isfinite(a) for a in angles), \
                f"non-finite result for {(x, y, z)} leg {leg}"
    # Beyond full extension must resolve to a straight leg pointing at the target.
    assert abs(ik.solve_leg_ik(0, 42, -500, FL)[2]) < 1e-6


# Output bounds that follow from the formulas, whatever the input:
#   theta1  folded into (-180, 180]. Unfolded it can reach ~+-360, and 350 deg
#           (the same pose as -10) would sail past the safe-range clamp.
#   theta2  atan2 in [-90, 90] plus an acos in [0, 180]: [-90, 270]. Above
#           180 only for degenerate targets the safe-range clamp catches.
#   theta3  acos(...) - 180: [-180, 0], the knees-back fact.
STRUCTURAL_RANGE_DEG = {
    "theta1": (-180.0, 180.0),
    "theta2": (-90.0, 270.0),
    "theta3": (-180.0, 0.0),
}


def test_angles_stay_within_their_structural_ranges():
    """Even fed nonsense, every output stays inside the range its formula
    can produce. Pins theta1's wrap fold in particular."""
    rng = random.Random(3)
    for _ in range(20000):
        leg = rng.choice(ALL_LEGS)
        angles = ik.solve_leg_ik(rng.uniform(-200, 200),
                                 rng.uniform(-200, 200),
                                 rng.uniform(-250, 250), leg)
        for name, a in zip(("theta1", "theta2", "theta3"), angles):
            lo, hi = STRUCTURAL_RANGE_DEG[name]
            assert lo - 1e-9 <= a <= hi + 1e-9, \
                f"{name}={a:.1f} outside {lo}..{hi} for leg {leg}"
