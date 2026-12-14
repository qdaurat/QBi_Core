#!/usr/bin/env python3
"""Pure-math regression tests for ik_solver.py -- NO hardware, no serial
port; safe to run anywhere, anytime:

    python3 qbi_dev_tests/test_ik_math.py

(or via pytest). Two layers:

1. SIGN FACTS -- the structural conventions everything else in this repo is
   calibrated against (see ik_solver.QBiKinematics's class docstring, and
   HARDSTOP_LOGICAL_DEG in qbi_factory_setup/qbi_homing_procedure.py). Every
   motor_dir flip-flop incident so far came from one of these silently
   flipping in someone's head; these asserts make each one loud instead.
2. ROUND-TRIP -- forward kinematics reconstructed independently from the
   leg geometry, composed with the IK over thousands of random reachable
   poses, must reproduce the input angles to numerical precision. This
   catches any actual algebra regression, not just sign regressions.

The frame is REP-103 right-handed: +x forward, +y LEFT, +z up, with every
theta a right-hand-rule rotation about a FIXED body axis. y is a body
direction, NOT a per-leg "outboard" one, so outboard is +y on the left legs
and -y on the right ones -- which is why the helper below exists rather than
each test hardcoding a sign.
"""

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import qbi_robot_parameters as params  # noqa: E402
from qbi_hardware.ik_solver import QBiKinematics, L1, L2, L3  # noqa: E402

ik = QBiKinematics()

FL, FR, RL, RR = 0, 1, 2, 3  # leg indices: left legs 0/2, right legs 1/3
ALL_LEGS = (FL, FR, RL, RR)


def outboard(leg_index):
    """Sign of the AWAY-FROM-BODY y direction for this leg: +1 left, -1 right.

    Not a convention mirror -- the convention is one right-handed frame for
    the whole robot. This is just the geometric fact that the two sides face
    opposite ways, so "wider stance" means +y on FL/RL and -y on FR/RR.
    """
    return -1.0 if leg_index in (FR, RR) else 1.0


def forward_kinematics(t1_deg, t2_deg, t3_deg, leg_index):
    """Independent FK matching ik_solver's documented convention.

    theta1 rolls the whole leg assembly about +x. theta2 and theta3 both
    rotate about +y with BACKWARD positive, and theta3 is measured relative
    to the THIGH (a joint angle, as URDF defines it), so the shin's absolute
    angle is theta2 + theta3 -- that composition is the reason parallel
    joint axes are worth having.
    """
    t1, t2, t3 = map(math.radians, (t1_deg, t2_deg, t3_deg))
    # Both links hang straight down at zero and swing backward (-x) as their
    # angle goes positive.
    # The leg triangle starts at the hip_fe pivot, HIP_FE_X_OFFSET_MM
    # fore/aft of the hip_aa axis the targets are measured from.
    x = params.HIP_FE_X_OFFSET_MM[leg_index] - (L2 * math.sin(t2) + L3 * math.sin(t2 + t3))
    z_eff = -(L2 * math.cos(t2) + L3 * math.cos(t2 + t3))
    y0 = outboard(leg_index) * L1
    c, s = math.cos(t1), math.sin(t1)
    return x, y0 * c - z_eff * s, y0 * s + z_eff * c


def test_zero_pose_is_exact():
    """Fully straight leg (foot straight down at |y|=L1, outboard) must give
    [0, 0, 0] -- this anchors the entire homing procedure's zero pose.

    Tolerance is 1e-4deg, not exactly 0: at this EXACT pose cos_knee lands
    exactly on -1, where acos's derivative is infinite, so any ordinary
    floating-point rounding in computing d gets amplified -- genuine
    numerical ill-conditioning at this one singular point, not an IK
    correctness issue (1e-4deg is ~1000x below a single servo step). The
    magnitude of that amplification depends on L2/L3's specific values,
    which is exactly why this went from ~1e-12deg (with the old 80/106
    geometry) to ~1e-6deg after re-measuring SHIN_MM to 101.7 -- still
    utterly negligible, but past a naively tight threshold."""
    for leg in ALL_LEGS:
        y = outboard(leg) * L1     # straight down from the hip_fe pivot
        for angle in ik.solve_leg_ik(params.HIP_FE_X_OFFSET_MM[leg], y, -(L2 + L3), leg):
            assert abs(angle) < 1e-4, f"zero pose not exact for leg {leg}"


def test_axes_are_right_hand_rule_about_fixed_body_axes():
    """The heart of the convention: each theta is a right-hand-rule rotation
    about a FIXED body axis, the SAME axis on all four legs.

    Checked through the FK, on every leg, so it cannot pass by accident on
    one side. This is what makes the frame portable to URDF/ROS: hip_aa is
    axis="1 0 0", hip_fe and knee are axis="0 1 0", with no per-side sign
    fixups anywhere.
    """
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
    """At fixed z, moving the foot BACKWARD (-x) strictly INCREASES theta2;
    moving it forward (+x) strictly decreases it. (theta2 isn't simply
    "positive for x<0" away from the exact zero pose -- a bent knee tilts
    the thigh to compensate, so theta2's baseline at x=0 shifts with z; see
    test_zero_pose_is_exact for the one point where it's exactly 0.) The
    hip_fe hardstop target (+90, backward) is derived from this monotonic
    relationship. z=-150 is an arbitrary depth comfortably inside the
    workspace -- not tied to L2/L3's specific values, unlike an earlier
    version of this test that hardcoded a near-full-extension z and broke
    when the leg's dimensions changed."""
    z = -150
    for leg in ALL_LEGS:
        y = outboard(leg) * L1
        back, mid, fwd = (ik.solve_leg_ik(x, y, z, leg)[1]
                          for x in (-40, 0, 40))
        assert back > mid > fwd, (
            f"leg {leg}: theta2 should increase as the foot goes BACKWARD, "
            f"got back={back:.1f} mid={mid:.1f} fwd={fwd:.1f}")


def test_hip_aa_wide_stance_is_positive_left_negative_right():
    """Wider stance (more outboard) -> theta1 POSITIVE for left legs,
    NEGATIVE for right legs.

    Both sides use the SAME +x axis; the signs differ only because outboard
    is +y on the left and -y on the right. That is what
    qbi_homing_procedure.hardstop_mirrors_between_sides encodes: the FL
    wide-stance hardstop is +30, the FR one is -30, and the magnitude is a
    single mechanical fact shared by both."""
    for leg in ALL_LEGS:
        wide = ik.solve_leg_ik(0, outboard(leg) * 85, -150, leg)[0]
        if outboard(leg) > 0:
            assert wide > 1.0, f"left leg {leg}: wide stance gave {wide:.2f}, want positive"
        else:
            assert wide < -1.0, f"right leg {leg}: wide stance gave {wide:.2f}, want negative"


def test_knee_always_negative():
    """theta3 is structurally <= 0 for every reachable pose (0 = straight,
    -180 = full fold). The leg is built knees-back, so the shin only ever
    folds FORWARD under the thigh, which is negative about +y. The knee
    hardstop target (-180) and the sign of the knee safe range are derived
    from this fact."""
    rng = random.Random(0)
    for _ in range(2000):
        leg = rng.choice(ALL_LEGS)
        x = rng.uniform(-80, 80)
        y = outboard(leg) * rng.uniform(30, 100)
        z = rng.uniform(-185, -60)
        theta3 = ik.solve_leg_ik(x, y, z, leg)[2]
        assert theta3 <= 1e-9, f"positive knee angle {theta3} at ({x:.0f},{y:.0f},{z:.0f})"


def test_left_right_mirror():
    """Mirroring y and switching side must flip theta1 and keep theta2/theta3.

    Still true in the right-handed frame, and for a sharper reason than
    before: theta1 is one rotation about one +x axis, so reflecting the
    target through the robot's centreline negates it exactly, while
    theta2/theta3 live in the fore/aft plane that the reflection leaves
    alone."""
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
    """IK(FK(angles)) == angles across random reachable poses, all four legs.

    Skips poses within 10% of the hip-link cylinder surface (yz_dist ~
    L1) -- solve_leg_ik's acos(L1/yz_dist) has an infinite derivative right
    at that boundary, so ordinary floating-point rounding gets amplified
    into a real (if physically meaningless) round-trip mismatch there. This
    used to be approximated by a flat "z > -20" cutoff, which was really
    just a proxy for staying away from this cylinder -- close enough for the
    old 80/106 geometry that it never got exercised, but not for every
    L1/L2/L3 combination (a random sample landed at yz_dist/L1 = 1.00003
    after re-measuring SHIN_MM, and failed). Checking the actual condition
    instead of a proxy for it makes this robust to any future geometry
    change."""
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
    """Degenerate/unreachable targets must return finite angles, not raise --
    including foot-at-hip (used to divide by zero) and inside-L1 targets."""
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


# Structural output bounds, including for garbage input. Each is a property
# of the formula, not of any particular target:
#   theta1  a difference of two atan2 results, explicitly folded back into
#           (-180, 180] by solve_leg_ik. WITHOUT that fold it can land near
#           +-360 for targets across the frame's wrap point -- and a 350deg
#           answer is the same POSE as -10deg, so nothing downstream looks
#           wrong, except that it sails straight through ServoDriver's
#           safe-range clamp and commands a joint most of a turn away.
#   theta2  phi_foot + phi_thigh. phi_foot is atan2(-x, -z_eff) with
#           -z_eff >= 0 always, so it is in [-90, 90]; phi_thigh is an acos,
#           so [0, 180]. Hence [-90, 270]. It only exceeds 180 for
#           degenerate targets projected onto the L1 cylinder with a tiny
#           reach d -- unreachable poses that the safe-range clamp catches.
#           (The pre-rewrite code had the mirror-image range, [-270, 90],
#           and clamped to the same physical limit.)
#   theta3  acos(...) - 180, so [-180, 0] by construction -- the knees-back
#           fact the whole calibration depends on.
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


def main():
    tests = [(name, fn) for name, fn in sorted(globals().items())
             if name.startswith("test_") and callable(fn)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"  PASS  {name}")
        except AssertionError as exc:
            failed += 1
            print(f"  FAIL  {name}: {exc}")
        except Exception as exc:
            # Not an assertion -- a broken import, a renamed constant, a
            # genuine crash. Caught per-test rather than allowed to abort
            # the run: an AttributeError in one test used to take the whole
            # suite down with it, silently skipping every test sorted after
            # it and reporting a total that looked almost fine.
            failed += 1
            print(f"  ERROR {name}: {type(exc).__name__}: {exc}")
    print(f"\n{len(tests) - failed}/{len(tests)} passed.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
