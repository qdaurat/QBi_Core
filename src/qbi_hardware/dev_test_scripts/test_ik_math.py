#!/usr/bin/env python3
"""Pure-math regression tests for ik_solver.py -- NO hardware, no serial
port; safe to run anywhere, anytime:

    python3 src/qbi_hardware/dev_test_scripts/test_ik_math.py

(or via pytest). Two layers:

1. SIGN FACTS -- the structural conventions everything else in this repo is
   calibrated against (see ik_solver.QBiKinematics's class docstring, and
   HARDSTOP_LOGICAL_DEG in QBi_homing_procedure_test_leg1.py). Every
   motor_dir flip-flop incident so far came from one of these silently
   flipping in someone's head; these asserts make each one loud instead.
2. ROUND-TRIP -- forward kinematics reconstructed independently from the
   leg geometry, composed with the IK over thousands of random reachable
   poses, must reproduce the input angles to numerical precision. This
   catches any actual algebra regression, not just sign regressions.
"""

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qbi_hardware"))
from ik_solver import QBiKinematics, L1, L2, L3  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

ik = QBiKinematics()

FL, FR = 0, 1  # leg indices: left legs 0/2, right legs 1/3


def forward_kinematics(t1_deg, t2_deg, t3_deg, leg_index):
    """Independent FK matching ik_solver's documented convention:
    +x forward, z up (negative below hip), theta2 tilts the thigh forward
    when positive, theta3 <= 0 folds the shin forward under the thigh,
    theta1 rolls the whole leg plane about the x axis."""
    is_right = leg_index in (1, 3)
    t1, t2, t3 = map(math.radians, (t1_deg, t2_deg, t3_deg))
    x = L2 * math.sin(t2) + L3 * math.sin(t2 - t3)
    z_eff = -(L2 * math.cos(t2) + L3 * math.cos(t2 - t3))
    y0 = L1 if is_right else -L1
    c, s = math.cos(t1), math.sin(t1)
    return x, y0 * c - z_eff * s, y0 * s + z_eff * c


def test_zero_pose_is_exact():
    """Fully straight leg (foot straight down at |y|=L1) must give
    [0, 0, 0] -- this anchors the entire homing procedure's zero pose.

    Tolerance is 1e-4deg, not exactly 0: at this EXACT pose cos_theta3
    lands exactly on -1, where acos's derivative is infinite, so any
    ordinary floating-point rounding in computing d gets amplified --
    genuine numerical ill-conditioning at this one singular point, not an
    IK correctness issue (1e-4deg is ~1000x below a single servo step).
    The magnitude of that amplification depends on L2/L3's specific
    values, which is exactly why this went from ~1e-12deg (with the old
    80/106 geometry) to ~1e-6deg after re-measuring SHIN_MM to 101.7 --
    still utterly negligible, but past a naively tight threshold."""
    for leg, y in ((FL, -L1), (FR, L1)):
        for angle in ik.solve_leg_ik(0, y, -(L2 + L3), leg):
            assert abs(angle) < 1e-4, f"zero pose not exact for leg {leg}"


def test_hip_fe_sign_forward_positive():
    """At fixed z, moving the foot forward (+x) strictly INCREASES theta2;
    moving it backward (-x) strictly decreases it. (theta2 isn't simply
    "positive for x>0" away from the exact zero pose -- a bent knee tilts
    the thigh to compensate, so theta2's baseline at x=0 shifts with z; see
    test_zero_pose_is_exact for the one point where it's exactly 0.) The
    hip_fe hardstop target (-90, backward) is derived from this monotonic
    relationship. z=-150 is an arbitrary depth comfortably inside the
    workspace -- not tied to L2/L3's specific values, unlike an earlier
    version of this test that hardcoded a near-full-extension z and broke
    when the leg's dimensions changed."""
    z = -150
    back, mid, fwd = (ik.solve_leg_ik(x, -42, z, FL)[1] for x in (-40, 0, 40))
    assert back < mid < fwd, f"theta2 should increase monotonically with x, got back={back:.1f} mid={mid:.1f} fwd={fwd:.1f}"


def test_hip_aa_sign_mirrors_between_sides():
    """Wider stance (more outboard) -> theta1 NEGATIVE for left legs but
    POSITIVE for right legs -- unlike theta2/theta3, hip_aa's sign is NOT
    normalized across sides. The FL hardstop target (-30, wide side) is a
    LEFT-leg fact; a right leg's wide-side hardstop is +30 in IK terms."""
    assert ik.solve_leg_ik(0, -85, -150, FL)[0] < -1.0
    assert ik.solve_leg_ik(0, 85, -150, FR)[0] > 1.0


def test_knee_always_negative():
    """theta3 is structurally <= 0 for every reachable pose (0 = straight,
    -180 = full fold). The knee hardstop target (-180) and the sign of the
    knee safe range are derived from this fact."""
    rng = random.Random(0)
    for _ in range(2000):
        x = rng.uniform(-80, 80)
        y = rng.uniform(-100, -30)
        z = rng.uniform(-185, -60)
        theta3 = ik.solve_leg_ik(x, y, z, FL)[2]
        assert theta3 <= 1e-9, f"positive knee angle {theta3} at ({x:.0f},{y:.0f},{z:.0f})"


def test_standing_pose_round_trips():
    """qbi_robot_parameters.STANDING_FOOT_XYZ, fed through the REAL IK, must
    reproduce STANDING_POSE_DEGS. That file derives both from
    SAFE_RANGE_DEG_BY_JOINT_TYPE + the leg geometry WITHOUT importing
    ik_solver.py (a real circular import otherwise -- ik_solver.py imports
    its geometry constants FROM qbi_robot_parameters.py), so its forward-
    kinematics formula is a deliberate, separate copy of this module's
    forward_kinematics(). This test is what keeps that copy honest -- unlike
    a fixed pinned-values test, it self-updates on any future geometry
    change instead of going stale (which is exactly what happened to the
    pinned values this test used to check, after THIGH_MM/SHIN_MM changed
    from 80/106 to 90/105)."""
    expected = list(params.STANDING_POSE_DEGS)
    actual = ik.solve_leg_ik(*params.STANDING_FOOT_XYZ, FL)
    err = max(abs(a - b) for a, b in zip(actual, expected))
    assert err < 1e-6, f"STANDING_FOOT_XYZ doesn't round-trip to STANDING_POSE_DEGS: {actual} vs {expected}"


def test_left_right_mirror():
    """Mirroring y and switching side must flip theta1 and keep theta2/theta3."""
    rng = random.Random(1)
    for _ in range(500):
        x = rng.uniform(-60, 60)
        y = rng.uniform(-100, -42)
        z = rng.uniform(-180, -70)
        left = ik.solve_leg_ik(x, y, z, FL)
        right = ik.solve_leg_ik(x, -y, z, FR)
        assert abs(left[0] + right[0]) < 1e-9
        assert abs(left[1] - right[1]) < 1e-9
        assert abs(left[2] - right[2]) < 1e-9


def test_fk_round_trip():
    """IK(FK(angles)) == angles across random reachable poses, both sides.

    Skips poses within 10% of the hip-link cylinder surface (yz_dist ~
    L1) -- solve_leg_ik's phi_2 = acos(L1/yz_dist) has an infinite
    derivative right at that boundary, so ordinary floating-point
    rounding gets amplified into a real (if physically meaningless)
    round-trip mismatch there. This used to be approximated by a flat
    "z > -20" cutoff, which was really just a proxy for staying away
    from this cylinder -- close enough for the old 80/106 geometry that
    it never got exercised, but not for every L1/L2/L3 combination (a
    random sample landed at yz_dist/L1 = 1.00003 after re-measuring
    SHIN_MM, and failed). Checking the actual condition instead of a
    proxy for it makes this robust to any future geometry change."""
    rng = random.Random(2)
    checked = 0
    for _ in range(5000):
        t1 = rng.uniform(-30, 30)
        t2 = rng.uniform(-85, 40)
        t3 = rng.uniform(-150, -5)
        leg = rng.choice((FL, FR))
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
        (0, -42, 0),      # on the L1 cylinder surface, d == 0
        (0, -5, -5),      # inside the L1 cylinder
        (0, -42, -500),   # far beyond full extension
        (300, -42, -50),  # far forward
    ]
    for target in nasty:
        for leg in (FL, FR):
            angles = ik.solve_leg_ik(*target, leg)
            assert all(math.isfinite(a) for a in angles), f"non-finite result for {target}"
    # Beyond full extension must resolve to a straight leg pointing at the target.
    assert abs(ik.solve_leg_ik(0, -42, -500, FL)[2]) < 1e-6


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
    print(f"\n{len(tests) - failed}/{len(tests)} passed.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
