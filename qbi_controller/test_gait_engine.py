#!/usr/bin/env python3
"""Gait engine checks. No hardware, no camera -- pure math.

    python3 qbi_controller/test_gait_engine.py

Follows the same self-contained style as
qbi_hardware/dev_test_scripts/test_ik_math.py: plain asserts, run directly,
prints a pass/fail summary. The important one is
test_all_gaits_stay_in_safe_range -- it is what stands between a gait tweak
and 12 servos being driven into their hardstops.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_controller.gait_engine import (  # noqa: E402
    GaitEngine, GAITS, FL, FR, RL, RR, LEFT_LEGS,
)
from qbi_hardware.ik_solver import QBiKinematics  # noqa: E402
from qbi_hardware import qbi_robot_parameters as params  # noqa: E402


def settled(gait="trot", stride=0.0, turn=0.0, height=150.0, standing=True,
            ticks=400):
    """A GaitEngine whose smoothing has converged on the given command."""
    engine = GaitEngine(gait=gait, stand_height_mm=height)
    engine.set_stand(standing)
    engine.set_command(stride, turn)
    for _ in range(ticks):
        engine.update(dt=0.02)
    return engine


def test_sitting_parks_feet_under_hips():
    engine = settled(standing=False, ticks=600)
    for x, y, z in engine.update(dt=0.02):
        assert abs(x) < 1e-9, f"sitting foot should not be offset, got x={x}"
    assert abs(engine.body_height_mm - engine.sit_height) < 1.0


def test_standing_reaches_commanded_height():
    engine = settled(height=150.0)
    assert abs(engine.body_height_mm - 150.0) < 1.0, engine.body_height_mm
    for x, y, z in engine.update(dt=0.02):
        assert abs(z + 150.0) < 1.0, f"foot z {z} should sit at -150"


def test_left_and_right_y_signs_mirror():
    """y must be negative outboard for left legs, positive for right --
    the sign convention ik_solver.solve_leg_ik documents."""
    for leg, (x, y, z) in enumerate(settled().update(dt=0.02)):
        if leg in LEFT_LEGS:
            assert y < 0, f"left leg {leg} has y={y}, expected negative"
        else:
            assert y > 0, f"right leg {leg} has y={y}, expected positive"


def test_stationary_keeps_all_feet_grounded():
    """Sticks centered means stand still, not march in place."""
    engine = settled(stride=0.0, turn=0.0)
    ground = -engine.body_height_mm
    for _ in range(120):
        for x, y, z in engine.update(dt=0.02):
            assert abs(z - ground) < 1e-6, f"foot lifted while idle: z={z}"


def test_trot_moves_diagonal_pairs_together():
    """FL+RR share a phase, FR+RL share the opposite one."""
    engine = settled(gait="trot", stride=1.0)
    saw_split = False
    for _ in range(120):
        feet = engine.update(dt=0.02)
        z = [f[2] for f in feet]
        assert abs(z[FL] - z[RR]) < 1e-6, "FL and RR should move together"
        assert abs(z[FR] - z[RL]) < 1e-6, "FR and RL should move together"
        if abs(z[FL] - z[FR]) > 1.0:
            saw_split = True
    assert saw_split, "diagonal pairs never separated -- is the gait running?"


def test_walk_keeps_three_feet_down():
    """A 0.75-duty walk should never have more than one foot in the air."""
    engine = settled(gait="walk", stride=1.0)
    ground = -engine.body_height_mm
    for _ in range(200):
        lifted = sum(1 for x, y, z in engine.update(dt=0.02) if z > ground + 0.5)
        assert lifted <= 1, f"{lifted} feet airborne during a walk"


def test_spin_in_place_drives_sides_opposite():
    """Stride 0 + full turn = pivot: equal stride magnitude, opposite signs."""
    engine = settled(stride=0.0, turn=1.0)
    left = engine.stride_for_leg(FL)
    right = engine.stride_for_leg(FR)
    assert left > 0 > right, (
        f"pivoting should push left legs forward and right legs back, "
        f"got left={left:.1f} right={right:.1f}")
    assert abs(abs(left) - abs(right)) < 1e-6, (
        "a pure pivot should be symmetric in magnitude")


def test_turning_while_walking_lengthens_outer_stride():
    """Forward + turn: the outside legs must take the longer stride."""
    engine = settled(stride=1.0, turn=0.5)
    left = engine.stride_for_leg(FL)
    right = engine.stride_for_leg(FR)
    assert left > right, (
        f"turning right while walking should lengthen the left stride "
        f"(left {left:.1f}mm vs right {right:.1f}mm)")
    assert right > 0, "a gentle turn should not reverse the inside legs"
    # Both sides of the body must agree with each other.
    assert abs(engine.stride_for_leg(FL) - engine.stride_for_leg(RL)) < 1e-9
    assert abs(engine.stride_for_leg(FR) - engine.stride_for_leg(RR)) < 1e-9


def test_straight_line_strides_are_symmetric():
    engine = settled(stride=1.0, turn=0.0)
    left_span, right_span = _stride_spans(engine)
    assert abs(left_span - right_span) < 1e-6, (
        f"no turn commanded but strides differ: {left_span} vs {right_span}")
    assert abs(engine.stride_for_leg(FL) - engine.stride_for_leg(FR)) < 1e-9


def _stride_spans(engine):
    """Peak-to-peak x travel for the left and right legs over one cycle."""
    lo = [float("inf")] * 4
    hi = [float("-inf")] * 4
    for _ in range(200):
        for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
            lo[leg] = min(lo[leg], x)
            hi[leg] = max(hi[leg], x)
    spans = [hi[i] - lo[i] for i in range(4)]
    return spans[FL], spans[FR]


def test_reverse_mirrors_forward():
    fwd = _stride_spans(settled(stride=1.0))
    rev = _stride_spans(settled(stride=-1.0))
    assert abs(fwd[0] - rev[0]) < 1e-6, "reverse should mirror forward travel"


def test_commands_are_clamped_to_unit_range():
    """Absurd inputs must not become absurd strides."""
    wild = settled(stride=50.0, turn=-50.0)
    sane = settled(stride=1.0, turn=-1.0)
    assert abs(wild.stride_mm - sane.stride_mm) < 1e-6
    assert abs(wild.turn_mm - sane.turn_mm) < 1e-6


def test_unknown_gait_is_rejected_not_applied():
    engine = GaitEngine()
    assert engine.set_gait("moonwalk") is False
    assert engine.gait_name == "trot", "a bad name must not change the gait"


def test_phase_advances_with_dt_not_wall_clock():
    """Two engines fed identical dt must stay in lockstep regardless of how
    long the test itself takes to run."""
    a, b = settled(stride=1.0), settled(stride=1.0)
    for _ in range(50):
        fa = a.update(dt=0.02)
        fb = b.update(dt=0.02)
        for (xa, _, za), (xb, _, zb) in zip(fa, fb):
            assert abs(xa - xb) < 1e-12 and abs(za - zb) < 1e-12


def test_all_gaits_stay_in_safe_range():
    """The safety net: no gait/speed/height combination may command a joint
    outside qbi_robot_parameters.SAFE_RANGE_DEG_BY_JOINT_TYPE.

    ServoDriver clamps too, but a clamp firing mid-stride is a silent gait
    corruption -- better to catch it here.
    """
    ik = QBiKinematics()
    failures = []
    for gait in GAITS:
        for stride in (-1.0, -0.5, 0.0, 0.5, 1.0):
            for turn in (-1.0, 0.0, 1.0):
                for height in (120.0, 150.0, 175.0):
                    engine = settled(gait=gait, stride=stride, turn=turn,
                                     height=height)
                    for _ in range(120):
                        for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
                            for j, angle in enumerate(ik.solve_leg_ik(x, y, z, leg)):
                                idx = leg * 3 + j
                                lo, hi = params.safe_range_deg(idx)
                                if not (lo - 1e-9 <= angle <= hi + 1e-9):
                                    failures.append(
                                        f"{gait} h={height:.0f} stride={stride} "
                                        f"turn={turn} {params.JOINT_NAMES[idx]}="
                                        f"{angle:.2f} outside {lo}..{hi}")
    assert not failures, (f"{len(failures)} out-of-range commands, first 5:\n  "
                          + "\n  ".join(failures[:5]))


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    passed = 0
    for test in tests:
        try:
            test()
        except AssertionError as exc:
            print(f"  FAIL  {test.__name__}\n        {exc}")
        except Exception as exc:  # noqa: BLE001 - report, don't hide
            print(f"  ERROR {test.__name__}\n        {type(exc).__name__}: {exc}")
        else:
            print(f"  PASS  {test.__name__}")
            passed += 1
    print(f"\n{passed}/{len(tests)} passed.")
    return 0 if passed == len(tests) else 1


if __name__ == "__main__":
    sys.exit(main())
