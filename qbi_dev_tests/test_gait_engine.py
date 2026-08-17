#!/usr/bin/env python3
"""Gait engine checks. No hardware, no camera -- pure math.

    python3 qbi_dev_tests/test_gait_engine.py

Follows the same self-contained style as
qbi_dev_tests/test_ik_math.py: plain asserts, run directly,
prints a pass/fail summary. The important one is
test_all_commands_stay_in_safe_range -- it is what stands between a gait
tweak and 12 servos being driven into their hardstops.
"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_hardware.gait_engine import (  # noqa: E402
    GaitEngine, FL, FR, RL, RR, LEFT_LEGS, FRONT_LEGS, LEG_NAMES,
    MIN_FEET_ON_GROUND, WALK_DUTY, WALK_PHASES, _max_feet_airborne,
)
from qbi_hardware.ik_solver import QBiKinematics  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

# NOTE: safe_range_deg is deliberately NOT imported here. It lives in
# qbi_hardware.servo_driver (qbi_robot_parameters is data only), and that
# module imports pyserial. Nothing in this suite needs a serial port, so the
# one test that wants the lookup imports it locally -- the same lazy-import
# pattern qbi_controller_teleop uses for every hardware dependency, and what
# keeps this file runnable on a machine that has never had pyserial
# installed.


def settled(stride=0.0, turn=0.0, height=150.0, standing=True, ticks=400,
            body_shift_y_mm=0.0, stance_x_offset_mm=0.0):
    """A GaitEngine whose smoothing has converged on the given command.

    Both corrections default to OFF here so the long-standing gait tests
    keep measuring the gait, not the corrections."""
    engine = GaitEngine(stand_height_mm=height,
                        body_shift_y_mm=body_shift_y_mm,
                        stance_x_offset_mm=stance_x_offset_mm)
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
    """The ground plane sits at -150, and every foot touches exactly that at
    the bottom of its cycle -- legs march continuously now, so a single
    sampled tick can catch a foot mid-lift; the FLOOR of its travel is what
    has to land on the commanded height, not every instant."""
    engine = settled(height=150.0)
    assert abs(engine.body_height_mm - 150.0) < 1.0, engine.body_height_mm
    lowest = [0.0] * 4
    for _ in range(120):
        for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
            lowest[leg] = min(lowest[leg], z)
    for leg, z in enumerate(lowest):
        assert abs(z + 150.0) < 1.0, f"leg {leg} never reached ground at -150 (got {z})"


def test_feet_plant_outboard_in_a_left_positive_frame():
    """y is +LEFT for every leg (the REP-103 frame ik_solver documents), so
    feet planted outboard means POSITIVE y on FL/RL and NEGATIVE on FR/RR.

    This is the assertion that catches the frame being mirrored back: under
    the old outboard-means-negative convention every sign here was inverted,
    and feeding those targets to the current IK splays the legs into the
    hip_aa clamp rather than standing on them."""
    for leg, (x, y, z) in enumerate(settled().update(dt=0.02)):
        if leg in LEFT_LEGS:
            assert y > 0, f"left leg {leg} has y={y}, expected positive (outboard is +y on the left)"
        else:
            assert y < 0, f"right leg {leg} has y={y}, expected negative (outboard is -y on the right)"


def test_stationary_marches_in_place():
    """Sticks centered means march in place -- legs still cycle up and down,
    just with no forward/backward travel. There's no separate ramp from
    marching to walking: this is what pushing the stick then adds stride
    on top of."""
    engine = settled(stride=0.0, turn=0.0)
    ground = -engine.body_height_mm
    saw_lift = False
    for _ in range(120):
        for x, y, z in engine.update(dt=0.02):
            assert abs(x) < 1e-6, f"foot moved forward/back while idle: x={x}"
            if z > ground + 1.0:
                saw_lift = True
    assert saw_lift, "legs never lifted while idle -- not marching in place"


def test_sitting_does_not_march():
    """The marching motion only starts once standing -- sitting still parks
    every foot flat, which is what set_stand(False) is for."""
    engine = settled(standing=False, stride=0.0, turn=0.0, ticks=600)
    ground = -engine.body_height_mm
    for _ in range(120):
        for x, y, z in engine.update(dt=0.02):
            assert abs(z - ground) < 1e-6, f"foot lifted while sitting: z={z}"


# -- stance setback + lateral body shift (CoM corrections) -----------------
#
# Two separate mechanisms, both TRANSLATIONS of where feet plant, which move
# the body over the footprint 1:1:
#   stance_x_offset_mm  constant, fore/aft. Centres the support polygon on
#                       the CoM so all four legs get equal margin.
#   body_shift_y_mm     phased, sideways. Leans away from the lifting foot,
#                       which is what buys a margin at all -- a CoM sitting
#                       at the polygon centre is exactly ON every support
#                       triangle's boundary.

def test_defaults_are_off_in_tests():
    """settled() disables both corrections, so the older gait tests around
    them keep measuring the gait itself."""
    engine = settled(stride=0.0, turn=0.0)
    assert engine.stance_x_offset_mm == 0.0
    assert engine.body_shift_y_mm == 0.0
    for _ in range(60):
        for x, y, z in engine.update(dt=0.02):
            assert x == 0.0, f"unexpected fore/aft offset {x}"


def test_stance_setback_moves_every_foot_back_equally():
    """A constant offset on all four feet -- it moves where the stride
    oscillates around without changing its size."""
    engine = settled(stride=0.0, turn=0.0, stance_x_offset_mm=-15.0)
    for _ in range(120):
        for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
            # The height blend converges geometrically, so the faded-in
            # offset approaches its target without ever exactly reaching it.
            assert abs(x - (-15.0)) < 1e-4, (
                f"{LEG_NAMES[leg]} planted at x={x:.6f}, expected -15.0")


def test_stance_setback_does_not_change_stride_length():
    """Setback must not steal from how far the robot actually walks."""
    def span(engine):
        lo, hi = float("inf"), float("-inf")
        for _ in range(int(math.ceil(1.0/(engine.frequency*0.02))) + 2):
            x = engine.update(dt=0.02)[FL][0]
            lo, hi = min(lo, x), max(hi, x)
        return hi - lo
    plain = span(settled(stride=1.0, stance_x_offset_mm=0.0))
    moved = span(settled(stride=1.0, stance_x_offset_mm=-15.0))
    assert abs(plain - moved) < 1e-6, (
        f"stride span changed under setback: {plain:.2f} vs {moved:.2f}")


def test_body_leans_away_from_the_lifting_foot():
    """THE sign test. Lean the wrong way and every lift is made worse
    instead of better, which is not obvious from watching the robot."""
    engine = settled(stride=0.0, turn=0.0, body_shift_y_mm=16.0)
    seen = {}
    for _ in range(int(math.ceil(1.0/(engine.frequency*0.02))) + 2):
        engine.update(dt=0.02)
        airborne = [l for l in range(4)
                    if ((engine._phase_accum + engine.phases[l]) % 1.0)
                    >= engine.duty]
        if len(airborne) == 1:
            seen.setdefault(airborne[0], []).append(engine.body_shift_mm)
    assert set(seen) == {FL, FR, RL, RR}, f"only saw {sorted(seen)} lift"
    for leg, shifts in seen.items():
        mid = shifts[len(shifts)//2]
        if leg in LEFT_LEGS:
            assert mid < 0, (f"{LEG_NAMES[leg]} (left) lifted but the body "
                             f"leaned {mid:+.1f}mm -- should be negative/right")
        else:
            assert mid > 0, (f"{LEG_NAMES[leg]} (right) lifted but the body "
                             f"leaned {mid:+.1f}mm -- should be positive/left")


def test_body_shift_moves_the_body_not_the_feet():
    """The same y offset on every leg is what translates the body. Applying
    it with a per-leg sign would splay the feet instead and move nothing."""
    engine = settled(stride=0.0, turn=0.0, body_shift_y_mm=16.0)
    plain = settled(stride=0.0, turn=0.0, body_shift_y_mm=0.0)
    for _ in range(120):
        shifted = engine.update(dt=0.02)
        base = plain.update(dt=0.02)
        deltas = [s[1] - b[1] for s, b in zip(shifted, base)]
        assert max(deltas) - min(deltas) < 1e-9, (
            f"legs got different y offsets {deltas} -- that splays the "
            f"stance rather than moving the body")


def test_body_only_changes_sides_with_all_four_feet_down():
    """The lean has to be finished before the next foot leaves, and moving
    it while a foot is already up is the lurch this exists to prevent."""
    engine = settled(stride=0.0, turn=0.0, body_shift_y_mm=16.0)
    prev = None
    for _ in range(int(math.ceil(2.0/(engine.frequency*0.02)))):
        engine.update(dt=0.02)
        now = engine.body_shift_mm
        airborne = sum(1 for l in range(4)
                       if ((engine._phase_accum + engine.phases[l]) % 1.0)
                       >= engine.duty)
        if prev is not None and airborne > 0:
            # Tolerance is one tick's worth of the ramp's tail, not zero.
            # The ramp genuinely finishes inside the gap, but the control
            # tick grid does not land on its end: at 0.5Hz the last sample
            # before lift-off catches it ~94% done, so a percent of the move
            # spills onto the lift tick. What matters is that the body is
            # not making MEANINGFUL motion under a raised foot.
            budget = 0.05 * engine.body_shift_y_mm
            assert abs(now - prev) < budget, (
                f"body moved {abs(now-prev):.3f}mm while {airborne} foot was "
                f"airborne (budget {budget:.3f}mm) -- it should do its "
                f"shifting during the all-down gaps")
        prev = now


def test_body_shift_reaches_full_value_during_every_swing():
    """A sinusoid fitted to this schedule only delivers ~15% of its
    amplitude at the start of a swing. The trapezoid holds full value for
    the whole time a foot is up, which is the point."""
    engine = settled(stride=0.0, turn=0.0, body_shift_y_mm=16.0)
    for _ in range(int(math.ceil(1.0/(engine.frequency*0.02))) + 2):
        engine.update(dt=0.02)
        airborne = sum(1 for l in range(4)
                       if ((engine._phase_accum + engine.phases[l]) % 1.0)
                       >= engine.duty)
        if airborne:
            assert abs(engine.body_shift_mm) > 15.9, (
                f"only {abs(engine.body_shift_mm):.1f}mm of lean while a foot "
                f"was up, expected the full 16mm")


def test_body_shift_is_zero_when_disabled_and_while_sitting():
    engine = settled(stride=0.0, turn=0.0, body_shift_y_mm=0.0)
    for _ in range(60):
        engine.update(dt=0.02)
        assert engine.body_shift_mm == 0.0

    sitting = settled(standing=False, ticks=600, body_shift_y_mm=16.0,
                      stance_x_offset_mm=-15.0)
    for _ in range(60):
        for x, y, z in sitting.update(dt=0.02):
            assert x == 0.0, "setback leaked into the sitting pose"
        assert sitting.body_shift_mm == 0.0, "lean leaked into sitting"


def test_corrections_fade_in_with_the_stand_up():
    """Both corrections must arrive as the robot RISES, not the instant
    set_stand flips.

    Applying the fore/aft offset as a step yanked every foot 15mm backward
    in one 20ms tick while the robot was still fully crouched -- a visible
    backward kick before it had risen at all, and at unlimited servo speed
    a real lurch rather than a cosmetic one.
    """
    engine = GaitEngine(stance_x_offset_mm=-18.0, body_shift_y_mm=16.0)
    engine.set_command(0.0, 0.0)
    for _ in range(200):
        engine.update(dt=0.02)          # settle sitting
    assert engine.stance_offset_now == 0.0, "offset applied while sitting"

    prev = engine.update(dt=0.02)[FL][0]
    engine.set_stand(True)
    biggest = 0.0
    for _ in range(400):
        x = engine.update(dt=0.02)[FL][0]
        biggest = max(biggest, abs(x - prev))
        prev = x
    assert biggest < 2.0, (
        f"foot jumped {biggest:.2f}mm in one tick during stand-up -- the "
        f"offset is being switched on rather than faded in")
    assert abs(engine.stance_offset_now - (-18.0)) < 0.1, (
        f"offset settled at {engine.stance_offset_now:.2f}, expected -18")


def test_foot_rises_straight_up_when_standing_still():
    """Sticks centred, the foot must go up and down the z axis from where
    it stands -- not sweep fore/aft. Any x motion here would be the robot
    scuffing its feet in place."""
    engine = settled(stride=0.0, turn=0.0, ticks=1200,
                     stance_x_offset_mm=-18.0, body_shift_y_mm=16.0)
    xs, lifted = set(), False
    ground = -engine.body_height_mm
    for _ in range(int(math.ceil(1.0 / (engine.frequency * 0.02))) + 2):
        for x, y, z in engine.update(dt=0.02):
            xs.add(round(x, 6))
            if z > ground + 1.0:
                lifted = True
    assert lifted, "no foot ever left the ground"
    assert len(xs) == 1, (
        f"feet moved fore/aft while marching in place: {sorted(xs)}")


def test_stance_offset_is_absolute_not_relative_to_a_bench_pose():
    """The offset is a position in the IK's hip frame: -18 means the foot
    lands 18mm behind the hip_aa axis, full stop -- not an adjustment
    relative to some other "standing" reference pose.

    The round-trip below is the real content: it re-derives the foot's x
    from the solved joint angles using an FK written out longhand, so a
    frame or sign change anywhere between the gait engine and the IK shows
    up here as a wrong distance rather than as a robot that leans.
    """
    ik = QBiKinematics()
    engine = settled(stride=0.0, turn=0.0, ticks=1200,
                     stance_x_offset_mm=-18.0)
    x, y, z = engine.update(dt=0.02)[FL]
    assert abs(x - (-18.0)) < 1e-6, f"commanded x was {x}, expected -18"

    # Round-trip it through the IK and back out with forward kinematics.
    # Both links hang straight down at zero and swing BACKWARD (-x) as their
    # angle goes positive, and the knee is relative to the thigh -- so the
    # shin's absolute angle is t2 + t3, and the whole thing is negated
    # relative to the pre-REP-103 form of this formula.
    t1, t2, t3 = (math.radians(a) for a in ik.solve_leg_ik(x, y, z, FL))
    fk_x = -(params.THIGH_MM * math.sin(t2)
             + params.SHIN_MM * math.sin(t2 + t3))
    assert abs(fk_x - (-18.0)) < 1e-6, (
        f"IK/FK round-trip put the foot at {fk_x:.3f}mm, not -18mm -- the "
        f"frame is not what the offset assumes")


def test_swing_order_is_the_one_dogs_use():
    """FL -> RR -> FR -> RL. Also the order that lets a single sideways
    sway serve all four lifts: the sides come out L,R,R,L, so the body
    changes sides only twice per cycle."""
    order = sorted(range(4),
                   key=lambda leg: (WALK_DUTY - WALK_PHASES[leg]) % 1.0)
    assert [LEG_NAMES[l] for l in order] == ["FL", "RR", "FR", "RL"]


def test_all_commands_stay_in_safe_range():
    """The safety net: no speed/turn/height combination may command a joint
    outside qbi_robot_parameters.SAFE_RANGE_DEG_BY_JOINT_TYPE.

    ServoDriver clamps too, but a clamp firing mid-stride is a silent gait
    corruption -- better to catch it here.

    Imported locally (see the note at the top of this file): the clamp bound
    lives next to the driver that applies it, and that module pulls in
    pyserial, which nothing else in this suite needs.
    """
    from qbi_hardware.servo_driver import safe_range_deg

    ik = QBiKinematics()
    failures = []
    for stride in (-1.0, -0.5, 0.0, 0.5, 1.0):
        for turn in (-1.0, 0.0, 1.0):
            for height in (120.0, 150.0, 175.0):
                engine = settled(stride=stride, turn=turn, height=height)
                for _ in range(120):
                    for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
                        for j, angle in enumerate(ik.solve_leg_ik(x, y, z, leg)):
                            idx = leg * 3 + j
                            lo, hi = safe_range_deg(idx)
                            if not (lo - 1e-9 <= angle <= hi + 1e-9):
                                failures.append(
                                    f"h={height:.0f} stride={stride} "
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
