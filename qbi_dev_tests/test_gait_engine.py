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
    WALK_DUTY, WALK_PHASES, _max_feet_airborne,
    gait_schedule, check_schedule, body_pose_targets, rotation_matrix,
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
            body_shift_y_mm=0.0, stance_x_offset_mm=0.0, strafe=0.0,
            pose=(0.0, 0.0, 0.0), march_in_place=True):
    """A GaitEngine whose smoothing has converged on the given command.

    Both corrections default to OFF here so the long-standing gait tests
    keep measuring the gait, not the corrections.

    march_in_place defaults ON, the opposite of params.MARCH_IN_PLACE, for
    the same reason: most tests here are about the STEP -- its height, its
    path, the joint angles it reaches -- and with the real default they
    would silently become tests of a robot standing still, passing without
    exercising anything. The idle behaviour has its own tests below."""
    # Pin the gait to "walk": these tests encode crawl invariants (one foot
    # up, three down), and they must keep testing that whatever params.GAIT
    # happens to be set to today.
    engine = GaitEngine(stand_height_mm=height,
                        body_shift_y_mm=body_shift_y_mm,
                        stance_x_offset_mm=stance_x_offset_mm,
                        march_in_place=march_in_place,
                        gait="walk")
    engine.set_stand(standing)
    engine.set_command(stride, turn, strafe)
    engine.set_body_pose(*pose)
    for _ in range(ticks):
        engine.update(dt=0.02)
    return engine


def shift_engine(frequency=1.0, **kwargs):
    """A GaitEngine whose sideways-shift timing is PINNED, not inherited.

    The amplitude the engine grants depends on how long the all-four-down
    gap lasts in SECONDS, which is (duty, frequency) -- both of which come
    from params. So a test that picks an acceleration limit expecting it to
    clamp is really picking it against today's WALK_DUTY and WALK_FREQ, and
    silently stops testing anything the moment either moves. Raising
    WALK_DUTY 0.80 -> 0.85 did exactly that: it doubled the gap, and a 5000
    limit that used to bite stopped biting.

    Pinning frequency here fixes the span, so these tests measure the
    clamping MECHANISM rather than the current tuning. The engine caches the
    fit at construction, so it has to be recomputed after the change."""
    engine = GaitEngine(gait="walk", **kwargs)
    engine.frequency = frequency
    engine._shift_amplitude, engine._shift_limited_by = \
        engine._fit_shift_amplitude()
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


def test_stationary_marches_in_place_when_asked():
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
    # Compare against the amplitude the engine SETTLED on, not the requested
    # 16mm: the comfort limits may legitimately have reduced it. What must
    # hold either way is that whatever lean is in use is FULLY established
    # before a foot leaves the ground.
    full = engine.body_shift_amplitude_mm
    assert full > 0.0, "no shift configured, nothing to test"
    for _ in range(int(math.ceil(1.0/(engine.frequency*0.02))) + 2):
        engine.update(dt=0.02)
        airborne = sum(1 for l in range(4)
                       if ((engine._phase_accum + engine.phases[l]) % 1.0)
                       >= engine.duty)
        if airborne:
            assert abs(engine.body_shift_mm) > full * 0.995, (
                f"only {abs(engine.body_shift_mm):.1f}mm of lean while a foot "
                f"was up, expected the full {full:.1f}mm")


def test_shift_amplitude_obeys_the_comfort_limits():
    """The whole swap must fit inside one all-down gap, so honouring a
    velocity/acceleration limit means shrinking the AMPLITUDE -- never
    taking longer, which would move the body under a raised foot."""
    loose = shift_engine(body_shift_y_mm=16.0, shift_max_vel_mm_s=1e9,
                         shift_max_acc_mm_s2=1e9)
    assert loose.body_shift_amplitude_mm == 16.0, "unlimited should not clamp"
    assert loose.body_shift_limited_by is None

    tight = shift_engine(body_shift_y_mm=16.0, shift_max_vel_mm_s=1e9,
                         shift_max_acc_mm_s2=5000.0)
    assert tight.body_shift_amplitude_mm < 16.0, "acc limit should have bitten"
    assert tight.body_shift_limited_by == "acc"
    _, peak_acc = tight.body_shift_peaks
    assert peak_acc <= 5000.0 + 1e-6, f"peak accel {peak_acc} exceeds the limit"

    slow = shift_engine(body_shift_y_mm=16.0, shift_max_vel_mm_s=100.0,
                        shift_max_acc_mm_s2=1e9)
    assert slow.body_shift_limited_by == "vel"
    peak_vel, _ = slow.body_shift_peaks
    assert peak_vel <= 100.0 + 1e-6, f"peak velocity {peak_vel} exceeds the limit"


def test_a_bigger_gap_buys_back_amplitude():
    """The documented way out of a clamp: give the move more time. Same
    limits, more gap -> more amplitude, up to what was asked for."""
    cramped = shift_engine(frequency=1.0, body_shift_y_mm=16.0,
                           shift_max_acc_mm_s2=5000.0)
    roomy = shift_engine(frequency=0.5, body_shift_y_mm=16.0,
                         shift_max_acc_mm_s2=5000.0)
    assert cramped.body_shift_limited_by == "acc", (
        "the cramped engine must actually be clamped, or this proves nothing")
    assert roomy.body_shift_amplitude_mm > cramped.body_shift_amplitude_mm, (
        f"halving the frequency should buy amplitude: "
        f"{cramped.body_shift_amplitude_mm:.2f} -> "
        f"{roomy.body_shift_amplitude_mm:.2f}")


def test_unknown_shift_profile_is_rejected_loudly():
    """A typo in BODY_SHIFT_PROFILE must fail at construction, not silently
    fall back to whichever ramp happened to be first."""
    try:
        GaitEngine(shift_profile="smoothtsep")
    except ValueError as exc:
        assert "smoothtsep" in str(exc)
    else:
        raise AssertionError("a bad profile name was accepted")


def test_trot_lifts_DIAGONAL_pairs_not_lateral_ones():
    """The point of a trot is that the two planted feet are diagonal. Lift a
    LATERAL pair instead and it is a pace, which rocks the robot side to
    side far worse -- and that is exactly what setting WALK_DUTY to 0.5 and
    leaving the crawl's quarter-cycle offsets alone produces."""
    phases, duty = gait_schedule("trot")
    all_down = 0
    n = 600
    for i in range(n):
        ph = i / n
        up = [l for l, off in enumerate(phases) if ((ph + off) % 1.0) >= duty]
        # duty > 0.5 adds an all-feet-down window after each pair lands
        # (TROT_DUTY 0.60: 40% in the air, 10% all down, twice a cycle)
        assert len(up) in (0, 2), f"trot should lift 0 or 2 feet, got {up} at {ph}"
        if not up:
            all_down += 1
            continue
        a, b = up
        assert (a in LEFT_LEGS) != (b in LEFT_LEGS), (
            f"{[LEG_NAMES[x] for x in up]} are on the SAME side -- that is a "
            f"pace, not a trot")
        assert (a in FRONT_LEGS) != (b in FRONT_LEGS), (
            f"{[LEG_NAMES[x] for x in up]} are the same end -- that is a bound")
    want = 2.0 * max(0.0, duty - 0.5)
    assert abs(all_down / n - want) < 0.01, (
        f"all four down {all_down / n:.3f} of the cycle, expected {want:.3f}")


def test_each_gait_meets_its_own_support_invariant():
    """A crawl must keep a TRIANGLE (3 feet); a trot only ever promises a
    LINE (2). Holding the crawl to the trot's number is how a pace slipped
    through unnoticed."""
    for name, want in params.GAIT_MIN_FEET_DOWN.items():
        phases, duty = gait_schedule(name)
        grounded = check_schedule(name, phases, duty)
        assert grounded >= want, f"{name} left {grounded} feet down"
    # and a crawl at a trot's duty must be REFUSED, not quietly accepted
    try:
        check_schedule("walk", WALK_PHASES, 0.5)
    except ValueError as exc:
        assert "requires 3" in str(exc), exc
    else:
        raise AssertionError("walk at duty 0.5 was accepted -- that is a pace")


def test_trot_does_not_lean_sideways():
    """A trot lifts one foot from EACH side at once, so there is no side to
    lean away from. Leaning either way would unload a foot already in the
    air."""
    engine = GaitEngine(body_shift_y_mm=16.0, gait="trot",
                        march_in_place=True)
    engine.set_stand(True)
    for _ in range(400):
        engine.update(dt=0.02)
    for _ in range(120):
        engine.update(dt=0.02)
        assert abs(engine.body_shift_mm) < 1e-9, (
            f"trot leaned {engine.body_shift_mm:.2f}mm sideways")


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
    # A fixed 55mm, not params.STANCE_X_OFFSET_MM: at 0 (feet under the hips,
    # 2026-12-11) there is nothing to fade and the budget below would be 0.
    offset = 55.0
    engine = GaitEngine(stance_x_offset_mm=offset, body_shift_y_mm=16.0,
                        march_in_place=True)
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
    # The fade is an exponential blend, so its FASTEST tick is its first,
    # and that one moves height_smoothing (5%) of the total. A step would
    # move 100%. Budgeting twice the expected 5% catches a step with a wide
    # margin while still tracking the offset's size -- which matters,
    # because this threshold used to be a flat 2.0mm chosen when the offset
    # was 18mm, and at the current 55mm a perfectly healthy fade moves
    # 2.75mm on its first tick and tripped it.
    budget = 0.10 * abs(offset)
    assert biggest < budget, (
        f"foot jumped {biggest:.2f}mm in one tick during stand-up, over a "
        f"{budget:.2f}mm budget ({abs(offset):.0f}mm offset) -- the offset "
        f"is being switched on rather than faded in")
    assert abs(engine.stance_offset_now - offset) < 0.1, (
        f"offset settled at {engine.stance_offset_now:.2f}, "
        f"expected {offset:.2f}")


def test_foot_rises_straight_up_when_standing_still():
    """Sticks centred, the foot must go up and down the z axis from where
    it stands -- not sweep fore/aft. Any x motion here would be the robot
    scuffing its feet in place."""
    engine = settled(stride=0.0, turn=0.0, ticks=1200,
                     stance_x_offset_mm=params.STANCE_X_OFFSET_MM,
                     body_shift_y_mm=16.0)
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
    """The offset is a position in the IK's hip frame: +55 means the foot
    lands 55mm forward of the hip_aa axis, full stop -- not an adjustment
    relative to some other "standing" reference pose.

    Runs at the LIVE params.STANCE_X_OFFSET_MM rather than a fixture value,
    so it also proves the offset the robot actually walks with is reachable.
    It used to pin -18 while the robot ran at +55, which meant it went on
    passing without ever exercising the real stance.

    The round-trip below is the real content: it re-derives the foot's x
    from the solved joint angles using an FK written out longhand, so a
    frame or sign change anywhere between the gait engine and the IK shows
    up here as a wrong distance rather than as a robot that leans.
    """
    ik = QBiKinematics()
    offset = params.STANCE_X_OFFSET_MM
    engine = settled(stride=0.0, turn=0.0, ticks=1200,
                     stance_x_offset_mm=offset)
    x, y, z = engine.update(dt=0.02)[FL]
    assert abs(x - offset) < 1e-6, f"commanded x was {x}, expected {offset}"

    # Round-trip it through the IK and back out with forward kinematics.
    # Both links hang straight down at zero and swing BACKWARD (-x) as their
    # angle goes positive, and the knee is relative to the thigh -- so the
    # shin's absolute angle is t2 + t3, and the whole thing is negated
    # relative to the pre-REP-103 form of this formula.
    t1, t2, t3 = (math.radians(a) for a in ik.solve_leg_ik(x, y, z, FL))
    fk_x = params.HIP_FE_X_OFFSET_MM[FL] - (params.THIGH_MM * math.sin(t2)
                                            + params.SHIN_MM * math.sin(t2 + t3))
    assert abs(fk_x - offset) < 1e-6, (
        f"IK/FK round-trip put the foot at {fk_x:.3f}mm, not {offset}mm -- "
        f"the frame is not what the offset assumes")


def test_the_foot_does_not_jerk_at_liftoff_or_touchdown():
    """The swing must enter and leave at the STANCE's own rate.

    A foot that changes speed instantly is asking for infinite acceleration,
    and the servos are acceleration-limited -- so what actually happens is
    the joint lags, the commanded straight foot path bows, and a planted
    foot gets yanked sideways at the worst moment in the cycle. The gait
    used to do exactly that twice per step: travel ran at -1/duty planted
    and +1/(1-duty) airborne, and the lift's half-sine left the ground at
    full vertical speed.

    Measured in per-cycle units, sampled either side of each transition.
    The tolerance is loose because the sampling is finite-difference; a
    genuine step would show up as a jump of several whole units."""
    engine = GaitEngine(gait="walk")
    engine.set_stand(True)
    duty = engine.duty

    def stroke(cycle):
        engine._phase_accum = cycle % 1.0
        engine.phases = (0.0, 0.0, 0.0, 0.0)
        return engine._stroke(FL)

    def velocity(cycle, h=1e-6):
        before, after = stroke(cycle - h), stroke(cycle + h)
        return ((after[0] - before[0]) / (2 * h),
                (after[1] - before[1]) / (2 * h))

    eps = 1e-4
    for name, cycle in (("liftoff", duty), ("touchdown", 1.0)):
        planted = velocity(cycle - eps if name == "liftoff" else eps)
        airborne = velocity(cycle - eps if name == "touchdown" else cycle + eps)
        assert abs(planted[0] - airborne[0]) < 0.2, (
            f"foot travel speed jumps at {name}: {planted[0]:+.3f} planted "
            f"vs {airborne[0]:+.3f} airborne (per cycle)")
        assert abs(planted[1] - airborne[1]) < 0.2, (
            f"foot VERTICAL speed jumps at {name}: {planted[1]:+.3f} vs "
            f"{airborne[1]:+.3f} -- the arc must leave and meet the ground "
            f"at rest")

    # ...and the swing still does its job: same endpoints, same peak height.
    assert abs(stroke(duty + eps)[0] + 0.5) < 1e-3, "swing must start at -0.5"
    assert abs(stroke(1.0 - eps)[0] - 0.5) < 1e-3, "swing must end at +0.5"
    assert abs(stroke(duty + eps)[1]) < 1e-3, "foot must lift FROM the ground"
    assert abs(stroke(1.0 - eps)[1]) < 1e-3, "foot must land ON the ground"
    peak = max(stroke(duty + (1.0 - duty) * i / 500.0)[1] for i in range(501))
    assert abs(peak - 1.0) < 1e-3, f"swing arc peaks at {peak:.4f}, not 1.0"


def test_swing_order_is_the_one_dogs_use():
    """FL -> RR -> FR -> RL. Also the order that lets a single sideways
    sway serve all four lifts: the sides come out L,R,R,L, so the body
    changes sides only twice per cycle."""
    order = sorted(range(4),
                   key=lambda leg: (WALK_DUTY - WALK_PHASES[leg]) % 1.0)
    assert [LEG_NAMES[l] for l in order] == ["FL", "RR", "FR", "RL"]


# -- idling ----------------------------------------------------------------
#
# Marching in place was a tuning aid: a repeatable foot lift to watch while
# the sync/acceleration/velocity work was going on. It is off by default now,
# so a standing robot with nothing commanded should be STILL -- and going
# still has to be a fade, because a foot can be in the air at the moment the
# stick is released.

def test_idle_legs_stay_on_the_ground_by_default():
    """The default: standing with nothing commanded is standing, not
    stepping."""
    engine = settled(stride=0.0, turn=0.0, march_in_place=False)
    for _ in range(240):
        targets = engine.update(dt=0.02)
        # Read the ground plane back each tick, not once: the height blend
        # converges geometrically and is still creeping by fractions of a
        # micron. What is being asserted is that the foot is ON it, not that
        # the body has finished settling.
        ground = -engine.body_height_mm
        for leg, (x, y, z) in enumerate(targets):
            assert z == ground, (
                f"{LEG_NAMES[leg]} lifted {z - ground:.6f}mm while idle")
    assert engine.march_amount == 0.0


def test_params_default_is_not_to_march():
    """The engine's own default has to be the off one, or every caller that
    does not pass the flag -- both vision behaviors included -- keeps
    stepping on the spot."""
    assert params.MARCH_IN_PLACE is False
    assert GaitEngine(gait="walk").march_in_place is False


def test_a_command_starts_the_legs_and_releasing_it_stops_them():
    """The whole feature, both directions."""
    engine = settled(stride=0.0, march_in_place=False)
    ground = -engine.body_height_mm

    engine.set_command(1.0, 0.0)
    lifted = False
    for _ in range(240):
        for x, y, z in engine.update(dt=0.02):
            lifted = lifted or z > ground + 1.0
    assert lifted, "commanding a stride did not start the legs"
    assert engine.march_amount == 1.0

    engine.set_command(0.0, 0.0)
    for _ in range(240):
        engine.update(dt=0.02)
    assert engine.march_amount == 0.0
    for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
        assert z == -engine.body_height_mm, (
            f"{LEG_NAMES[leg]} still off the ground after the stick centred")


def test_turning_and_strafing_also_count_as_moving():
    """"Asked to move" is not just stride. Either of the other two alone has
    to wake the legs, or the robot would try to turn with its feet planted."""
    for label, command in (("turn", (0.0, 1.0, 0.0)),
                           ("strafe", (0.0, 0.0, 1.0))):
        engine = settled(march_in_place=False)
        engine.set_command(*command)
        for _ in range(240):
            engine.update(dt=0.02)
        assert engine.march_amount == 1.0, f"{label} alone did not start the legs"


def test_stopping_sets_a_raised_foot_down_rather_than_dropping_it():
    """THE reason this is a fade and not a switch. Centre the stick at the
    worst possible moment -- a foot at the top of its arc -- and the step
    height must come off over many ticks, not one."""
    engine = settled(stride=1.0, march_in_place=False)

    # Advance to the instant a foot is highest.
    while True:
        targets = engine.update(dt=0.02)
        highest = max(z for _x, _y, z in targets) + engine.body_height_mm
        if highest > 0.9 * engine.max_step_height_mm:
            break

    engine.set_command(0.0, 0.0)
    prev = engine.update(dt=0.02)
    worst = 0.0
    for _ in range(240):
        now = engine.update(dt=0.02)
        worst = max(worst, max(abs(a[2] - b[2]) for a, b in zip(prev, now)))
        prev = now
    assert worst < POSE_STEP_BUDGET_MM, (
        f"a foot dropped {worst:.2f}mm in one tick when the stick centred")
    for leg, (x, y, z) in enumerate(prev):
        assert z == -engine.body_height_mm, (
            f"{LEG_NAMES[leg]} never came down")


def test_an_idle_robot_does_not_sway_sideways():
    """The lean exists to unload a LIFTING foot. With no foot lifting there
    is nothing to lean for, and rocking a stationary robot side to side is
    motion nobody asked for -- worse, it is motion that looks like a fault."""
    engine = settled(stride=0.0, body_shift_y_mm=16.0, march_in_place=False)
    for _ in range(240):
        engine.update(dt=0.02)
        assert abs(engine.body_shift_mm) < 1e-9, (
            f"idle robot leaned {engine.body_shift_mm:.3f}mm")


def test_sitting_never_marches_even_when_asked():
    """march_in_place is about the IDLE STANDING pose. A sitting robot is
    crouched with its feet parked, and cycling them there is nonsense."""
    engine = settled(standing=False, ticks=600, march_in_place=True)
    ground = -engine.body_height_mm
    for _ in range(120):
        for x, y, z in engine.update(dt=0.02):
            assert abs(z - ground) < 1e-6, f"foot lifted while sitting: z={z}"


# -- turning ----------------------------------------------------------------
#
# Turning used to be pure skid steer: a fore/aft differential, left legs
# longer and right legs shorter, with no lateral component at all. That is
# ~50deg off the tangent at every foot on this robot, and the part it left
# out is the BIGGER half -- the ground absorbed it as scrub. These pin the
# replacement down.

def turning(turn=1.0, stride=0.0, **kw):
    return settled(stride=stride, turn=turn,
                   stance_x_offset_mm=params.STANCE_X_OFFSET_MM, **kw)


def radii(engine):
    """Each foot's (rx, ry) from the turn centre, in the body frame."""
    footprint = engine.nominal_footprint()
    cx = sum(x for x, _y in footprint) / 4.0
    cy = sum(y for _x, y in footprint) / 4.0
    return [(x - cx, y - cy) for x, y in footprint]


def implied_yaw_deg(engine, leg, rx, ry):
    """Body yaw this leg's stance stroke would produce, degrees.

    The foot displaces by MINUS the stride vector over a stance. For a rigid
    body rotating by theta the foot moves (ry, -rx)*theta, so theta falls out
    of the cross product with the radius.
    """
    vx, vy = engine.stride_vector_for_leg(leg)
    return math.degrees(-(vx * ry - vy * rx) / (rx * rx + ry * ry))


def test_turn_strokes_are_consistent_with_one_rigid_rotation():
    """THE test. Four feet on the ground can only be describing one body
    motion; if they each imply a different yaw they are fighting, and the
    ground settles the argument by letting them skid.

    Skid steer fails this badly -- its front and rear legs imply yaws of
    opposite sign, because the lateral half of the rotation is missing.
    """
    engine = turning(turn=1.0)
    yaws = [implied_yaw_deg(engine, leg, rx, ry)
            for leg, (rx, ry) in enumerate(radii(engine))]
    assert max(yaws) - min(yaws) < 1e-9, (
        f"the four legs imply different yaws {[f'{y:.2f}' for y in yaws]} -- "
        f"they are fighting each other and the feet will scrub")


def test_turn_stroke_is_tangential_to_one_circle():
    """Perpendicular to its own radius, and the same length on every leg."""
    engine = turning(turn=1.0)
    lengths = []
    for leg, (rx, ry) in enumerate(radii(engine)):
        vx, vy = engine.stride_vector_for_leg(leg)
        radial = (vx * rx + vy * ry) / math.hypot(rx, ry)
        assert abs(radial) < 1e-9, (
            f"{LEG_NAMES[leg]} stroke has a {radial:.3f}mm RADIAL component "
            f"-- it is reaching in or out, not going round")
        lengths.append(math.hypot(vx, vy))
    assert max(lengths) - min(lengths) < 1e-9, (
        f"unequal stroke lengths {[f'{v:.2f}' for v in lengths]} -- the feet "
        f"are not on one circle")


def test_turn_stroke_angle_matches_the_geometry():
    """atan2(L/2, W/2 + stance_width), mirrored by DIAGONAL pair. This is
    the "fixed angle per leg" the pattern is usually described as, and it is
    the same thing as the tangent because the radius is fixed."""
    engine = turning()
    want = math.degrees(math.atan2(params.BODY_LENGTH_MM / 2,
                                   params.BODY_WIDTH_MM / 2
                                   + params.STANCE_WIDTH_MM))
    angles = engine.turn_stroke_angles_deg
    assert abs(abs(angles[FL]) - want) < 1e-6, (angles, want)
    for leg in range(4):
        assert abs(abs(angles[leg]) - want) < 1e-6, angles
    # FL/RR share a sign, FR/RL the other -- the fan around the turn centre.
    assert angles[FL] * angles[RR] > 0, angles
    assert angles[FR] * angles[RL] > 0, angles
    assert angles[FL] * angles[FR] < 0, angles


def test_the_stroke_angle_tracks_the_body_getting_wider():
    """It is DERIVED, not a constant, which matters because the chassis is
    being widened. A hardcoded angle would quietly start scrubbing again."""
    narrow = GaitEngine(gait="walk", stance_width_mm=20.0)
    wide = GaitEngine(gait="walk", stance_width_mm=80.0)
    assert abs(wide.turn_stroke_angles_deg[FL]) \
        < abs(narrow.turn_stroke_angles_deg[FL]), (
        "a wider stance must swing the stroke angle toward fore/aft")


def test_a_full_stick_turn_yaws_by_max_turn_deg():
    """The command means what it says now that it is in degrees."""
    engine = turning(turn=1.0)
    assert abs(abs(engine.turn_deg) - params.MAX_TURN_DEG) < 1e-6, engine.turn_deg
    rx, ry = radii(engine)[FL]
    assert abs(abs(implied_yaw_deg(engine, FL, rx, ry))
               - params.MAX_TURN_DEG) < 1e-6


def test_positive_turn_is_still_a_right_turn():
    """set_command's turn stayed +1 = RIGHT through the rewrite. Both vision
    behaviors steer through it, so an inversion here would send the robot
    away from whoever it is following."""
    engine = turning(turn=1.0)
    rx, ry = radii(engine)[FL]
    # Negative yaw about +z is clockwise seen from above, which is right.
    assert implied_yaw_deg(engine, FL, rx, ry) < 0, "turn +1 stopped meaning right"

    # And the fore/aft half kept the sign the old differential had: a right
    # turn lengthens the LEFT legs' stride.
    assert engine.stride_vector_for_leg(FL)[0] > 0
    assert engine.stride_vector_for_leg(FR)[0] < 0


def test_turning_commands_real_lateral_travel():
    """The regression this whole change exists for. Skid steer commanded a
    y component of exactly zero; the tangent needs MORE lateral than
    fore/aft at this robot's proportions."""
    engine = turning(turn=1.0)
    for leg in range(4):
        vx, vy = engine.stride_vector_for_leg(leg)
        assert abs(vy) > 1.0, (
            f"{LEG_NAMES[leg]} got {vy:.3f}mm of lateral travel -- that is "
            f"skid steer, the feet have to scrub to make up the rest")
        # The stroke runs along the tangent, whose angle the body sets (49.7
        # deg at BODY_WIDTH 73, 44.9 at the measured 100.2) -- far from skid
        # steer's 0, and lateral is never a small remainder.
        got = math.degrees(math.atan2(abs(vy), abs(vx)))
        want = abs(engine.turn_stroke_angles_deg[leg])
        assert abs(got - want) < 0.5 and got > 30.0, (
            f"{LEG_NAMES[leg]}: stroke {got:.1f}deg from fore/aft, the tangent "
            f"at these body proportions is {want:.1f}deg")


def test_turn_and_stride_superpose_into_a_curve():
    """Walking and turning at once is a curved path, and it needs no special
    case -- the two are added as vectors."""
    walk = settled(stride=1.0, stance_x_offset_mm=params.STANCE_X_OFFSET_MM)
    spin = turning(turn=1.0)
    both = turning(turn=1.0, stride=1.0)
    for leg in range(4):
        wx, wy = walk.stride_vector_for_leg(leg)
        sx, sy = spin.stride_vector_for_leg(leg)
        bx, by = both.stride_vector_for_leg(leg)
        assert abs(bx - (wx + sx)) < 1e-9 and abs(by - (wy + sy)) < 1e-9, (
            f"{LEG_NAMES[leg]} does not superpose: {(bx, by)} != "
            f"{(wx + sx, wy + sy)}")


def test_turn_zero_leaves_straight_walking_untouched():
    """Nothing about the turn rewrite may leak into walking in a line."""
    engine = settled(stride=1.0, turn=0.0)
    for leg in range(4):
        vx, vy = engine.stride_vector_for_leg(leg)
        assert vx == engine.stride_mm, (leg, vx)
        assert vy == 0.0, f"{LEG_NAMES[leg]} got {vy} of lateral drift"


def test_the_turn_centre_sits_on_the_centre_of_mass():
    """Spinning in place should spin about the robot's middle, not some
    corner of it. That holds because STANCE_X_OFFSET_MM tracks
    COM_OFFSET_MM -- if someone decouples them, this catches it."""
    engine = turning()
    footprint = engine.nominal_footprint()
    cx = sum(x for x, _y in footprint) / 4.0
    assert abs(cx - params.COM_OFFSET_MM[0]) < 1e-9, (
        f"turn centre is at x={cx:.1f} but the CoM is at "
        f"{params.COM_OFFSET_MM[0]:.1f} -- the robot will spin off-centre")


def test_a_pinned_stroke_angle_overrides_the_geometry():
    """params.TURN_STROKE_ANGLE_DEG is the hand-tuning escape hatch. It must
    change the angle without inverting any leg -- the fan direction is not
    negotiable."""
    derived = GaitEngine(gait="walk")
    pinned = GaitEngine(gait="walk", turn_stroke_angle_deg=30.0)
    for leg in range(4):
        assert abs(abs(pinned.turn_stroke_angles_deg[leg]) - 30.0) < 1e-6
        assert (pinned.turn_stroke_angles_deg[leg]
                * derived.turn_stroke_angles_deg[leg]) > 0, (
            f"pinning the angle flipped {LEG_NAMES[leg]}")


# -- strafing --------------------------------------------------------------
#
# Sideways walking is the SAME stroke as forward walking, scaled onto y
# instead of x: _stroke() decides timing, the caller decides direction. These
# pin the direction half, which is where the signs can go wrong.

def test_strafe_defaults_to_off_and_changes_nothing():
    """The regression guard for the _foot_xz -> _stroke refactor: with no
    strafe commanded, every foot must trace exactly the path it did before
    sideways travel existed."""
    # turn=0 deliberately: a turn now commands lateral travel of its own
    # (that is the point of the tangential stroke), so leaving it in would
    # make this measure the turn instead of the strafe.
    engine = settled(stride=1.0, turn=0.0,
                     stance_x_offset_mm=params.STANCE_X_OFFSET_MM)
    base_y = [params.STANCE_WIDTH_MM if leg in LEFT_LEGS
              else -params.STANCE_WIDTH_MM for leg in range(4)]
    assert engine.strafe_mm == 0.0
    for _ in range(120):
        for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
            assert abs(y - base_y[leg]) < 1e-12, (
                f"{LEG_NAMES[leg]} y drifted to {y} with no strafe commanded")


def test_strafing_left_slides_the_planted_feet_right():
    """THE sign test, and it reads backwards on purpose. strafe is +1 for
    LEFT (this module's +y-is-left frame), and for the BODY to travel left
    the planted foot must travel RIGHT relative to its own hip. Get this
    backwards and the robot walks away from the stick."""
    engine = settled(strafe=1.0, height=140.0)
    for _ in range(240):
        targets = engine.update(dt=0.02)
        for leg in range(4):
            grounded = ((engine._phase_accum + engine.phases[leg]) % 1.0) < engine.duty
            if not grounded:
                continue
            # Sample the stance twice, a tick apart, and check the direction.
            y_before = targets[leg][1]
            y_after = engine.update(dt=0.02)[leg][1]
            still_down = ((engine._phase_accum + engine.phases[leg]) % 1.0) < engine.duty
            if still_down:
                assert y_after <= y_before + 1e-9, (
                    f"{LEG_NAMES[leg]} planted foot moved LEFT ({y_before:.3f}"
                    f" -> {y_after:.3f}) while strafing left")
            return


def test_strafe_travel_is_the_commanded_length():
    """Full stick must sweep exactly MAX_STRAFE_MM of y, no more."""
    engine = settled(strafe=1.0, height=140.0)
    lo, hi = float("inf"), float("-inf")
    for _ in range(int(math.ceil(1.0 / (engine.frequency * 0.02))) + 2):
        y = engine.update(dt=0.02)[FL][1]
        lo, hi = min(lo, y), max(hi, y)
    assert abs((hi - lo) - params.MAX_STRAFE_MM) < 0.5, (
        f"swept {hi - lo:.2f}mm of y, expected {params.MAX_STRAFE_MM}")


def test_strafe_does_not_change_the_fore_aft_stride():
    """The two axes are independent: strafing must not steal from, or add
    to, how far the robot walks forward."""
    def span(engine):
        lo, hi = float("inf"), float("-inf")
        for _ in range(int(math.ceil(1.0 / (engine.frequency * 0.02))) + 2):
            x = engine.update(dt=0.02)[FL][0]
            lo, hi = min(lo, x), max(hi, x)
        return hi - lo
    straight = span(settled(stride=1.0))
    diagonal = span(settled(stride=1.0, strafe=1.0))
    assert abs(straight - diagonal) < 1e-9, (
        f"stride span changed when strafing: {straight:.3f} vs {diagonal:.3f}")


def test_strafe_moves_the_body_not_the_stance_width():
    """All four feet get the SAME y travel at any instant they are in the
    same phase -- a per-leg sign would splay the stance instead of walking
    sideways. Checked on the diagonal pairs a trot moves together."""
    engine = GaitEngine(gait="trot", march_in_place=True)
    engine.set_stand(True)
    engine.set_command(0.0, 0.0, 1.0)
    for _ in range(400):
        engine.update(dt=0.02)
    for _ in range(120):
        targets = engine.update(dt=0.02)
        # FL and RR share a phase, as do FR and RL.
        for a, b in ((FL, RR), (FR, RL)):
            ya = targets[a][1] - (params.STANCE_WIDTH_MM if a in LEFT_LEGS
                                  else -params.STANCE_WIDTH_MM)
            yb = targets[b][1] - (params.STANCE_WIDTH_MM if b in LEFT_LEGS
                                  else -params.STANCE_WIDTH_MM)
            assert abs(ya - yb) < 1e-9, (
                f"{LEG_NAMES[a]} and {LEG_NAMES[b]} are in phase but got "
                f"different y travel ({ya:.3f} vs {yb:.3f})")


# -- body pose (the static gestures) ---------------------------------------

def test_zero_pose_is_the_identity():
    """Nothing commanded, nothing moved -- to the last bit, so the no-gesture
    path is provably the same code it always was."""
    targets = [(0.0, 42.0, -140.0), (0.0, -42.0, -140.0),
               (5.0, 42.0, -140.0), (5.0, -42.0, -140.0)]
    for before, after in zip(targets, body_pose_targets(targets, 0, 0, 0)):
        for b, a in zip(before, after):
            assert abs(a - b) < 1e-12, f"{before} -> {after}"


def test_rotation_matrix_signs_follow_the_right_hand_rule():
    """The convention the whole gesture layer rests on: +roll lifts the LEFT
    side, +pitch drops the NOSE, +yaw turns LEFT."""
    def rotate(m, v):
        return tuple(sum(m[r][c] * v[c] for c in range(3)) for r in range(3))

    left = (0.0, 1.0, 0.0)
    assert rotate(rotation_matrix(20, 0, 0), left)[2] > 0, (
        "+roll must lift the LEFT side (+y goes up)")
    nose = (1.0, 0.0, 0.0)
    assert rotate(rotation_matrix(0, 20, 0), nose)[2] < 0, (
        "+pitch must drop the NOSE (+x goes down)")
    assert rotate(rotation_matrix(0, 0, 20), nose)[1] > 0, (
        "+yaw must turn LEFT (+x swings toward +y)")


def test_pitching_nose_down_shortens_the_front_legs():
    """The chassis rotates, the feet do not. Nose down means the front hips
    descend toward their planted feet, so the front legs must reach LESS far
    and the rear legs more."""
    flat = [(0.0, 42.0, -140.0), (0.0, -42.0, -140.0),
            (0.0, 42.0, -140.0), (0.0, -42.0, -140.0)]
    posed = body_pose_targets(flat, 0.0, 12.0, 0.0)
    for leg in FRONT_LEGS:
        assert posed[leg][2] > flat[leg][2], (
            f"{LEG_NAMES[leg]} (front) reached DOWN under a nose-down pitch")
    for leg in (RL, RR):
        assert posed[leg][2] < flat[leg][2], (
            f"{LEG_NAMES[leg]} (rear) reached UP under a nose-down pitch")


def test_rolling_left_shortens_the_left_legs():
    """Tilt left = the left side drops = negative roll, and the left legs
    fold up while the right ones extend."""
    flat = [(0.0, 42.0, -140.0), (0.0, -42.0, -140.0),
            (0.0, 42.0, -140.0), (0.0, -42.0, -140.0)]
    posed = body_pose_targets(flat, -12.0, 0.0, 0.0)
    for leg in range(4):
        if leg in LEFT_LEGS:
            assert posed[leg][2] > flat[leg][2], (
                f"{LEG_NAMES[leg]} (left) did not fold up under a left roll")
        else:
            assert posed[leg][2] < flat[leg][2], (
                f"{LEG_NAMES[leg]} (right) did not extend under a left roll")


def test_yaw_keeps_every_foot_at_the_same_height():
    """Rotating about the vertical cannot change how far down a foot is.
    A z that moves here means the matrix is being applied, not transposed."""
    flat = [(0.0, 42.0, -140.0), (0.0, -42.0, -140.0),
            (0.0, 42.0, -140.0), (0.0, -42.0, -140.0)]
    for leg, (x, y, z) in enumerate(body_pose_targets(flat, 0, 0, 15.0)):
        assert abs(z - (-140.0)) < 1e-9, f"{LEG_NAMES[leg]} z moved to {z}"


def test_pose_is_a_rotation_of_the_frame_not_of_the_points():
    """p' = R^T*f - h, and using R instead tilts the robot the wrong way.

    Checked independently of the implementation: after posing, the feet must
    be back at their ORIGINAL body-frame positions once the body's own
    rotation is undone. That is the definition of "the feet stayed planted",
    and it only holds for the transpose."""
    flat = [(3.0, 42.0, -140.0), (-2.0, -42.0, -141.0),
            (1.0, 44.0, -139.0), (0.0, -40.0, -140.0)]
    roll, pitch, yaw = -7.0, 9.0, 11.0
    m = rotation_matrix(roll, pitch, yaw)
    posed = body_pose_targets(flat, roll, pitch, yaw)
    for leg, (p, h) in enumerate(zip(posed, params.HIP_ORIGINS_MM)):
        # Foot in the rotated body frame -> back out to the world.
        f = tuple(p[i] + h[i] for i in range(3))
        world = tuple(sum(m[r][c] * f[c] for c in range(3)) for r in range(3))
        want = tuple(flat[leg][i] + h[i] for i in range(3))
        for a, b in zip(world, want):
            assert abs(a - b) < 1e-9, (
                f"{LEG_NAMES[leg]} foot slid from {want} to {world} -- the "
                f"pose is rotating the points, not the frame")


# How far the pose alone may move a foot in one 50Hz tick. Sized against
# what this robot's own gait already does: the swing arc peaks at 6.2mm per
# tick (309mm/s) at a 20mm step height. A pose transition is held to less
# than that because it moves all four PLANTED feet at once, against the
# ground, rather than one foot through the air.
POSE_STEP_BUDGET_MM = 5.0


def _worst_pose_step(engine, control, change, ticks=400):
    """Largest one-tick foot motion ATTRIBUTABLE TO THE POSE, in mm.

    Runs `engine` against a `control` kept in lockstep on the same schedule
    with no pose, and measures how fast the DIFFERENCE between them changes.
    Watching the posed engine's feet directly does not work: the legs march
    the whole time, and at 20mm of step arc over a 200ms swing that alone
    moves a foot 6mm in a tick, which swamps the thing under test.

    `change` is the callable that makes the transition, and it is invoked
    only AFTER one baseline tick has been recorded. It has to be, or an
    instant transition lands entirely on the first tick with nothing to
    compare it against and scores a perfect zero -- which is exactly how
    this helper first "proved" that smoothing was unnecessary.
    """
    def separation():
        return [tuple(a - b for a, b in zip(p, f))
                for p, f in zip(engine.update(dt=0.02), control.update(dt=0.02))]

    prev = separation()
    change()
    worst = 0.0
    for _ in range(ticks):
        delta = separation()
        worst = max(worst, max(abs(a - b)
                               for d0, d1 in zip(prev, delta)
                               for a, b in zip(d0, d1)))
        prev = delta
    return worst


def test_pose_fades_in_with_the_stand_up_and_is_zero_while_sitting():
    """Same rule as the other corrections: a sitting robot is crouched with
    its feet parked under the hips, and tilting it there is motion nobody
    asked for."""
    engine = GaitEngine(gait="walk", march_in_place=True)
    control = GaitEngine(gait="walk", march_in_place=True)
    engine.set_body_pose(1.0, 1.0, 1.0)
    for _ in range(200):
        engine.update(dt=0.02)
        control.update(dt=0.02)
    assert engine.body_pose_deg == (0.0, 0.0, 0.0), "posed while sitting"

    def stand():
        engine.set_stand(True)
        control.set_stand(True)

    worst = _worst_pose_step(engine, control, stand)
    assert worst < POSE_STEP_BUDGET_MM, (
        f"pose moved a foot {worst:.2f}mm in one tick while standing up")
    roll, pitch, yaw = engine.body_pose_deg
    assert abs(roll - params.MAX_BODY_ROLL_DEG) < 0.1, roll
    assert abs(pitch - params.MAX_BODY_PITCH_DEG) < 0.1, pitch
    assert abs(yaw - params.MAX_BODY_YAW_DEG) < 0.1, yaw


def test_releasing_the_pose_returns_to_level_without_a_lurch():
    """Letting go of L2 commands "level" in a SINGLE tick. Unsmoothed, that
    is the whole gesture unwound at once, at unlimited servo speed -- which
    is why the pose gets its own blend rather than being applied raw."""
    engine = settled(pose=(1.0, 1.0, 1.0), height=140.0, ticks=600)
    control = settled(height=140.0, ticks=600)
    worst = _worst_pose_step(engine, control,
                             lambda: engine.set_body_pose(0.0, 0.0, 0.0))
    assert worst < POSE_STEP_BUDGET_MM, (
        f"pose moved a foot {worst:.2f}mm in one tick returning to level")
    assert max(abs(a) for a in engine.body_pose_deg) < 0.1, engine.body_pose_deg


def test_an_unsmoothed_pose_release_would_be_a_lurch():
    """The control experiment for the test above: with the blend switched
    off, letting go of a gesture really does snap the feet metres-per-second
    fast. Without this, that assertion could pass because the pose is doing
    nothing at all."""
    engine = settled(pose=(1.0, 1.0, 1.0), height=140.0, ticks=600)
    control = settled(height=140.0, ticks=600)
    engine.pose_smoothing = 1.0                  # no blend: apply instantly
    worst = _worst_pose_step(engine, control,
                             lambda: engine.set_body_pose(0.0, 0.0, 0.0),
                             ticks=5)
    assert worst > 10.0, (
        f"an instant release only moved a foot {worst:.2f}mm -- either the "
        f"pose is not reaching the feet, or the limits are now so small the "
        f"smoothing is not buying anything")


def test_full_pose_stays_in_safe_range():
    """Every corner of the gesture envelope, at the heights the robot
    actually stands at, with the stance setback that is really in use.

    These limits are what stands between "the robot bows" and hip_aa being
    driven into its hardstop, and unlike the walking sweep below there is no
    stride to hide behind: a pose holds its extreme indefinitely.
    """
    from qbi_hardware.servo_driver import safe_range_deg

    ik = QBiKinematics()
    failures = []
    for roll in (-1.0, 0.0, 1.0):
        for pitch in (-1.0, 0.0, 1.0):
            for yaw in (-1.0, 0.0, 1.0):
                for height in (120.0, 140.0, 150.0):
                    engine = settled(
                        height=height, ticks=600, pose=(roll, pitch, yaw),
                        stance_x_offset_mm=params.STANCE_X_OFFSET_MM)
                    for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
                        for j, angle in enumerate(ik.solve_leg_ik(x, y, z, leg)):
                            idx = leg * 3 + j
                            lo, hi = safe_range_deg(idx)
                            if not (lo - 1e-9 <= angle <= hi + 1e-9):
                                failures.append(
                                    f"h={height:.0f} rpy=({roll:+.0f},"
                                    f"{pitch:+.0f},{yaw:+.0f}) "
                                    f"{params.JOINT_NAMES[idx]}={angle:.2f} "
                                    f"outside {lo}..{hi}")
    assert not failures, (f"{len(failures)} out-of-range poses, first 5:\n  "
                          + "\n  ".join(failures[:5]))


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
            for strafe in (-1.0, 0.0, 1.0):
                # The real stand height, not a fixed 175: at 175 (above the
                # 170 stand, 2026-12-11) stride-back + turn + strafe all at
                # full dip RR hip_fe to -2.5. Walking never runs above stand.
                for height in (120.0, 150.0, params.STAND_HEIGHT_MM):
                    engine = settled(stride=stride, turn=turn, strafe=strafe,
                                     height=height)
                    for _ in range(120):
                        for leg, (x, y, z) in enumerate(engine.update(dt=0.02)):
                            for j, a in enumerate(ik.solve_leg_ik(x, y, z, leg)):
                                idx = leg * 3 + j
                                lo, hi = safe_range_deg(idx)
                                if not (lo - 1e-9 <= a <= hi + 1e-9):
                                    failures.append(
                                        f"h={height:.0f} stride={stride} "
                                        f"turn={turn} strafe={strafe} "
                                        f"{params.JOINT_NAMES[idx]}="
                                        f"{a:.2f} outside {lo}..{hi}")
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
