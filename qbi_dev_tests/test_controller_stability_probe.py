#!/usr/bin/env python3
"""Lift one foot at a time and measure how far the robot tips.

    python3 qbi_dev_tests/test_controller_stability_probe.py             # dry run
    python3 qbi_dev_tests/test_controller_stability_probe.py --hardware

This answers "is my robot statically stable, and if not, which way is it
falling" with numbers instead of impressions. It runs no gait -- the robot
stands still, raises ONE foot a few millimetres, holds, and the IMU reports
how much the body pitched and rolled while that foot was up. Then it puts
it back and does the next leg.

WHAT THE RESULT MEANS

A statically stable robot barely moves: the three remaining feet form a
triangle, the centre of mass sits inside it, nothing happens. Tipping means
the CoM is OUTSIDE that triangle, and the DIRECTION tells you where the CoM
actually is:

    front legs tip, rear legs steady  ->  CoM is FORWARD of centre
    rear legs tip, front legs steady  ->  CoM is BEHIND centre
    left legs tip, right legs steady  ->  CoM is to the LEFT
    all four tip about equally        ->  CoM is near centre; this is the
                                          marginal case (see below)

That last case is not a defect you can design away. For ANY rectangular
stance the binding edge of each three-foot triangle is a body diagonal, and
both diagonals cross at the body centre -- so a perfectly centred CoM sits
exactly ON the boundary of all four triangles, with zero margin. Making the
robot longer or wider does not change this: scaling a rectangle does not
move where its diagonals intersect. The fix is to shift the body toward the
supporting feet before each lift, not to resize the chassis.

MEASURE THE CoM DIRECTLY TOO

This probe infers the CoM from how the robot falls. Confirm it independently
with two kitchen scales, which takes two minutes and needs no code:

    1. Whole robot on one scale                        -> total weight W = 1725.1g
    2. Front feet on the scale, rear feet on a block
       of the SAME height, robot level                 -> front weight Wf = 830g
    3. CoM distance ahead of the rear feet = (Wf / W) * 170mm

Subtract 85mm to get the offset from body centre. Repeat rotated 90 degrees
for the left/right offset. If that disagrees with what this probe implies,
trust the scales and re-check the IMU mounting offsets.
"""

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_hardware.ik_solver import QBiKinematics  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

from qbi_robot_parameters import LEG_NAMES, LEFT_LEGS, FRONT_LEGS  # noqa: E402

# Joint-space step cap while moving between poses. Servos run unlimited, so
# a large commanded jump executes at full speed -- same reasoning as
# qbi_controller_teleop.MAX_RAMP_STEP_DEG.
MAX_STEP_DEG = 1.5
STEP_PERIOD_S = 0.02


def foot_targets(height_mm, stance_width_mm, lifted_leg=None, lift_mm=0.0,
                 stance_x_offset_mm=0.0, body_shift_y_mm=0.0, toward=None):
    """Static stance, optionally with one foot raised. Hip-frame (x, y, z).

    Mirrors GaitEngine exactly, so a pair of values validated here transfers
    straight to qbi_controller_teleop:

      stance_x_offset_mm  where every foot plants fore/aft (+forward). The
                          gait default is negative, putting the feet behind
                          the hips so the support polygon centres on the CoM.
      body_shift_y_mm     how far the body leans sideways. `toward` picks
                          the direction: +1 = body LEFT, -1 = body RIGHT.
                          The gait leans AWAY from the lifting foot, so pass
                          the opposite of the lifted leg's own side.

    The SAME y offset goes on every leg -- that is what TRANSLATES the body
    instead of splaying the feet. y is +LEFT for every leg (the REP-103
    frame ik_solver documents), so outboard is +y on FL/RL and -y on FR/RR,
    and the shift SUBTRACTS: these are foot positions in the hip frame, so
    moving the body left leaves each foot further to its hip's right.
    """
    shift = 0.0 if toward is None else body_shift_y_mm * toward
    targets = []
    for leg in range(4):
        y = stance_width_mm if leg in LEFT_LEGS else -stance_width_mm
        z = -height_mm + (lift_mm if leg == lifted_leg else 0.0)
        targets.append((stance_x_offset_mm, y - shift, z))
    return targets


def joint_angles(ik, targets):
    angles = []
    for leg, (x, y, z) in enumerate(targets):
        angles.extend(ik.solve_leg_ik(x, y, z, leg))
    return angles


def glide_to(driver, start, goal, verbose=False):
    """Walk the servos from `start` to `goal` in steps no bigger than
    MAX_STEP_DEG. Returns the pose actually commanded last."""
    biggest = max(abs(g - s) for s, g in zip(start, goal))
    steps = max(1, math.ceil(biggest / MAX_STEP_DEG))
    for i in range(1, steps + 1):
        blend = i / steps
        pose = [s + (g - s) * blend for s, g in zip(start, goal)]
        if driver is not None:
            driver.command(pose)
        time.sleep(STEP_PERIOD_S)
    return list(goal)


def tilt_change(sample, base):
    """How far the body has rotated since `base`, in degrees.

    Deliberately a CHANGE, not absolute tilt from vertical. The IMU board is
    not mounted square to the chassis (qbi_hardware.imu.qbi_imu_view --level records the
    offsets, and until that is done the absolute angles are meaningless), but
    a constant mounting offset cancels out of a difference. So this probe
    stays valid on an unlevelled IMU -- it only ever asks "did the body move
    while that foot was up", which is exactly the question.

    Roll and pitch are combined rather than reported separately because a
    body leaning 10deg diagonally is one 10deg event, not two 7deg ones.
    """
    d_roll = sample.roll - base.roll
    d_pitch = sample.pitch - base.pitch
    return math.hypot(d_roll, d_pitch)


def probe_leg(driver, imu, ik, leg, pose, args):
    """Raise one foot, hold, and watch what the body does."""
    # Lean AWAY from the foot being lifted -- LEFT legs get a rightward
    # lean and vice versa, which is exactly what the gait does at this
    # point in the cycle.
    toward = -1.0 if leg in LEFT_LEGS else +1.0
    common = dict(stance_x_offset_mm=args.stance_x_offset_mm,
                  body_shift_y_mm=args.body_shift_y_mm, toward=toward)
    stance = foot_targets(args.height, args.stance_width, **common)
    raised = foot_targets(args.height, args.stance_width, leg, args.lift,
                          **common)

    base = imu.sample() if imu else None
    pose = glide_to(driver, pose, joint_angles(ik, raised))

    # Track the SIGNED deviation with the largest magnitude, not the largest
    # signed value -- the direction is the whole diagnostic, so a -6deg
    # pitch must not be reported as smaller than a +1deg one.
    peak_tilt, peak_roll, peak_pitch = 0.0, 0.0, 0.0
    deadline = time.monotonic() + args.hold
    while time.monotonic() < deadline:
        if imu and base is not None:
            s = imu.sample()
            peak_tilt = max(peak_tilt, tilt_change(s, base))
            d_roll = s.roll - base.roll
            d_pitch = s.pitch - base.pitch
            if abs(d_roll) > abs(peak_roll):
                peak_roll = d_roll
            if abs(d_pitch) > abs(peak_pitch):
                peak_pitch = d_pitch
        time.sleep(0.02)

    pose = glide_to(driver, pose, joint_angles(ik, stance))
    time.sleep(args.settle)
    return pose, peak_tilt, peak_roll, peak_pitch


def predicted_margin(lifted_leg, com_x, com_y, stance_width_mm):
    """Where theory says the CoM sits relative to the support triangle."""
    hl, hw = params.BODY_LENGTH_MM / 2.0, params.BODY_WIDTH_MM / 2.0
    out = hw + stance_width_mm
    feet = {0: (+hl, +out), 1: (+hl, -out), 2: (-hl, +out), 3: (-hl, -out)}
    pts = [feet[l] for l in range(4) if l != lifted_leg]
    cx = sum(q[0] for q in pts) / 3.0
    cy = sum(q[1] for q in pts) / 3.0
    worst = 1e9
    for i, (ax, ay) in enumerate(pts):
        bx, by = pts[(i + 1) % 3]
        nx, ny = -(by - ay), bx - ax
        length = math.hypot(nx, ny)
        nx, ny = nx / length, ny / length
        if (cx - ax) * nx + (cy - ay) * ny < 0:
            nx, ny = -nx, -ny
        worst = min(worst, (com_x - ax) * nx + (com_y - ay) * ny)
    return worst


def report(results, args):
    print("\n" + "=" * 64)
    print(f"{'leg':>5} {'peak tilt':>10} {'d roll':>9} {'d pitch':>9}   verdict")
    print("-" * 64)
    for leg, tilt, roll, pitch in results:
        verdict = "steady" if tilt < args.threshold else "TIPS"
        print(f"{LEG_NAMES[leg]:>5} {tilt:9.2f}d {roll:+8.2f}d {pitch:+8.2f}d   {verdict}")
    print("=" * 64)

    tips = {LEG_NAMES[leg] for leg, tilt, _, _ in results if tilt >= args.threshold}
    front = {"FL", "FR"}
    rear = {"RL", "RR"}
    left = {"FL", "RL"}
    right = {"FR", "RR"}

    print("\nwhat that implies about the centre of mass:")
    if not tips:
        print("  nothing tipped -- the CoM is inside every support triangle.")
        print("  Static stability is fine; anything you see while WALKING is")
        print("  then momentum or foot slip, not a support-polygon problem.")
    elif tips >= front and not (tips & rear):
        print("  front legs tip, rear legs hold -> the CoM is FORWARD of centre.")
        print("  Move mass backward, or lean the body back before a front lift.")
    elif tips >= rear and not (tips & front):
        print("  rear legs tip, front legs hold -> the CoM is BEHIND centre.")
        print("  Move mass forward, or lean the body forward before a rear lift.")
    elif tips >= left and not (tips & right):
        print("  left legs tip -> the CoM is to the LEFT of centre.")
    elif tips >= right and not (tips & left):
        print("  right legs tip -> the CoM is to the RIGHT of centre.")
    else:
        print(f"  {sorted(tips)} tip. If that is all four, the CoM is near")
        print("  centre and you are seeing the MARGINAL case: a centred CoM")
        print("  sits exactly on the boundary of every three-foot triangle,")
        print("  because both body diagonals cross there. Resizing the")
        print("  chassis cannot fix that -- only leaning the body can.")

    print("\nfor reference, predicted margins if the CoM were centred:")
    for leg in range(4):
        m = predicted_margin(leg, 0.0, 0.0, args.stance_width)
        print(f"  lift {LEG_NAMES[leg]}: {m:+.1f}mm")
    print("  (all ~0 confirms the marginal case above -- it is geometry,")
    print("   not a build error)")


def build_parser():
    p = argparse.ArgumentParser(
        description="Lift each foot in turn and measure how far the body tips.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--hardware", action="store_true",
                   help="drive the real servos (without it, nothing moves)")
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--height", type=float, default=150.0, metavar="MM",
                   help="standing body height (default 150)")
    p.add_argument("--stance-width", type=float, default=params.HIP_LINK_MM,
                   metavar="MM", help="how far outboard each foot sits")
    p.add_argument("--lift", type=float, default=20.0, metavar="MM",
                   help="how far to raise the foot under test (default 20)")
    p.add_argument("--stance-x-offset-mm", type=float, default=18.0,
                   metavar="MM",
                   help="where each foot plants relative to its hip_aa axis "
                        "(+forward). Matches qbi_controller_teleop's flag of the "
                        "same name; default -15")
    p.add_argument("--body-shift-y-mm", type=float, default=0.0, metavar="MM",
                   help="lean the body this far AWAY from the foot under "
                        "test, the way the gait does. Use it to find the "
                        "value that makes every leg read steady, then pass "
                        "the same number to qbi_controller_teleop; default 0")
    p.add_argument("--hold", type=float, default=2.0, metavar="SEC",
                   help="seconds to hold the foot up while watching (default 2)")
    p.add_argument("--settle", type=float, default=1.0, metavar="SEC",
                   help="seconds to rest between legs (default 1)")
    p.add_argument("--threshold", type=float, default=2.0, metavar="DEG",
                   help="tilt above which a leg counts as tipping (default 2)")
    p.add_argument("--legs", default="FL,FR,RL,RR",
                   help="which legs to test, comma separated")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    legs = [LEG_NAMES.index(n.strip().upper())
            for n in args.legs.split(",") if n.strip()]

    imu = None
    from qbi_hardware.imu.bno085 import BNO085
    imu = BNO085()
    if imu.available:
        imu.start()
        time.sleep(0.5)
    else:
        print("IMU unavailable -- tilt cannot be measured, so this probe")
        print("would tell you nothing. Fix the IMU first.")
        return 1

    driver = None
    if args.hardware:
        from qbi_hardware.servo_driver import ServoDriver
        driver = ServoDriver(port=args.port, speed=params.SERVO_SPEED, verbose=True)
        try:
            driver.open()
        except Exception as exc:
            print(f"Could not open the servo bus on {args.port}: {exc}")
            imu.stop()
            return 1

    ik = QBiKinematics()
    # Neutral pose between legs: setback applied, no sideways lean.
    stance = foot_targets(args.height, args.stance_width,
                          stance_x_offset_mm=args.stance_x_offset_mm)
    goal = joint_angles(ik, stance)

    print(f"\nstability probe: {'HARDWARE' if driver else 'DRY RUN (no servos)'}")
    print(f"  height {args.height:.0f}mm, lift {args.lift:.0f}mm, "
          f"hold {args.hold:.1f}s, tip threshold {args.threshold:.1f}deg")
    # Spell the direction out rather than printing a signed number -- this
    # sign is easy to get backwards and the whole test depends on it.
    where = "behind" if args.stance_x_offset_mm < 0 else "ahead of"
    print(f"  stance: feet {abs(args.stance_x_offset_mm):.0f}mm {where} the "
          f"hip axis, body leans {args.body_shift_y_mm:.0f}mm away from "
          f"each lift")
    print("  the robot stands still throughout -- no gait is running.")
    print("  KEEP A HAND NEAR IT: legs that tip are the point of the test.\n")

    try:
        if driver is not None:
            measured = driver.measured_degrees()
            if measured is None:
                print("  !! could not read every servo -- aborting rather than")
                print("     snapping to a pose from an unknown one.")
                return 2
            pose = glide_to(driver, measured, goal)
        else:
            pose = list(goal)
        time.sleep(args.settle)

        results = []
        for leg in legs:
            print(f"  lifting {LEG_NAMES[leg]} ...", flush=True)
            pose, tilt, roll, pitch = probe_leg(driver, imu, ik, leg, pose, args)
            print(f"      peak tilt {tilt:.2f}deg  "
                  f"(roll {roll:+.2f}, pitch {pitch:+.2f})")
            results.append((leg, tilt, roll, pitch))

        report(results, args)
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        if driver is not None:
            driver.relax()
            driver.close()
        imu.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
