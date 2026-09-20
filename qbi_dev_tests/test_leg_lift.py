#!/usr/bin/env python3
"""Manual hardware test: lift ONE leg straight up and set it back down,
one Enter press at a time.

    python3 qbi_dev_tests/test_leg_lift.py --leg FL              # dry run
    python3 qbi_dev_tests/test_leg_lift.py --leg FL --hardware   # really moves
    python3 qbi_dev_tests/test_leg_lift.py --leg FL --hardware --stepped

Built to answer one question: when the gait marches in place, the commanded
foot path is a straight vertical line (verified -- x is constant on every
tick), yet the foot visibly traces a LOOP on hardware. Is that the
kinematics, or is it the servos failing to track?

The A/B that answers it:

  * DEFAULT -- one command per move, servos running at params.SERVO_SPEED
    (0 = unlimited). Same conditions the gait's swing imposes, so this is
    where the loop should reproduce.
  * --stepped -- the same move walked in small increments with a settle
    between each, so every servo arrives before the next command. Time is
    removed from the experiment and tracking error becomes impossible.

Then: if the foot loops in BOTH, the commanded angles are wrong for the
pose -- geometry (THIGH_MM/SHIN_MM, never re-measured for this build) or
calibration (CALIB_OFFSETS), not speed. If it loops only at full speed, the
angles are right and the servos are not keeping up.

Every pose default is read from qbi_robot_parameters (STAND_HEIGHT_MM,
MAX_STEP_HEIGHT_MM, STANCE_X_OFFSET_MM, STANCE_WIDTH_MM, SERVO_SPEED), so
the leg is put exactly where the gait would put it. Override any of them to
sweep, but the defaults always match what the robot actually walks with.

With the bus readable it also measures rather than eyeballs: every reported
pose is read back, run through forward kinematics, and printed as WHERE THE
FOOT ACTUALLY IS next to where it was asked to be. A fore/aft number that
grows with lift height is the loop, quantified.

SAFETY: three legs hold the robot up while the fourth moves. Hold it or
stand it on a soft surface for the first run. Ctrl-C lowers the leg before
relaxing; a hard kill does not.
"""

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from qbi_hardware.ik_solver import QBiKinematics  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

from qbi_robot_parameters import LEG_NAMES, LEFT_LEGS  # noqa: E402

# Largest angle any joint may be asked to move in one command while stepping.
# Servos run unlimited (params.SERVO_SPEED = 0), so a commanded step IS
# executed at full speed -- keeping each step small is the whole point.
DEFAULT_STEP_DEG = 1.0
DEFAULT_SETTLE_S = 0.05


def outboard(leg_index):
    """Sign of the away-from-body y direction: +1 left, -1 right.

    y is +LEFT for every leg (REP-103), so "outboard" is +y on FL/RL and -y
    on FR/RR. See ik_solver.QBiKinematics for the frame.
    """
    return -1.0 if leg_index in (1, 3) else 1.0


def forward_kinematics(t1_deg, t2_deg, t3_deg, leg_index):
    """Joint angles -> foot position in the hip frame, mm.

    The inverse of solve_leg_ik, written out here so a measured pose can be
    turned back into a foot position. Both links hang straight down at zero
    and swing BACKWARD as their angle goes positive; the knee is relative to
    the thigh, so the shin's absolute angle is t2 + t3.
    """
    L1, L2, L3 = params.HIP_LINK_MM, params.THIGH_MM, params.SHIN_MM
    t1, t2, t3 = map(math.radians, (t1_deg, t2_deg, t3_deg))
    x = -(L2 * math.sin(t2) + L3 * math.sin(t2 + t3))
    z_eff = -(L2 * math.cos(t2) + L3 * math.cos(t2 + t3))
    y0 = outboard(leg_index) * L1
    c, s = math.cos(t1), math.sin(t1)
    return x, y0 * c - z_eff * s, y0 * s + z_eff * c


def foot_targets(height_mm, stance_width_mm, stance_x_mm,
                 lifted_leg=None, lift_mm=0.0):
    """All four foot positions, with one leg optionally raised."""
    targets = []
    for leg in range(4):
        z = -height_mm + (lift_mm if leg == lifted_leg else 0.0)
        targets.append((stance_x_mm, outboard(leg) * stance_width_mm, z))
    return targets


def joint_angles(ik, targets):
    angles = []
    for leg, (x, y, z) in enumerate(targets):
        angles.extend(ik.solve_leg_ik(x, y, z, leg))
    return angles


def move_to(driver, start, goal, stepped=False,
            step_deg=DEFAULT_STEP_DEG, settle_s=DEFAULT_SETTLE_S,
            sync_time=None, accel=None):
    """Command the servos from `start` to `goal`. Returns the pose commanded.

    Two speeds, and the difference is the experiment:

    stepped=False (default) sends ONE command and lets the servos run at
    whatever params.SERVO_SPEED allows -- 0 means UNLIMITED, so this is the
    joints going as fast as they physically can, the same conditions the
    gait's swing puts them under.

    stepped=True walks there in `step_deg` increments with a settle between
    each, so every joint arrives before the next command goes out. That is
    quasi-static: no tracking error is possible, which is what isolates a
    geometry/calibration fault from a servo that simply cannot keep up.
    """
    if driver is None:
        return list(goal)

    if not stepped:
        driver.command(goal, sync_time=sync_time, accel=accel)
        # Long enough for the move to actually finish before anything reads
        # the position back. With sync_time the move takes exactly that long
        # by construction, so wait it out plus a settle.
        time.sleep(max(settle_s, 0.4, (sync_time or 0) + 0.2))
        return list(goal)

    biggest = max(abs(g - s) for s, g in zip(start, goal))
    steps = max(1, math.ceil(biggest / step_deg))
    for i in range(1, steps + 1):
        blend = i / steps
        driver.command([s + (g - s) * blend for s, g in zip(start, goal)])
        time.sleep(settle_s)
    return list(goal)


def trace_move(driver, leg, goal_angles, seconds, sync_time=None, accel=None):
    """Command a move, then sample the leg's joints as fast as the bus allows.

    Returns {joint_index: [(t_seconds, degrees), ...]} with t measured from
    the instant the command went out.

    Each joint carries its OWN timestamps rather than one per sweep. The
    three reads are sequential at ~4ms each, so a shared timestamp would
    bake a fixed few-millisecond offset into the data -- and that offset
    would look exactly like the hip_fe/knee skew we are trying to measure.
    """
    base = leg * 3
    ids = [driver.servo_ids[base + j] for j in range(3)]
    tracks = {0: [], 1: [], 2: []}

    t0 = time.monotonic()
    driver.command(goal_angles, sync_time=sync_time, accel=accel)
    while time.monotonic() - t0 < seconds:
        for j in range(3):
            state = driver.bus.read_state(ids[j])
            t = time.monotonic() - t0
            if state is not None:
                tracks[j].append(
                    (t, driver.steps_to_degrees(base + j, state.position)))
    return tracks


def _progress(track, start_deg, goal_deg):
    """Convert a joint's trace to fraction-of-commanded-travel, 0 -> 1."""
    span = goal_deg - start_deg
    if abs(span) < 1e-6:
        return [(t, 0.0) for t, _ in track]
    return [(t, (v - start_deg) / span) for t, v in track]


def report_trace(tracks, start_angles, goal_angles, leg):
    """Print when each joint actually started, and how they tracked."""
    base = leg * 3
    names = ("hip_aa", "hip_fe", "knee")
    print("\n  --- TRACE " + "-" * 58)

    stats = {}
    for j in (1, 2):                       # the two swing joints
        prog = _progress(tracks[j], start_angles[base + j], goal_angles[base + j])
        if not prog:
            print(f"    {names[j]}: no samples (bus read failed)")
            continue
        moved = [t for t, p in prog if p > 0.05]
        at20 = [t for t, p in prog if p > 0.20]
        done = [t for t, p in prog if p > 0.90]
        peak = max((p for _, p in prog), default=0.0)
        stats[j] = {
            "start": moved[0] if moved else None,
            "t20": at20[0] if at20 else None,
            "t90": done[0] if done else None,
            "overshoot": max(0.0, peak - 1.0),
            "travel": goal_angles[base + j] - start_angles[base + j],
            "prog": prog,
        }

    for j in (1, 2):
        s = stats.get(j)
        if not s:
            continue
        st = f"{s['start']*1000:6.0f}ms" if s["start"] is not None else "  never"
        t9 = f"{s['t90']*1000:6.0f}ms" if s["t90"] is not None else "  never"
        print(f"    {names[j]:>7}: travel {s['travel']:+7.2f}deg | "
              f"started {st} | reached 90% {t9} | "
              f"overshoot {s['overshoot']*100:5.1f}%")

    # Fitted acceleration and command latency.
    #
    # During the initial ramp a joint covers 0.5*A*(t-L)^2, so two threshold
    # crossings solve for both A and L. Report them per joint: if the two
    # agree, the servos share one acceleration limit and a bare difference in
    # "start" times is only the two thresholds sitting at different distances,
    # NOT a per-servo skew. That distinction is the whole reason this is
    # fitted rather than eyeballed.
    print()
    for j in (1, 2):
        s = stats.get(j)
        if not s or s["start"] is None or s["t20"] is None:
            continue
        d1, d2 = 0.05 * abs(s["travel"]), 0.20 * abs(s["travel"])
        dt = s["t20"] - s["start"]
        if dt <= 0:
            continue
        accel = 2.0 * ((math.sqrt(d2) - math.sqrt(d1)) / dt) ** 2
        latency = s["start"] - math.sqrt(2 * d1 / accel) if accel > 0 else 0.0
        print(f"    {names[j]:>7}: fitted acceleration {accel:7.0f} deg/s^2   "
              f"command latency {latency*1000:5.0f} ms")
    print("             (the fit assumes both thresholds fall inside the "
          "ramp, and it\n              UNDER-reads as acceleration rises -- "
          "a ~12ms sample period\n              cannot resolve a fast one. "
          "For comparing --accel settings the\n              'reached 90%' "
          "times above are the robust number; raise --lift\n              "
          "for more travel and a better-resolved ramp.)")

    if 1 in stats and 2 in stats and stats[1]["start"] is not None \
            and stats[2]["start"] is not None:
        skew = (stats[2]["start"] - stats[1]["start"]) * 1000
        print(f"\n    5%-crossing gap hip_fe -> knee: {skew:+.0f} ms", end="")
        if abs(skew) < 15:
            print("   (effectively together)")
        else:
            print("   -- NOT necessarily a skew: the")
            print("      knee's 5% mark is further away, so a shared "
                  "acceleration limit\n      reaches it later. Compare the "
                  "fitted accelerations above instead.")

    # Both joints on one time axis. If they are in sync their markers move
    # together; a gap that opens and closes is the loop, drawn.
    print(f"\n    normalized travel, H=hip_fe K=knee "
          f"(|=start, #=target)")
    span = max((t for j in (1, 2) for t, _ in tracks[j]), default=0.0)
    for k in range(21):
        t = span * k / 20
        row = [" "] * 42
        row[0], row[41] = "|", "#"
        for j, ch in ((1, "H"), (2, "K")):
            if j not in stats:
                continue
            past = [p for tt, p in stats[j]["prog"] if tt <= t]
            if not past:
                continue
            col = max(0, min(41, int(round(past[-1] * 41))))
            row[col] = ch if row[col] in " |#" else "*"
        print(f"    {t*1000:6.0f}ms  {''.join(row)}")
    print("    " + "-" * 62)


def report(driver, leg, commanded_angles, commanded_foot, label):
    """Print commanded vs measured for the moving leg, in joints AND mm."""
    base = leg * 3
    cmd = commanded_angles[base:base + 3]
    print(f"\n  {label}")
    print(f"    commanded foot   x={commanded_foot[0]:+8.2f}  "
          f"y={commanded_foot[1]:+8.2f}  z={commanded_foot[2]:+8.2f}")
    print(f"    commanded joints hip_aa={cmd[0]:+7.2f}  "
          f"hip_fe={cmd[1]:+7.2f}  knee={cmd[2]:+7.2f}")

    if driver is None:
        return None

    measured = driver.measured_degrees()
    if measured is None:
        print("    (could not read every servo -- no measured pose)")
        return None

    m = measured[base:base + 3]
    actual = forward_kinematics(m[0], m[1], m[2], leg)
    print(f"    MEASURED joints  hip_aa={m[0]:+7.2f}  "
          f"hip_fe={m[1]:+7.2f}  knee={m[2]:+7.2f}")
    print(f"      joint error    hip_aa={m[0]-cmd[0]:+7.2f}  "
          f"hip_fe={m[1]-cmd[1]:+7.2f}  knee={m[2]-cmd[2]:+7.2f}")
    print(f"    ACTUAL foot      x={actual[0]:+8.2f}  "
          f"y={actual[1]:+8.2f}  z={actual[2]:+8.2f}")
    print(f"      foot error     dx={actual[0]-commanded_foot[0]:+8.2f}  "
          f"dy={actual[1]-commanded_foot[1]:+8.2f}  "
          f"dz={actual[2]-commanded_foot[2]:+8.2f}   <-- dx IS the loop")
    return actual


def main(argv=None):
    p = argparse.ArgumentParser(
        description="Lift one leg straight up and back down, on Enter.")
    p.add_argument("--leg", default="FL", choices=LEG_NAMES,
                   help="which leg to lift (default FL)")
    p.add_argument("--hardware", action="store_true",
                   help="actually move the robot (default is a dry run)")
    # Every pose default below comes from qbi_robot_parameters, so this
    # script stands the leg exactly where the gait would rather than in a
    # bench pose of its own that could drift away from it.
    p.add_argument("--height", type=float, default=params.STAND_HEIGHT_MM,
                   metavar="MM",
                   help=f"stand height, hip to ground "
                        f"(default STAND_HEIGHT_MM={params.STAND_HEIGHT_MM:.0f})")
    p.add_argument("--lift", type=float, default=params.MAX_STEP_HEIGHT_MM,
                   metavar="MM",
                   help=f"how far to raise the foot (default "
                        f"MAX_STEP_HEIGHT_MM={params.MAX_STEP_HEIGHT_MM:.0f}, "
                        f"the gait's own swing arc)")
    p.add_argument("--stance-x", type=float, default=params.STANCE_X_OFFSET_MM,
                   metavar="MM",
                   help=f"fore/aft foot placement, +forward (default "
                        f"STANCE_X_OFFSET_MM={params.STANCE_X_OFFSET_MM:+.0f}, "
                        f"which tracks the measured CoM)")
    p.add_argument("--stance-width", type=float,
                   default=params.STANCE_WIDTH_MM, metavar="MM",
                   help=f"outboard foot placement (default "
                        f"STANCE_WIDTH_MM={params.STANCE_WIDTH_MM:.0f})")
    p.add_argument("--speed", type=int, default=params.SERVO_SPEED,
                   metavar="N",
                   help=f"Goal_Velocity written with every command. "
                        f"0 means UNLIMITED, not stopped "
                        f"(default SERVO_SPEED={params.SERVO_SPEED})")
    p.add_argument("--stepped", action="store_true",
                   help="walk each move in small increments with a settle "
                        "between, instead of one full-speed command. "
                        "Quasi-static, so servo tracking error cannot occur "
                        "-- use it to tell a geometry fault from a servo "
                        "that cannot keep up")
    p.add_argument("--step-deg", type=float, default=DEFAULT_STEP_DEG,
                   metavar="DEG", help="max joint move per command when "
                                       "--stepped (default 1.0)")
    p.add_argument("--settle", type=float, default=DEFAULT_SETTLE_S,
                   metavar="SEC",
                   help="pause after each --stepped increment (default 0.05)")
    p.add_argument("--accel", type=int, default=None, metavar="N",
                   help="write the SRAM Acceleration register (0-254) with "
                        "each move. SRAM, so it costs no EEPROM wear and "
                        "resets on power cycle -- sweep it freely. 0 does "
                        "NOT mean unlimited, it defers to "
                        "Acceleration_Multiplier. Combine with --trace to "
                        "read the achieved acceleration back out")
    p.add_argument("--sync-time", type=float, default=None, metavar="SEC",
                   help="COORDINATED move: give each servo its own "
                        "Goal_Velocity sized so every joint finishes in SEC "
                        "and they all arrive together, instead of one shared "
                        "rate that makes the joint with more travel finish "
                        "last. Try --sync-time 0.4 --trace and compare")
    p.add_argument("--trace", action="store_true",
                   help="after each move, sample the leg's joints as fast as "
                        "the bus allows and report when each actually "
                        "started moving. This is what tells a hip_fe/knee "
                        "SYNC problem from an overshoot or a speed limit")
    p.add_argument("--trace-seconds", type=float, default=1.0, metavar="SEC",
                   help="how long to keep sampling after the command "
                        "(default 1.0)")
    p.add_argument("--port", default=params.SERIAL_PORT)
    args = p.parse_args(argv)

    leg = LEG_NAMES.index(args.leg)
    ik = QBiKinematics()

    down = foot_targets(args.height, args.stance_width, args.stance_x)
    up = foot_targets(args.height, args.stance_width, args.stance_x,
                      lifted_leg=leg, lift_mm=args.lift)
    down_angles = joint_angles(ik, down)
    up_angles = joint_angles(ik, up)

    print(f"leg {args.leg} (index {leg}), lift {args.lift:.0f}mm at "
          f"height {args.height:.0f}mm, stance x={args.stance_x:+.0f}mm")
    print(f"  foot down: {tuple(round(v,2) for v in down[leg])}")
    print(f"  foot up:   {tuple(round(v,2) for v in up[leg])}")
    print(f"  the ONLY commanded difference is z: "
          f"{down[leg][2]:+.1f} -> {up[leg][2]:+.1f}mm. x and y are identical,")
    print(f"  so any fore/aft motion you SEE is error, not command.")
    print(f"  joint travel: hip_fe "
          f"{up_angles[leg*3+1]-down_angles[leg*3+1]:+.2f}deg, knee "
          f"{up_angles[leg*3+2]-down_angles[leg*3+2]:+.2f}deg")
    speed_note = "UNLIMITED" if args.speed == 0 else f"limited to {args.speed}"
    print(f"  mode: {'STEPPED, quasi-static' if args.stepped else 'one full-speed command'}"
          f"  |  Goal_Velocity={args.speed} ({speed_note})")

    driver = None
    if args.hardware:
        from qbi_hardware.servo_driver import ServoDriver
        driver = ServoDriver(port=args.port, speed=args.speed, verbose=True)
        try:
            driver.open()
        except Exception as exc:
            print(f"\nCould not open the servo bus on {args.port}: {exc}")
            print("Fix the connection, or drop --hardware for a dry run.")
            return 1
    else:
        print("\nDRY RUN -- nothing will move. Add --hardware to drive servos.")

    pose = list(down_angles)
    try:
        if driver is not None:
            # Never command a pose cold: servos run unlimited, so the first
            # command after torque-on would snap across whatever gap exists
            # between the robot's real pose and this one.
            measured = driver.measured_degrees()
            if measured is None:
                print("\n!! could not read every servo. Refusing to ramp -- "
                      "the robot would snap to the stance pose at full "
                      "speed.\n   Fix the bus, or hold the robot and rerun.")
                return 1
            # ALWAYS stepped, whatever --stepped says: this one move spans
            # whatever gap exists between the robot's real pose and the
            # stance, which can be most of a joint's range. Doing that at
            # full speed is the lurch every other ramp in this repo exists
            # to avoid.
            print("\nramping from the measured pose to the stance pose...")
            pose = move_to(driver, measured, down_angles, stepped=True,
                           step_deg=args.step_deg, settle_s=args.settle)

        report(driver, leg, down_angles, down[leg], "STANCE (foot down)")

        raised = False
        while True:
            want = "LOWER" if raised else "RAISE"
            try:
                input(f"\n>> Enter to {want} the {args.leg} foot "
                      f"(Ctrl-C to finish): ")
            except EOFError:
                break
            goal = down_angles if raised else up_angles
            if args.trace and driver is not None and not args.stepped:
                # Tracing only means anything for a single full-speed
                # command; --stepped issues dozens of little ones, so there
                # is no single "start" to time.
                tracks = trace_move(driver, leg, goal, args.trace_seconds,
                                    sync_time=args.sync_time,
                                    accel=args.accel)
                report_trace(tracks, pose, goal, leg)
                pose = list(goal)
            else:
                pose = move_to(driver, pose, goal, stepped=args.stepped,
                               step_deg=args.step_deg, settle_s=args.settle,
                               sync_time=args.sync_time, accel=args.accel)
            raised = not raised
            report(driver, leg, goal, (up if raised else down)[leg],
                   "RAISED" if raised else "LOWERED")

    except KeyboardInterrupt:
        print("\n\ninterrupted.")
    finally:
        if driver is not None:
            # Put the foot back down before cutting torque, or the robot
            # drops onto three legs from whatever pose it was left in.
            # Stepped on the way down too -- this runs on the error path as
            # well, where the pose may be anything.
            print("\nlowering the leg before releasing torque...")
            try:
                move_to(driver, pose, down_angles, stepped=True,
                        step_deg=args.step_deg, settle_s=args.settle)
            except Exception as exc:
                print(f"  could not lower cleanly: {exc}")
            print("!! torque is about to go OFF -- the robot will go limp.")
            try:
                input("   Support it, then press Enter: ")
            except (EOFError, KeyboardInterrupt):
                pass
            driver.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
