#!/usr/bin/env python3
"""Manual hardware test: does coordinated 3-joint motion on the FL leg look
and behave smoothly?

Joint-space test: all 3 servos sweep +/-joint-range degrees around the
standing pose (leg_common.STANDING_POSE_DEGS: hip_aa=0, hip_fe=45, knee=90),
simultaneously -- not an IK-driven foot trajectory. This gives every joint
an identical, directly comparable angular excursion so it's easy to see (or
measure) one joint lagging or moving differently from the others.

Three parts, in order:
  1. Synchronized-arrival check -- all 3 servos commanded to the same +/-range
     sweep at once; do they land together, or does one joint visibly lag?
  2. Speed/accel sweep -- same idea as benchmark_speed.py, but across all 3
     leg joints together, to find settings where they reliably arrive in
     sync.
  3. Interpolated trajectory vs single jump -- streams per-joint waypoints
     at the control-loop rate vs one big teleport, and compares velocity
     traces (peak velocity, jerk) between the two.

"Smooth" is ultimately a visual judgment -- this script prints prompts for
filming a couple of representative runs.

Not part of the automated colcon/pytest suite -- opens a real serial port
and physically moves a connected leg. Run it directly:

    python3 src/qbi_hardware/test_manual/test_leg_smoothness.py
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import leg_common as lc  # noqa: E402


def synchronized_arrival_check(driver, args):
    print("\n=== 1. Synchronized-arrival check ===")
    start_degs, end_degs = lc.sweep_endpoints(args.joint_range)
    for speed in args.speeds:
        start_steps = lc.move_joints(driver, start_degs, speed=speed, accel=args.accel)
        lc.wait_all_arrived(driver, start_steps, args.tolerance, args.timeout, args.poll_interval)
        time.sleep(args.settle)

        target_steps = lc.move_joints(driver, end_degs, speed=speed, accel=args.accel)
        arrival = lc.wait_all_arrived(driver, target_steps, args.tolerance, args.timeout, args.poll_interval)
        elapsed = [arrival[s]["elapsed"] for s in lc.SERVO_IDS]
        arrived = [arrival[s]["arrived"] for s in lc.SERVO_IDS]
        if all(arrived) and all(e is not None for e in elapsed):
            spread = max(elapsed) - min(elapsed)
            print(f"speed={speed:>5}  per-joint times={[f'{e:.3f}' for e in elapsed]}  spread={spread:.3f}s")
        else:
            print(f"speed={speed:>5}  did not all arrive: {arrived}")


def speed_accel_sweep(driver, args):
    print("\n=== 2. Speed/accel sweep ===")
    start_degs, end_degs = lc.sweep_endpoints(args.joint_range)
    start_steps = [lc.joint_deg_to_steps(i, d) for i, d in enumerate(start_degs)]
    print(f"{'speed':>6} {'accel':>6} {'spread (s)':>11} {'max time (s)':>13} {'arrived':>8}")
    for accel in args.accels:
        for speed in args.speeds:
            lc.move_joints(driver, start_degs, speed=speed, accel=accel)
            lc.wait_all_arrived(driver, start_steps, args.tolerance, args.timeout, args.poll_interval)
            time.sleep(args.settle)

            target_steps = lc.move_joints(driver, end_degs, speed=speed, accel=accel)
            arrival = lc.wait_all_arrived(driver, target_steps, args.tolerance, args.timeout, args.poll_interval)
            elapsed = [arrival[s]["elapsed"] for s in lc.SERVO_IDS if arrival[s]["elapsed"] is not None]
            arrived_all = all(arrival[s]["arrived"] for s in lc.SERVO_IDS)
            if elapsed:
                spread = max(elapsed) - min(elapsed)
                print(f"{speed:>6} {accel:>6} {spread:>11.3f} {max(elapsed):>13.3f} {str(arrived_all):>8}")
            else:
                print(f"{speed:>6} {accel:>6} {'--':>11} {'--':>13} {'False':>8}")


def analyze_trace(samples, servo_id):
    vals = [(t, states[servo_id].velocity) for t, states in samples if servo_id in states]
    if len(vals) < 2:
        return None
    velocities = [v for _, v in vals]
    jerks = [abs(velocities[i + 1] - velocities[i]) for i in range(len(velocities) - 1)]
    return {
        "samples": len(vals),
        "peak_velocity": max(abs(v) for v in velocities),
        "mean_abs_jerk": sum(jerks) / len(jerks) if jerks else 0,
        "max_abs_jerk": max(jerks) if jerks else 0,
    }


def run_single_jump(driver, start_degs, end_degs, speed, accel, poll_interval, record_time):
    lc.move_joints(driver, start_degs, speed=speed, accel=accel)
    time.sleep(0.5)
    samples = []
    t0 = time.monotonic()
    lc.move_joints(driver, end_degs, speed=speed, accel=accel)
    while time.monotonic() - t0 < record_time:
        elapsed = time.monotonic() - t0
        samples.append((elapsed, lc.read_all(driver)))
        time.sleep(poll_interval)
    return samples


def run_interpolated(driver, start_degs, end_degs, speed, accel, duration, tick_rate, record_time, poll_interval):
    lc.move_joints(driver, start_degs, speed=speed, accel=accel)
    time.sleep(0.5)
    samples = []
    t0 = time.monotonic()
    n_ticks = max(1, int(duration * tick_rate))
    tick_period = 1.0 / tick_rate
    next_tick_time = t0
    tick = 0
    while True:
        now = time.monotonic()
        elapsed = now - t0
        if elapsed >= record_time and tick > n_ticks:
            break
        if tick <= n_ticks and now >= next_tick_time:
            frac = min(1.0, tick / n_ticks)
            degs = [s + (e - s) * frac for s, e in zip(start_degs, end_degs)]
            lc.move_joints(driver, degs, speed=speed, accel=accel)
            tick += 1
            next_tick_time += tick_period
        samples.append((elapsed, lc.read_all(driver)))
        sleep_for = (next_tick_time - time.monotonic()) if tick <= n_ticks else poll_interval
        time.sleep(max(0.0, sleep_for))
    return samples


def trajectory_comparison(driver, args):
    print("\n=== 3. Interpolated trajectory vs single jump ===")
    start_degs, end_degs = lc.sweep_endpoints(args.joint_range)

    input("\nReady to film the SINGLE JUMP run. Press Enter to start...")
    jump_samples = run_single_jump(
        driver, start_degs, end_degs, args.speed, args.accel, args.poll_interval, args.record_time,
    )

    input("\nReady to film the INTERPOLATED run. Press Enter to start...")
    interp_samples = run_interpolated(
        driver, start_degs, end_degs, args.speed, args.accel, args.interp_duration, args.tick_rate,
        args.record_time, args.poll_interval,
    )

    print(f"\n{'servo':>7} {'mode':>12} {'samples':>8} {'peak vel':>9} {'mean jerk':>10} {'max jerk':>9}")
    for servo_id in lc.SERVO_IDS:
        for label, samples in (("single jump", jump_samples), ("interpolated", interp_samples)):
            stats = analyze_trace(samples, servo_id)
            if stats is None:
                print(f"{servo_id:>7} {label:>12} {'--':>8} {'--':>9} {'--':>10} {'--':>9}")
            else:
                print(f"{servo_id:>7} {label:>12} {stats['samples']:>8} {stats['peak_velocity']:>9} "
                      f"{stats['mean_abs_jerk']:>10.1f} {stats['max_abs_jerk']:>9}")

    achieved_rate = len(interp_samples) / args.record_time
    print(f"\nInterpolated run achieved ~{achieved_rate:.1f} state-poll updates/sec "
          f"(requested tick rate was {args.tick_rate}).")


def main():
    parser = argparse.ArgumentParser(description="FL leg smoothness bench test (joint-space)")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--joint-range", type=float, default=20,
                         help="All 3 joints sweep +/- this many degrees from their own homed zero")
    parser.add_argument("--speeds", type=int, nargs="+", default=[500, 1000, 1500, 2000])
    parser.add_argument("--accels", type=int, nargs="+", default=[0, 50, 150])
    parser.add_argument("--speed", type=int, default=1500, help="Speed used for part 3's trajectory comparison")
    parser.add_argument("--accel", type=int, default=50, help="Accel used for parts 1 and 3")
    parser.add_argument("--tolerance", type=int, default=10)
    parser.add_argument("--timeout", type=float, default=3.0)
    parser.add_argument("--poll-interval", type=float, default=0.02)
    parser.add_argument("--settle", type=float, default=0.4)
    parser.add_argument("--interp-duration", type=float, default=0.4, help="Seconds to spread the interpolated sweep over")
    parser.add_argument("--tick-rate", type=float, default=50, help="Waypoint send rate, Hz")
    parser.add_argument("--record-time", type=float, default=1.0, help="Seconds of telemetry to record per trajectory run")
    args = parser.parse_args()

    driver = lc.make_driver(port=args.port, baud=args.baud)
    driver.open()
    try:
        found = lc.ping_all(driver)
        missing = [s for s in lc.SERVO_IDS if s not in found]
        if missing:
            print(f"Servo(s) {missing} did not respond to ping. Check wiring/power and try again.")
            return 1
        print(f"Found servos: {found}")

        synchronized_arrival_check(driver, args)
        speed_accel_sweep(driver, args)
        trajectory_comparison(driver, args)
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        print("\nRelaxing servo torque.")
        for servo_id in lc.SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
