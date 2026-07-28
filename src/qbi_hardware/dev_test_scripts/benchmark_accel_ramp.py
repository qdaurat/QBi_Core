#!/usr/bin/env python3
"""Manual hardware benchmark: does the Acceleration register (addr 41)
actually change the velocity ramp?

benchmark_speed.py measures total time-to-arrival, which barely moves when
only the ramp-up phase changes -- at long travel distances the constant-
velocity cruise phase dominates. This script instead samples present
velocity during the move and reports how quickly the servo reaches its
commanded speed for each accel setting, which is a much more direct probe.

Not part of the automated colcon/pytest suite -- opens a real serial port
and physically moves a connected servo. Run it directly:

    python3 src/qbi_hardware/test_manual/benchmark_accel_ramp.py
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qbi_hardware"))
from Feetech import FeetechQBi  # noqa: E402


def sample_ramp(driver, servo_id, target_steps, commanded_speed, sample_time, poll_interval):
    samples = []  # (elapsed_seconds, abs(velocity))
    start = time.monotonic()
    while True:
        elapsed = time.monotonic() - start
        if elapsed > sample_time:
            break
        state = driver.read_state(servo_id)
        if state is not None:
            samples.append((elapsed, abs(state.velocity)))
        time.sleep(poll_interval)
    return samples


def time_to_reach_fraction(samples, commanded_speed, fraction):
    threshold = commanded_speed * fraction
    for elapsed, velocity in samples:
        if velocity >= threshold:
            return elapsed
    return None


def run_one(driver, servo_id, low, high, speed, accel, tolerance_steps, settle_time, sample_time, poll_interval):
    # Reset to low first, untimed, generously slow so it's not itself a timing variable.
    driver.sync_write_positions([servo_id], [low], speed=2500)
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        state = driver.read_state(servo_id)
        if state is not None and abs(state.position - low) <= tolerance_steps:
            break
        time.sleep(poll_interval)
    time.sleep(settle_time)

    driver.sync_write_positions([servo_id], [high], speed=speed, accel=accel)
    samples = sample_ramp(driver, servo_id, high, speed, sample_time, poll_interval)
    return samples


def main():
    parser = argparse.ArgumentParser(description="Probe the Acceleration register's effect on the velocity ramp")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--id", type=int, default=11, help="Servo ID to move (11=fl_hip_aa; see qbi_robot_parameters.SERVO_IDS)")
    parser.add_argument("--low", type=int, default=1024, help="Low endpoint, raw steps (0-4095)")
    parser.add_argument("--high", type=int, default=3072, help="High endpoint, raw steps (0-4095)")
    parser.add_argument("--speed", type=int, default=3000, help="Commanded Goal_Velocity, raw units")
    parser.add_argument("--accels", type=int, nargs="+", default=[0, 20, 50], help="Raw goal-accel values, 0-254")
    parser.add_argument("--tolerance", type=int, default=10)
    parser.add_argument("--settle", type=float, default=0.4)
    parser.add_argument("--sample-time", type=float, default=0.6, help="Seconds of velocity samples to record per trial")
    parser.add_argument("--poll-interval", type=float, default=0.015)
    args = parser.parse_args()

    driver = FeetechQBi(port=args.port, baud=args.baud, servo_ids=[args.id])
    driver.open()
    try:
        if driver.ping(args.id) is None:
            print(f"Servo {args.id} did not respond to ping. Check wiring/power and try again.")
            return 1

        print(f"Servo {args.id} found. Ramp-testing accel values at commanded speed={args.speed}.\n")
        print(f"{'accel':>6} {'t->25%':>8} {'t->50%':>8} {'t->75%':>8} {'t->90%':>8} {'peak vel':>9} {'samples':>8}")

        for accel in args.accels:
            samples = run_one(
                driver, args.id, args.low, args.high, args.speed, accel,
                args.tolerance, args.settle, args.sample_time, args.poll_interval,
            )
            peak = max((v for _, v in samples), default=0)

            def fmt(t):
                return f"{t:.3f}" if t is not None else "--"

            t25 = fmt(time_to_reach_fraction(samples, args.speed, 0.25))
            t50 = fmt(time_to_reach_fraction(samples, args.speed, 0.50))
            t75 = fmt(time_to_reach_fraction(samples, args.speed, 0.75))
            t90 = fmt(time_to_reach_fraction(samples, args.speed, 0.90))
            print(f"{accel:>6} {t25:>8} {t50:>8} {t75:>8} {t90:>8} {peak:>9} {len(samples):>8}")

        print("\nIf these ramp times barely change across accel values, the Acceleration")
        print("register isn't a meaningful smoothness knob at this poll resolution/speed --")
        print("worth trying a much higher --speed or lower --poll-interval before concluding")
        print("it truly does nothing.")
        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        print("\nRelaxing servo torque.")
        driver.sync_write_torque(args.id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
