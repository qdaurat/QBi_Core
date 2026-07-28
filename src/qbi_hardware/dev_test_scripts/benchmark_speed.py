#!/usr/bin/env python3
"""Manual hardware benchmark: measure real move time across a speed/accel
matrix on one servo, to see how fast/smooth QBi's joints actually are.

Not part of the automated colcon/pytest suite -- opens a real serial port
and physically moves a connected servo. Run it directly:

    python3 src/qbi_hardware/test_manual/benchmark_speed.py

Uses wall-clock time-to-arrival as the ground truth (rather than trusting
the servo's raw speed/accel register units, which aren't independently
verified against real-world deg/s).
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qbi_hardware"))
from Feetech import FeetechQBi  # noqa: E402

STEPS_PER_DEGREE = 4096 / 360.0

# STS3215 no-load spec ceiling is ~270 deg/s. A real arrival can't be faster
# than that, so any "arrived" reading before this floor is necessarily a bad
# read or a stale position (e.g. the servo was already sitting at the target
# from a previous trial) rather than genuine motion -- ignore it and keep
# waiting instead of reporting a physically impossible speed.
MAX_PLAUSIBLE_DEG_PER_SEC = 270
MIN_TIME_SAFETY_MARGIN = 0.5


def wait_until_arrived(driver, servo_id, target_steps, tolerance_steps, timeout, poll_interval, min_time_floor=0.0):
    deadline = time.monotonic() + timeout
    start = time.monotonic()
    peak_raw_velocity = 0
    reads_ok = 0
    reads_failed = 0
    last_position = None
    while time.monotonic() < deadline:
        state = driver.read_state(servo_id)
        if state is None:
            reads_failed += 1
        else:
            reads_ok += 1
            last_position = state.position
            peak_raw_velocity = max(peak_raw_velocity, abs(state.velocity))
            elapsed_so_far = time.monotonic() - start
            if elapsed_so_far >= min_time_floor and abs(state.position - target_steps) <= tolerance_steps:
                return True, peak_raw_velocity, reads_ok, reads_failed, last_position
        time.sleep(poll_interval)
    return False, peak_raw_velocity, reads_ok, reads_failed, last_position


def run_one(driver, servo_id, low, high, speed, accel, tolerance_steps, timeout, poll_interval, settle_time):
    degrees = abs(high - low) / STEPS_PER_DEGREE
    min_time_floor = (degrees / MAX_PLAUSIBLE_DEG_PER_SEC) * MIN_TIME_SAFETY_MARGIN

    # Move to the starting point first, untimed, so every trial starts from the same place.
    driver.sync_write_positions([servo_id], [low], speed=speed, accel=accel)
    reset_arrived, _, _, _, reset_final_pos = wait_until_arrived(
        driver, servo_id, low, tolerance_steps, timeout, poll_interval, min_time_floor,
    )
    time.sleep(settle_time)
    if not reset_arrived:
        # The reset-to-low move itself didn't land -- the timed trial below
        # would start from an unknown position, so don't trust its result.
        return {"arrived": False, "reset_failed": True, "reset_final_pos": reset_final_pos}

    start = time.monotonic()
    driver.sync_write_positions([servo_id], [high], speed=speed, accel=accel)
    arrived, peak_raw_velocity, reads_ok, reads_failed, final_pos = wait_until_arrived(
        driver, servo_id, high, tolerance_steps, timeout, poll_interval, min_time_floor,
    )
    elapsed = time.monotonic() - start

    deg_per_sec = degrees / elapsed if arrived else None
    return {
        "arrived": arrived,
        "reset_failed": False,
        "elapsed": elapsed,
        "deg_per_sec": deg_per_sec,
        "peak_raw_velocity": peak_raw_velocity,
        "reads_ok": reads_ok,
        "reads_failed": reads_failed,
        "final_pos": final_pos,
    }


def main():
    parser = argparse.ArgumentParser(description="Benchmark real move speed across a speed/accel matrix")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--id", type=int, default=11, help="Servo ID to move (11=fl_hip_aa; see qbi_robot_parameters.SERVO_IDS)")
    parser.add_argument("--low", type=int, default=1024, help="Low endpoint, raw steps (0-4095)")
    parser.add_argument("--high", type=int, default=3072, help="High endpoint, raw steps (0-4095)")
    parser.add_argument("--speeds", type=int, nargs="+", default=[200, 500, 1000, 1500, 2000, 3000])
    parser.add_argument("--accels", type=int, nargs="+", default=[0, 50, 150, 254], help="Raw goal-accel values, 0-254")
    parser.add_argument("--tolerance", type=int, default=10, help="Arrival tolerance, in steps")
    parser.add_argument("--timeout", type=float, default=3.0, help="Max seconds to wait for one move")
    parser.add_argument("--poll-interval", type=float, default=0.02)
    parser.add_argument("--settle", type=float, default=0.4, help="Seconds to rest between trials")
    args = parser.parse_args()

    driver = FeetechQBi(port=args.port, baud=args.baud, servo_ids=[args.id])
    driver.open()
    try:
        if driver.ping(args.id) is None:
            print(f"Servo {args.id} did not respond to ping. Check wiring/power and try again.")
            return 1

        degrees = abs(args.high - args.low) / STEPS_PER_DEGREE
        min_time_floor = (degrees / MAX_PLAUSIBLE_DEG_PER_SEC) * MIN_TIME_SAFETY_MARGIN
        print(f"Servo {args.id} found. Benchmarking {args.low}<->{args.high} steps ({degrees:.1f} deg).")
        print(f"Rejecting any 'arrival' faster than {min_time_floor:.3f}s as physically implausible.\n")
        print(f"{'speed':>6} {'accel':>6} {'time (s)':>10} {'deg/s':>8} {'peak raw vel':>13} {'reads ok/fail':>14}")

        for accel in args.accels:
            for speed in args.speeds:
                result = run_one(
                    driver, args.id, args.low, args.high, speed, accel,
                    args.tolerance, args.timeout, args.poll_interval, args.settle,
                )
                if result["reset_failed"]:
                    print(f"{speed:>6} {accel:>6} {'RESET FAILED':>10} {'--':>8} {'--':>13} "
                          f"(stuck near {result['reset_final_pos']})")
                elif result["arrived"]:
                    reads = f"{result['reads_ok']}/{result['reads_failed']}"
                    print(f"{speed:>6} {accel:>6} {result['elapsed']:>10.3f} {result['deg_per_sec']:>8.1f} "
                          f"{result['peak_raw_velocity']:>13} {reads:>14}")
                else:
                    reads = f"{result['reads_ok']}/{result['reads_failed']}"
                    print(f"{speed:>6} {accel:>6} {'TIMEOUT':>10} {'--':>8} {result['peak_raw_velocity']:>13} "
                          f"{reads:>14} (last pos {result['final_pos']})")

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
