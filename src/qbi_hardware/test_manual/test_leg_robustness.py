#!/usr/bin/env python3
"""Manual hardware test: does the FL leg hold up under sustained/adverse use?

Joint-space test: all 3 servos sweep +/-joint-range degrees around the
standing pose (leg_common.STANDING_POSE_DEGS), same as test_leg_smoothness.py,
rather than an IK-driven foot trajectory.

Four parts, in order:
  1. Endurance cycling -- repeatedly step the leg back and forth, logging
     comm reliability, temperature/voltage/load trends, and position drift.
  2. Stall/obstruction recovery -- you physically block the leg mid-move;
     checks the driver doesn't hang and the leg recovers cleanly once
     released.
  3. Concurrent max-draw -- repeatedly moves all 3 servos at max speed/accel
     together, watching present_voltage for sag (informs PCB fusing).
  4. Static hold / jitter -- holds a fixed pose, watching for oscillation or
     drift over time.

All phases log to one CSV so trends are visible after the fact.

Not part of the automated colcon/pytest suite -- opens a real serial port,
physically moves a connected leg, and runs for several minutes. Run it
directly:

    python3 src/qbi_hardware/test_manual/test_leg_robustness.py
"""

import argparse
import csv
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qbi_hardware"))
from FeetechQBi import describe_hardware_error  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import leg_common as lc  # noqa: E402
from live_plot import LivePlotter  # noqa: E402

FIELDNAMES = ["phase", "t", "servo_id", "position", "velocity", "load", "voltage", "temperature", "current", "note"]


def log_row(writer, phase, t, servo_id, state, note="", plotter=None):
    writer.writerow({
        "phase": phase,
        "t": round(t, 3),
        "servo_id": servo_id,
        "position": state.position if state else "",
        "velocity": state.velocity if state else "",
        "load": state.load if state else "",
        "voltage": state.voltage if state else "",
        "temperature": state.temperature if state else "",
        "current": state.current if state else "",
        "note": note,
    })
    if plotter is not None:
        plotter.record(t, servo_id, state)


def endurance_cycling(driver, args, writer, plotter):
    print("\n=== 1. Endurance cycling ===")
    print(f"Sweeping +/-{args.joint_range}deg around standing for {args.endurance_duration:.0f}s...")
    a, b = lc.sweep_endpoints(args.joint_range)
    start, end = a, b
    reads_ok = reads_failed = 0
    t0 = time.monotonic()
    cycle = 0
    while time.monotonic() - t0 < args.endurance_duration:
        target_steps = lc.move_joints(driver, end, speed=args.speed, accel=args.accel)
        lc.wait_all_arrived(driver, target_steps, args.tolerance, args.timeout, args.poll_interval)
        states = lc.read_all(driver)
        t = time.monotonic() - t0
        for i, servo_id in enumerate(lc.SERVO_IDS):
            state = states.get(servo_id)
            if state is not None:
                reads_ok += 1
                drift = state.position - target_steps[i]
                log_row(writer, "endurance", t, servo_id, state, note=f"drift_steps={drift}", plotter=plotter)
            else:
                reads_failed += 1
                log_row(writer, "endurance", t, servo_id, None, note="read_failed", plotter=plotter)
        start, end = end, start
        cycle += 1
        if cycle % 20 == 0:
            print(f"  cycle {cycle}, elapsed {t:.0f}s, reads ok/failed = {reads_ok}/{reads_failed}")
    print(f"Endurance done: {cycle} cycles, reads ok/failed = {reads_ok}/{reads_failed}")


def stall_recovery_test(driver, args, writer, plotter):
    print("\n=== 2. Stall/obstruction recovery ===")
    _, target_degs = lc.sweep_endpoints(args.joint_range)
    start_steps = lc.move_joints(driver, lc.STANDING_POSE_DEGS, speed=args.speed, accel=args.accel)
    lc.wait_all_arrived(driver, start_steps, args.tolerance, args.timeout, args.poll_interval)

    input("\nPress Enter, then physically block the leg shortly after it starts moving...")
    t0 = time.monotonic()
    lc.move_joints(driver, target_degs, speed=args.speed, accel=args.accel)

    blocked_detected = False
    deadline = t0 + args.stall_timeout
    while time.monotonic() < deadline:
        t = time.monotonic() - t0
        for servo_id in lc.SERVO_IDS:
            state = driver.read_state(servo_id)
            hw_error = driver.get_hardware_error(servo_id)
            note = ""
            if hw_error:
                note = f"hw_error={describe_hardware_error(hw_error)}"
            elif state is not None and abs(state.load) > args.load_threshold:
                note = f"high_load={state.load}"
            if note:
                blocked_detected = True
                print(f"  servo {servo_id}: {note}")
            log_row(writer, "stall", t, servo_id, state, note=note, plotter=plotter)
        time.sleep(args.poll_interval)
        if blocked_detected:
            break

    if not blocked_detected:
        print("Didn't detect a load spike or hardware error -- either the block wasn't firm enough,")
        print(f"or --load-threshold ({args.load_threshold}) needs tuning for this leg.")

    input("Release the leg now, then press Enter to check recovery...")
    target_steps = [lc.joint_deg_to_steps(i, d) for i, d in enumerate(target_degs)]
    arrival = lc.wait_all_arrived(driver, target_steps, args.tolerance, args.timeout, args.poll_interval)
    recovered = all(arrival[s]["arrived"] for s in lc.SERVO_IDS)
    print(f"Post-release arrival: {[arrival[s]['arrived'] for s in lc.SERVO_IDS]} "
          f"-- {'recovered cleanly' if recovered else 'DID NOT recover, investigate'}")


def concurrent_max_draw_test(driver, args, writer, plotter):
    print("\n=== 3. Concurrent max-draw ===")
    a, b = lc.sweep_endpoints(args.joint_range)

    idle_states = lc.read_all(driver)
    idle_voltages = [s.voltage for s in idle_states.values()]
    baseline = statistics.mean(idle_voltages) if idle_voltages else float("nan")
    print(f"Idle baseline voltage: {baseline:.2f}V")

    min_voltage = baseline
    start, end = a, b
    t0 = time.monotonic()
    for rep in range(args.max_draw_reps):
        target_steps = lc.move_joints(driver, end, speed=4000, accel=254)
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            states = lc.read_all(driver)
            for servo_id, state in states.items():
                min_voltage = min(min_voltage, state.voltage)
                log_row(writer, "max_draw", time.monotonic() - t0, servo_id, state, plotter=plotter)
            arrived = all(
                servo_id in states and abs(states[servo_id].position - target_steps[i]) <= args.tolerance
                for i, servo_id in enumerate(lc.SERVO_IDS)
            )
            if arrived:
                break
            time.sleep(args.poll_interval)
        start, end = end, start

    sag = baseline - min_voltage
    print(f"Min voltage seen under repeated max-speed/accel motion: {min_voltage:.2f}V "
          f"(sag of {sag:.2f}V from idle baseline).")


def static_hold_test(driver, args, writer, plotter):
    print("\n=== 4. Static hold / jitter ===")
    target_steps = lc.move_joints(driver, lc.STANDING_POSE_DEGS, speed=args.speed, accel=args.accel)
    lc.wait_all_arrived(driver, target_steps, args.tolerance, args.timeout, args.poll_interval)

    print(f"Holding pose for {args.hold_duration:.0f}s...")
    positions_by_servo = {servo_id: [] for servo_id in lc.SERVO_IDS}
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.hold_duration:
        t = time.monotonic() - t0
        states = lc.read_all(driver)
        for servo_id, state in states.items():
            positions_by_servo[servo_id].append(state.position)
            log_row(writer, "static_hold", t, servo_id, state, plotter=plotter)
        time.sleep(args.poll_interval)

    for i, servo_id in enumerate(lc.SERVO_IDS):
        positions = positions_by_servo[servo_id]
        if len(positions) < 2:
            print(f"servo {servo_id}: not enough reads to analyze")
            continue
        jitter = statistics.pstdev(positions)
        drift = positions[-1] - positions[0]
        print(f"servo {servo_id}: jitter(stdev)={jitter:.2f} steps, drift={drift} steps "
              f"over {len(positions)} samples")


def main():
    parser = argparse.ArgumentParser(description="FL leg robustness bench test")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--joint-range", type=float, default=20,
                         help="All 3 joints sweep +/- this many degrees around the standing pose")
    parser.add_argument("--speed", type=int, default=1500)
    parser.add_argument("--accel", type=int, default=50)
    parser.add_argument("--tolerance", type=int, default=10)
    parser.add_argument("--timeout", type=float, default=3.0)
    parser.add_argument("--poll-interval", type=float, default=0.02)
    parser.add_argument("--endurance-duration", type=float, default=600, help="Seconds for the endurance phase")
    parser.add_argument("--stall-timeout", type=float, default=5.0)
    parser.add_argument("--load-threshold", type=int, default=500, help="Raw load magnitude considered 'blocked'")
    parser.add_argument("--max-draw-reps", type=int, default=20)
    parser.add_argument("--hold-duration", type=float, default=30.0)
    parser.add_argument("--csv", default="leg_robustness_results.csv")
    parser.add_argument("--skip", nargs="*", default=[],
                         choices=["endurance", "stall", "max_draw", "static_hold"],
                         help="Phases to skip")
    parser.add_argument("--no-plot", action="store_true", help="Disable live/summary plotting")
    parser.add_argument("--plot-refresh", type=float, default=0.5, help="Seconds between live plot redraws")
    parser.add_argument("--plot-save", default="leg_robustness_summary.png",
                         help="Where to save the final summary plot")
    args = parser.parse_args()

    driver = lc.make_driver(port=args.port, baud=args.baud)
    driver.open()
    plotter = None
    try:
        found = lc.ping_all(driver)
        missing = [s for s in lc.SERVO_IDS if s not in found]
        if missing:
            print(f"Servo(s) {missing} did not respond to ping. Check wiring/power and try again.")
            return 1
        print(f"Found servos: {found}")

        if not args.no_plot:
            plotter = LivePlotter.create(lc.SERVO_IDS, lc.JOINT_NAMES, refresh_interval=args.plot_refresh)

        csv_path = Path(args.csv)
        with csv_path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=FIELDNAMES)
            writer.writeheader()

            if "endurance" not in args.skip:
                endurance_cycling(driver, args, writer, plotter)
            if "stall" not in args.skip:
                stall_recovery_test(driver, args, writer, plotter)
            if "max_draw" not in args.skip:
                concurrent_max_draw_test(driver, args, writer, plotter)
            if "static_hold" not in args.skip:
                static_hold_test(driver, args, writer, plotter)

        print(f"\nResults written to {csv_path.resolve()}")

        if plotter is not None:
            print("Close the plot window to finish.")
            plotter.finalize(save_path=args.plot_save)

        return 0
    except KeyboardInterrupt:
        print("Interrupted.")
        return 1
    finally:
        print("Relaxing servo torque.")
        for servo_id in lc.SERVO_IDS:
            driver.sync_write_torque(servo_id, False)
        driver.close()


if __name__ == "__main__":
    sys.exit(main())
