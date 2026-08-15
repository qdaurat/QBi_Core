#!/usr/bin/env python3
"""Drive the gait and live-plot every servo's effort against its position.

    python3 -m qbi_controller.run_controller_plot --hardware
    python3 -m qbi_controller.run_controller_plot --hardware --stride 0.5
    python3 -m qbi_controller.run_controller_plot --hardware --csv run.csv
    python3 -m qbi_controller.run_controller_plot --windows      # native windows

Four views, one per leg, three plots each (hip_aa / hip_fe / knee), showing
load on the vertical axis against joint angle on the horizontal. A joint
cycling through a gait traces a LOOP rather than a line: the load at a given
angle differs depending on whether the joint is loading or unloading, and
the area enclosed is the energy lost per cycle to friction, backlash and
gravity. A fat loop is a joint fighting something; a thin one is a joint
moving freely. Comparing the same joint across legs is the quickest way to
spot one that is mechanically worse than its siblings.

This is `run_controller --hardware` plus instrumentation -- same gait, same
IK, same 50Hz loop, same safety monitor. It has to own the loop rather than
attach to a separate run_controller process, because only one process can
hold the serial bus.

Headless by default (the Pi usually is), serving the four views to a browser
over one port. `--windows` opens real matplotlib windows instead, which
needs a display -- e.g. `ssh -X`.

TWO THINGS WORTH KNOWING ABOUT THE DATA

  Sampling. Reading a servo costs ~3ms, so reading all twelve every tick
  (36ms) would not fit the 20ms control period. This polls a few per tick in
  round-robin, giving each servo maybe 4-12 samples/second. That is below
  the gait frequency, but the gait is PERIODIC -- successive cycles sample
  different phases, so the loop fills in over several seconds the way an
  equivalent-time sampling scope builds a waveform. Give it ~10 seconds
  before reading much into a shape.

  Load sign. Present_Load is sign-magnitude: the sign is the direction the
  servo is pushing, not a magnitude. Plotted as reported.
"""

import argparse
import signal
import sys
import threading
import time
from collections import deque

import matplotlib

from qbi_hardware import qbi_robot_parameters as params
from .gait_engine import LEG_NAMES
from .run_controller import CONTROL_DT, CONTROL_HZ, RobotController

# Samples kept per servo. At ~8 samples/s this is a couple of minutes of
# history, enough to see a loop settle without the plot turning into a blob.
HISTORY = 400
# The most recent slice is drawn bold over the faint history, so the current
# pass is visible against everything that came before.
RECENT = 60


class EffortHistory:
    """Ring buffers of (angle, load) per servo, written by the control
    thread and read by the plotting thread."""

    def __init__(self, joint_count=12, size=HISTORY):
        self.size = size
        self.angles = [deque(maxlen=size) for _ in range(joint_count)]
        self.loads = [deque(maxlen=size) for _ in range(joint_count)]
        self.samples = 0
        self._lock = threading.Lock()

    def add(self, index, angle, load):
        with self._lock:
            self.angles[index].append(angle)
            self.loads[index].append(load)
            self.samples += 1

    def snapshot(self, index):
        """Copies, so the plot never iterates a deque being appended to."""
        with self._lock:
            return list(self.angles[index]), list(self.loads[index])

    @property
    def count(self):
        with self._lock:
            return self.samples


class InstrumentedController(RobotController):
    """RobotController that records (angle, load) as it polls.

    poll_one() already reads one servo per tick and the safety monitor
    consumes it; this additionally files the reading into the history and
    optionally polls extra servos per tick to fill the plots faster.
    """

    def __init__(self, *args, history=None, polls_per_tick=3, csv_writer=None,
                 **kwargs):
        super().__init__(*args, **kwargs)
        self.history = history
        self.polls_per_tick = max(1, polls_per_tick)
        self.csv_writer = csv_writer
        self.tick_times = deque(maxlen=500)

    def step(self, dt=CONTROL_DT):
        started = time.perf_counter()
        self._commanded = None
        angles = super().step(dt=dt)   # polls one servo -> on_servo_sample
        self._commanded = angles

        if self.driver is not None and angles is not None:
            # Extra reads beyond the base class's one, to fill the plots
            # faster. Routed through the same hook so the safety monitor sees
            # every sample too, not just the first.
            for _ in range(self.polls_per_tick - 1):
                self.on_servo_sample(*self.driver.poll_one())

        self.tick_times.append(time.perf_counter() - started)
        return angles

    def on_servo_sample(self, index, state):
        super().on_servo_sample(index, state)   # keeps the safety monitor fed
        if state is None or self.history is None:
            return
        measured = self.driver.steps_to_degrees(index, state.position)
        self.history.add(index, measured, state.load)
        if self.csv_writer is not None:
            commanded = getattr(self, "_commanded", None)
            self.csv_writer.writerow([
                f"{time.monotonic():.4f}", index, params.JOINT_NAMES[index],
                f"{measured:.2f}", state.load, state.temperature,
                f"{commanded[index]:.2f}" if commanded else "",
            ])

    @property
    def measured_hz(self):
        if len(self.tick_times) < 10:
            return 0.0
        return 1.0 / (sum(self.tick_times) / len(self.tick_times))


class EffortPlots:
    """Four figures, one per leg, three effort-vs-position axes each."""

    def __init__(self, history, windows=False):
        self.history = history
        self.windows = windows
        self.figures = {}
        self.axes = {}

        if not windows:
            # No display on this Pi; render offscreen and ship the pixels.
            matplotlib.use("Agg", force=True)
        import matplotlib.pyplot as plt
        self.plt = plt

        for leg, name in enumerate(LEG_NAMES):
            fig, axes = plt.subplots(1, 3, figsize=(11, 3.6))
            fig.canvas.manager.set_window_title(f"QBi {name} leg -- effort")
            fig.suptitle(f"{name} leg -- load vs angle", fontsize=11)
            for j, ax in enumerate(axes):
                index = leg * 3 + j
                ax.set_title(params.JOINT_NAMES[index], fontsize=9)
                ax.set_xlabel("angle (deg)", fontsize=8)
                ax.grid(alpha=0.25, linewidth=0.5)
                ax.tick_params(labelsize=7)
            axes[0].set_ylabel("load", fontsize=8)
            fig.tight_layout()
            self.figures[name] = fig
            self.axes[name] = axes

        if windows:
            plt.ion()
            plt.show(block=False)

    def redraw(self, leg_name):
        """Repaint one leg's three axes from the latest history."""
        leg = LEG_NAMES.index(leg_name)
        for j, ax in enumerate(self.axes[leg_name]):
            index = leg * 3 + j
            angles, loads = self.history.snapshot(index)
            title = params.JOINT_NAMES[index]

            ax.clear()
            ax.grid(alpha=0.25, linewidth=0.5)
            ax.set_xlabel("angle (deg)", fontsize=8)
            ax.tick_params(labelsize=7)

            if len(angles) < 2:
                ax.set_title(f"{title}  (waiting)", fontsize=9)
                continue

            # Whole history faint, most recent pass bold, current point marked:
            # the loop shape emerges from the history while the bold trace
            # shows where in the cycle the joint is right now.
            ax.plot(angles, loads, color="#4a7fb5", alpha=0.28, linewidth=0.8)
            ax.plot(angles[-RECENT:], loads[-RECENT:],
                    color="#e8703a", alpha=0.9, linewidth=1.3)
            ax.plot(angles[-1], loads[-1], "o", color="#e8703a", markersize=4)

            span = max(angles) - min(angles)
            ax.set_title(f"{title}   {span:.0f}deg span, "
                         f"|load| max {max(abs(v) for v in loads):.0f}",
                         fontsize=9)
        self.axes[leg_name][0].set_ylabel("load", fontsize=8)

    def as_image(self, leg_name):
        """Rendered figure as a BGR array, for the browser stream."""
        import numpy as np
        fig = self.figures[leg_name]
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())
        return buf[:, :, [2, 1, 0]].copy()   # RGBA -> BGR for cv2

    def flush_windows(self):
        self.plt.pause(0.001)

    def close(self):
        self.plt.close("all")


def build_parser():
    p = argparse.ArgumentParser(
        description="Run the gait while live-plotting servo effort.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--hardware", action="store_true",
                   help="drive the real servos (without it there is no "
                        "telemetry to plot)")
    p.add_argument("--gait", default="trot", choices=("trot", "walk", "bound"))
    p.add_argument("--stride", type=float, default=0.5, metavar="X",
                   help="open-loop forward speed -1..1 (default 0.5)")
    p.add_argument("--turn", type=float, default=0.0, metavar="X")
    p.add_argument("--duration", type=float, default=None, metavar="SEC")
    p.add_argument("--polls-per-tick", type=int, default=3, metavar="N",
                   help="servos read per 50Hz tick (default 3). Higher fills "
                        "the plots faster but eats the control budget: a read "
                        "costs ~3ms of the 20ms tick")
    p.add_argument("--plot-hz", type=float, default=3.0, metavar="HZ",
                   help="plot refresh rate (default 3). Rendering is far more "
                        "expensive than the control loop -- keep this low")
    p.add_argument("--windows", action="store_true",
                   help="native matplotlib windows instead of the browser "
                        "(needs a display, e.g. ssh -X)")
    p.add_argument("--port", type=int, default=8080, help="browser port")
    p.add_argument("--csv", metavar="FILE",
                   help="also log every sample for offline analysis")
    p.add_argument("--serial-port", default=params.SERIAL_PORT)
    p.add_argument("--no-imu", action="store_true")
    p.add_argument("--no-safety", action="store_true")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)

    if not args.hardware:
        print("Without --hardware there are no servos to read, so the plots "
              "would stay empty.\nRe-run with --hardware (hold the robot off "
              "the ground the first time).")
        return 1

    history = EffortHistory()

    csv_file = csv_writer = None
    if args.csv:
        import csv
        csv_file = open(args.csv, "w", newline="")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(["t", "index", "joint", "measured_deg", "load",
                             "temp_c", "commanded_deg"])

    imu = None
    if not args.no_imu:
        from qbi_imu.bno085 import BNO085
        imu = BNO085(verbose=False)
        if imu.available:
            imu.start()
        else:
            imu = None

    from qbi_hardware.servo_driver import ServoDriver
    driver = ServoDriver(port=args.serial_port, verbose=True)
    try:
        driver.open()
    except Exception as exc:
        print(f"Could not open the servo bus on {args.serial_port}: {exc}")
        if csv_file:
            csv_file.close()
        return 1

    monitor = None
    if not args.no_safety:
        from qbi_monitor.safety import SafetyMonitor
        monitor = SafetyMonitor(driver=driver, imu=imu, verbose=True)
        if not monitor.start():
            driver.close()
            return 2

    controller = InstrumentedController(
        driver=driver, joystick=None, imu=imu, monitor=monitor,
        gait=args.gait, history=history,
        polls_per_tick=args.polls_per_tick, csv_writer=csv_writer,
        verbose=False)
    controller.manual_stride = args.stride
    controller.manual_turn = args.turn
    controller.gait.set_stand(True)

    plots = EffortPlots(history, windows=args.windows)
    server = None
    if not args.windows:
        from qbi_vision.webstream import MJPEGServer
        server = MJPEGServer(port=args.port, title="QBi servo effort",
                             channels=LEG_NAMES)
        server.start()
        # Nothing renders until someone is watching, so force it on: the
        # plots are the entire point of this script.
        server._clients = 1
        print(f"\nPlots at  http://{_lan_ip()}:{args.port}/")
    else:
        print("\nShowing four native windows.")

    print(f"gait={args.gait} stride={args.stride} "
          f"polls/tick={args.polls_per_tick} plot={args.plot_hz:g}Hz")
    print("Ctrl+C to stop.\n")

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    # Control loop on its own thread: matplotlib rendering takes tens of
    # milliseconds and would blow the 20ms budget if it shared the loop.
    def drive():
        try:
            controller.run(duration=args.duration)
        finally:
            stop.set()

    worker = threading.Thread(target=drive, daemon=True)
    worker.start()

    period = 1.0 / args.plot_hz
    last_report = 0.0
    try:
        while not stop.wait(period):
            for name in LEG_NAMES:
                plots.redraw(name)
                if server is not None:
                    server.publish(plots.as_image(name), channel=name)
            if args.windows:
                plots.flush_windows()

            now = time.monotonic()
            if now - last_report > 5.0:
                last_report = now
                print(f"  {history.count:6d} samples | control loop "
                      f"{controller.measured_hz:5.1f}Hz "
                      f"(target {CONTROL_HZ:.0f})")
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        controller.running = False
        worker.join(timeout=3.0)
        controller.sit_and_stop()
        plots.close()
        if server:
            server.stop()
        if imu:
            imu.stop()
        driver.close(relax=not controller.relaxed)
        if csv_file:
            csv_file.close()
            print(f"\nwrote {args.csv}")

    print(f"\n{history.count} samples, control loop averaged "
          f"{controller.measured_hz:.1f}Hz")
    if controller.measured_hz < CONTROL_HZ * 0.9:
        print("  Loop ran slow -- lower --polls-per-tick or --plot-hz.")
    return 2 if controller.halted else 0


def _lan_ip():
    import socket
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "0.0.0.0"


if __name__ == "__main__":
    sys.exit(main())
