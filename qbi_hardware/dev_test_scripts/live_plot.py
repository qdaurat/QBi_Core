"""Live + summary telemetry plotting for the robustness bench test.

Optional: if matplotlib isn't installed, LivePlotter.create() returns None
and callers should just skip plotting rather than fail the whole test --
this shouldn't ever block a hardware run.
"""

import statistics
import time

try:
    import matplotlib.pyplot as plt
    HAVE_MATPLOTLIB = True
except ImportError:
    HAVE_MATPLOTLIB = False

CATEGORIES = [
    ("current", "Current (raw units)"),
    ("position", "Position (steps)"),
    ("temperature", "Temperature (C)"),
]


class LivePlotter:
    """Live time-series of current/position/temperature per servo, plus a
    final summary bar chart of each servo's average in each category.

    Redraws are throttled to refresh_interval seconds so this doesn't eat
    into the real-time budget of the test loop it's recording from.
    """

    @classmethod
    def create(cls, servo_ids, joint_names, refresh_interval=0.5):
        if not HAVE_MATPLOTLIB:
            print("matplotlib not installed -- skipping live plot (pip install matplotlib to enable it).")
            return None
        return cls(servo_ids, joint_names, refresh_interval)

    def __init__(self, servo_ids, joint_names, refresh_interval=0.5):
        self.servo_ids = servo_ids
        self.joint_names = joint_names
        self.refresh_interval = refresh_interval
        self._last_draw = 0.0
        self.data = {servo_id: {"t": [], "current": [], "position": [], "temperature": []} for servo_id in servo_ids}

        plt.ion()
        self.fig, self.axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        self.lines = {}
        for ax, (key, ylabel) in zip(self.axes, CATEGORIES):
            for servo_id, name in zip(servo_ids, joint_names):
                (line,) = ax.plot([], [], label=f"servo {servo_id} ({name})")
                self.lines[(key, servo_id)] = line
            ax.set_ylabel(ylabel)
            ax.legend(loc="upper right", fontsize=8)
        self.axes[-1].set_xlabel("time (s)")
        self.fig.suptitle("Live servo telemetry")
        self.fig.tight_layout()
        plt.pause(0.001)

    def record(self, t, servo_id, state):
        if servo_id not in self.data or state is None:
            return
        d = self.data[servo_id]
        d["t"].append(t)
        d["current"].append(state.current)
        d["position"].append(state.position)
        d["temperature"].append(state.temperature)

        now = time.monotonic()
        if now - self._last_draw < self.refresh_interval:
            return
        self._last_draw = now
        self._redraw()

    def _redraw(self):
        for key, _ylabel in CATEGORIES:
            for servo_id in self.servo_ids:
                d = self.data[servo_id]
                self.lines[(key, servo_id)].set_data(d["t"], d[key])
        for ax in self.axes:
            ax.relim()
            ax.autoscale_view()
        self.fig.canvas.draw_idle()
        plt.pause(0.001)

    def finalize(self, save_path=None, block=True):
        """Force a final redraw of the live plot, then show a second figure
        summarizing each servo's average value per category over the run."""
        self._redraw()

        fig2, axes2 = plt.subplots(1, 3, figsize=(12, 4))
        for ax, (key, ylabel) in zip(axes2, CATEGORIES):
            values = [
                statistics.mean(self.data[servo_id][key]) if self.data[servo_id][key] else 0.0
                for servo_id in self.servo_ids
            ]
            labels = [f"servo {servo_id}\n({name})" for servo_id, name in zip(self.servo_ids, self.joint_names)]
            ax.bar(labels, values)
            ax.set_ylabel(f"avg {ylabel}")
            ax.set_title(ylabel.split(" (")[0])
        fig2.suptitle("Average telemetry per servo, full run")
        fig2.tight_layout()

        if save_path:
            fig2.savefig(save_path)
            print(f"Saved summary plot to {save_path}")

        if block:
            plt.show(block=True)
        else:
            plt.pause(0.001)
