#!/usr/bin/env python3
"""Pi 5 thermal soak: idle, stress every core, cool down -- logging CPU
temperature, fan speed and clock once a second, then plotting it.

Built to answer one question: is the cutout above the fan worth having?
Run it once per configuration, starting from the same temperature, then
compare the two:

    python3 qbi_dev_tests/test_thermal.py --label open --start-below 50
    python3 qbi_dev_tests/test_thermal.py --label closed --start-below 50
    python3 qbi_dev_tests/test_thermal.py --compare qbi_dev_tests/thermal_runs/*.csv

Each run writes <date>_<time>_<label>.csv and .png to qbi_dev_tests/thermal_runs/.
Default: 1 min idle + 12 min stress + 2 min cooldown = 15 min.

Read the FAN, not just the temperature. The Pi 5 fan steps up as the chip
heats (at ~50 / 60 / 67.5 / 75 C), so a worse enclosure can show up as the
same temperature with a fan working harder. A clock under 2400 MHz while
stressed means the chip is throttling (it starts at 85 C).

Needs: sudo apt install python3-matplotlib stress-ng
Nothing else should be running (eyes, gait, YOLO), or runs aren't comparable.
"""

import argparse
import csv
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

RESULTS = Path(__file__).resolve().parent / "thermal_runs"
TEMP = Path("/sys/class/thermal/thermal_zone0/temp")
CLOCK = Path("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq")
FIELDS = ["t_s", "phase", "temp_c", "clock_mhz", "fan_rpm", "fan_pwm"]
STRESS = ["stress-ng", "--cpu", "0", "--cpu-method", "matrixprod", "--quiet"]
THROTTLE_C = 85.0
STEADY_S = 120       # "steady state" = mean over the last 2 min of stress

COLORS = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]   # fixed order, CVD-safe
STYLES = ["-", "--", "-.", ":"]                          # so colour is never alone
INK, MUTED, GRID, SURFACE = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"


def build_parser():
    p = argparse.ArgumentParser(
        description="Stress the Pi 5 and log/plot its temperature.",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    p.add_argument("--label", default="run",
                   help='what this run is, e.g. "open" or "closed"')
    p.add_argument("--idle", type=float, default=60, metavar="SEC")
    p.add_argument("--stress", type=float, default=720, metavar="SEC")
    p.add_argument("--cool", type=float, default=120, metavar="SEC")
    p.add_argument("--start-below", type=float, metavar="C",
                   help="first wait until the CPU is cooler than this")
    p.add_argument("--compare", nargs="+", metavar="CSV",
                   help="plot recorded runs together instead of recording")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.compare:
        runs = [(_label_of(p), load(p)) for p in args.compare]
        png = RESULTS / ("compare_" + "_vs_".join(l for l, _ in runs) + ".png")
        _print_table(runs)
        plot(runs, png)
        print(f"wrote {png}")
        return 0
    if not shutil.which("stress-ng"):
        print("stress-ng is missing: sudo apt install stress-ng")
        return 1
    return record(args)


# -- recording ---------------------------------------------------------------

def record(args):
    fan = _fan_dir()
    if args.start_below:
        _wait_below(args.start_below)
    RESULTS.mkdir(exist_ok=True)
    stem = RESULTS / f"{time.strftime('%Y%m%d_%H%M')}_{args.label}"
    phases = [("idle", args.idle), ("stress", args.stress), ("cooldown", args.cool)]
    total = sum(s for _, s in phases)
    print(f"{args.label}: {total / 60:.0f} min, load average now "
          f"{os.getloadavg()[0]:.2f} (should be near 0). Ctrl+C stops early.")

    stress, t0 = None, time.monotonic()
    next_tick, count = t0, 0
    try:
        with open(stem.with_suffix(".csv"), "w", newline="") as f:
            out = csv.DictWriter(f, FIELDS)
            out.writeheader()
            for phase, seconds in phases:
                if phase == "stress":
                    stress = subprocess.Popen(STRESS + ["--timeout", f"{seconds:.0f}s"])
                elif stress:
                    _stop(stress)
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    row = {"t_s": round(time.monotonic() - t0, 1), "phase": phase,
                           **_sample(fan)}
                    out.writerow(row)
                    f.flush()
                    if count % 15 == 0:
                        _status(row)
                    count += 1
                    next_tick += 1.0
                    time.sleep(max(next_tick - time.monotonic(), 0.0))
    except KeyboardInterrupt:
        print("\nstopped early -- plotting what was recorded")
    finally:
        if stress:
            _stop(stress)

    rows = load(stem.with_suffix(".csv"))
    _print_table([(args.label, rows)])
    plot([(args.label, rows)], stem.with_suffix(".png"))
    print(f"wrote {stem}.csv and .png")
    return 0


def _sample(fan):
    return {"temp_c": _read(TEMP, 1000), "clock_mhz": _read(CLOCK, 1000),
            "fan_rpm": _read(fan / "fan1_input") if fan else None,
            "fan_pwm": _read(fan / "pwm1") if fan else None}


def _read(path, scale=1.0):
    try:
        return int(path.read_text()) / scale
    except (OSError, ValueError):
        return None


def _fan_dir():
    """The Pi 5 fan's hwmon folder. Its number changes between boots."""
    for d in Path("/sys/class/hwmon").glob("hwmon*"):
        if (d / "name").read_text().strip() == "pwmfan":
            return d
    print("no fan found -- logging temperature and clock only")
    return None


def _wait_below(limit):
    while (now := _read(TEMP, 1000)) > limit:
        print(f"\r  waiting to cool below {limit:g} C (now {now:.1f} C) ",
              end="", flush=True)
        time.sleep(5)
    print()


def _status(row):
    m, s = divmod(int(row["t_s"]), 60)
    print(f"  {m:2d}:{s:02d}  {row['phase']:<8} {row['temp_c']:5.1f} C"
          f"  fan {row['fan_rpm'] or 0:5.0f} rpm  {row['clock_mhz']:4.0f} MHz")


def _stop(proc):
    if proc.poll() is None:
        proc.terminate()
    proc.wait()


# -- reading back and summarising --------------------------------------------

def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        for key in FIELDS:
            if key != "phase":
                row[key] = float(row[key]) if row[key] else math.nan
    return rows


def summarize(rows):
    def mean(values):
        values = [v for v in values if not math.isnan(v)]
        return sum(values) / len(values) if values else math.nan

    idle = [r for r in rows if r["phase"] == "idle"]
    stress = [r for r in rows if r["phase"] == "stress"] or rows
    end = stress[-1]["t_s"]
    tail = [r for r in stress if r["t_s"] > end - STEADY_S]
    after = [r for r in rows if r["phase"] == "cooldown" and r["t_s"] <= end + 60]
    # The first second or so of stress catches the clock before the governor
    # has ramped it up -- a 1500 MHz reading there is not throttling.
    loaded = [r for r in stress if r["t_s"] >= stress[0]["t_s"] + 5] or stress
    s = {"idle": mean(r["temp_c"] for r in idle),
         "steady": mean(r["temp_c"] for r in tail),
         "peak": max(r["temp_c"] for r in stress),
         "fan": mean(r["fan_rpm"] for r in tail),
         "clock": min(r["clock_mhz"] for r in loaded),
         "drop": stress[-1]["temp_c"] - after[-1]["temp_c"] if after else math.nan}
    s["rise"] = s["steady"] - s["idle"]
    return s


def _label_of(path):
    """20261114_2250_open.csv -> "open"."""
    return Path(path).stem.split("_", 2)[-1]


def _print_table(runs):
    print(f"\n{'run':<10}{'idle C':>8}{'steady C':>10}{'rise C':>8}{'peak C':>8}"
          f"{'fan rpm':>9}{'min MHz':>9}{'-C in 60s':>11}")
    for label, rows in runs:
        s = summarize(rows)
        print(f"{label:<10}{s['idle']:8.1f}{s['steady']:10.1f}{s['rise']:8.1f}"
              f"{s['peak']:8.1f}{s['fan']:9.0f}{s['clock']:9.0f}{s['drop']:11.1f}")
    print(f"(steady = last {STEADY_S // 60} min of stress; "
          "-C in 60s = how fast it cools once the load stops)\n")


# -- plotting -----------------------------------------------------------------

def plot(runs, png):
    """One run, or several overlaid. Separate panels, never two y-axes."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    panels = [("temp_c", "CPU temperature (°C)"), ("fan_rpm", "Fan (RPM)"),
              ("clock_mhz", "CPU clock (MHz)")]
    if len(runs) > 1:     # ambient can differ between runs: compare the rise too
        panels.insert(1, ("rise", "Rise over idle (°C)"))
    fig, axes = plt.subplots(
        len(panels), 1, sharex=True, figsize=(10, 1.9 * len(panels) + 2.2),
        gridspec_kw={"height_ratios": [2.2] + [1] * (len(panels) - 1)},
        facecolor=SURFACE, layout="constrained")

    ends = []
    for i, (label, rows) in enumerate(runs):
        s = summarize(rows)
        t = [r["t_s"] / 60 for r in rows]
        name = (f"{label}: idle {s['idle']:.1f} → steady {s['steady']:.1f} °C "
                f"(+{s['rise']:.1f}), fan {s['fan']:.0f} rpm")
        for ax, (key, _) in zip(axes, panels):
            y = [r["temp_c"] - s["idle"] if key == "rise" else r[key] for r in rows]
            ax.plot(t, y, color=COLORS[i % 4], ls=STYLES[i % 4], lw=1.6,
                    label=name)
        ends.append((rows[-1]["temp_c"], t[-1], label))
    if len(runs) > 1:     # direct labels at the line ends, pushed apart
        lo, hi = axes[0].get_ylim()
        last = -math.inf
        for y, x, label in sorted(ends):
            last = max(y, last + (hi - lo) * 0.045)
            axes[0].annotate(label, (x, last), xytext=(6, 0), va="center",
                             textcoords="offset points", color=MUTED, fontsize=9)

    stress = [r["t_s"] / 60 for r in runs[0][1] if r["phase"] == "stress"]
    for ax, (_, title) in zip(axes, panels):
        if stress:
            ax.axvspan(stress[0], stress[-1], color=GRID, alpha=0.6, lw=0)
        ax.set_ylabel(title, color=MUTED, fontsize=9)
        ax.set_facecolor(SURFACE)
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.tick_params(colors=MUTED, labelsize=8, length=0)
        for side, spine in ax.spines.items():
            spine.set_visible(side == "bottom")
            spine.set_color(GRID)
    top = axes[0]
    top.axhline(THROTTLE_C, color=MUTED, ls=":", lw=1)
    top.text(0, THROTTLE_C, " throttles at 85 °C", color=MUTED, fontsize=8,
             va="bottom")
    if stress:
        top.text((stress[0] + stress[-1]) / 2, THROTTLE_C, "stress-ng, all 4 cores",
                 color=MUTED, fontsize=8, ha="center", va="bottom")
    axes[-1].set_xlabel("minutes", color=MUTED, fontsize=9)

    if len(runs) == 1:
        s = summarize(runs[0][1])
        top.set_title(f"Pi 5 thermal soak — {runs[0][0]}", loc="left",
                      color=INK, fontsize=12)
        top.text(0, 1.02, f"idle {s['idle']:.1f} °C, steady {s['steady']:.1f} °C "
                 f"(+{s['rise']:.1f}), peak {s['peak']:.1f} °C, fan "
                 f"{s['fan']:.0f} rpm, min clock {s['clock']:.0f} MHz",
                 transform=top.transAxes, color=MUTED, fontsize=9, va="bottom")
        top.title.set_position((0, 1.09))
    else:
        top.set_title("Pi 5 thermal soak — " + " vs ".join(l for l, _ in runs),
                      loc="left", color=INK, fontsize=12)
        top.legend(loc="lower right", frameon=False, fontsize=8, labelcolor=MUTED)
    fig.savefig(png, dpi=130, facecolor=SURFACE)
    plt.close(fig)


if __name__ == "__main__":
    sys.exit(main())
