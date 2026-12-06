"""Turns a run's results.jsonl into three PNGs and REPORT.md."""

import json
import statistics as st
from pathlib import Path

from . import report_charts as charts
from .prediction import DEPLOYED, predict

PARTS = ("yolo", "camera", "stream", "map", "lidar", "control")


def load(run_dir):
    return [json.loads(l) for l in (Path(run_dir) / "results.jsonl").open()]


def components(row):
    """{part: % of a core}. YOLO's short-lived worker threads count as YOLO:
    they scale with its rate and vanish when it runs on one thread."""
    parts = {k: row["groups"].get(k, 0.0) for k in PARTS}
    parts["yolo"] += row["short_lived_pct"]
    parts["system"] = max(row["system_pct"] - sum(parts.values()), 0.0)
    return parts


def mean_parts(rows):
    all_parts = [components(r) for r in rows]
    return {k: st.mean(p[k] for p in all_parts) for k in all_parts[0]}


def _named(rows, name):
    return next(r for r in rows if r["name"] == name)


def _group(rows, group):
    return [r for r in rows if r["group"] == group]


def _build_charts(rows, out, shipped, tuned):
    measured, predicted = mean_parts(shipped), predict(DEPLOYED)
    predicted["system"] = predicted.pop("baseline")
    charts.predicted_vs_measured(
        [(charts.NAMES[k], predicted[k], measured[k])
         for k in ("yolo", "camera", "stream", "map", "system", "lidar", "control")],
        out / "01_predicted_vs_measured.png")
    steps = [(n, components(_named(rows, n))) for n in
             ("lidar", "lidar + map", "camera", "camera + YOLO",
              "camera + YOLO + lidar + map", "+ web stream")]
    steps += [("Full robot, as shipped", mean_parts(shipped)),
              ("Full robot, tuned", mean_parts(tuned))]
    charts.ladder(steps, out / "02_ladder.png")

    def cpu(group, note):
        return [(r["name"].replace(", ", "\n"), r["system_pct"], note(r))
                for r in _group(rows, group)]
    hz = lambda r: f"{r['system_pct']:.0f}%\n{r['yolo']['hz']:.1f} Hz"
    ms = lambda r: f"{r['system_pct']:.0f}%\n{r['yolo']['ms_p50']:.0f} ms"
    pct = lambda r: f"{r['system_pct']:.0f}%"
    size = [(r["name"], r["yolo"]["hz"], f"{r['yolo']['hz']:.1f} Hz")
            for r in _group(rows, "yolo_size")]
    charts.knobs([
        ("YOLO rate: CPU follows it", "system CPU, % of one core", cpu("yolo_rate", hz)),
        ("YOLO threads, at 8 Hz: one core is cheapest", "system CPU, % of one core",
         cpu("yolo_setup", ms)),
        ("YOLO input size, on one core", "detections per second", size),
        ("Capture size", "system CPU, % of one core", cpu("capture_size", pct)),
        ("Capture frame rate", "system CPU, % of one core", cpu("capture_fps", pct)),
        ("Lidar map rate", "system CPU, % of one core", cpu("map_rate", pct)),
    ], out / "03_knobs.png")
    return measured, predicted


def _markdown(rows, shipped, tuned, measured, predicted):
    totals = [r["system_pct"] for r in shipped]
    tuned_totals = [r["system_pct"] for r in tuned]
    total, tuned_total = st.mean(totals), st.mean(tuned_totals)
    pred_total = sum(predicted.values())
    source = next((r["camera_source"] for r in rows if r.get("camera_source")), "?")
    lines = ["# Camera + YOLO + lidar: CPU load on the Pi 5", "",
             f"Camera source: **{source}** (see caveats).", "",
             f"- Predicted: **{pred_total:.0f}%** of one core ({pred_total / 4:.0f}% of the Pi)",
             f"- Measured as shipped: **{total:.0f}%** ({total / 4:.0f}% of the Pi), "
             f"{min(totals):.0f} to {max(totals):.0f} over {len(totals)} runs",
             f"- Measured tuned: **{tuned_total:.0f}%** ({tuned_total / 4:.0f}% of the Pi), "
             f"{min(tuned_totals):.0f} to {max(tuned_totals):.0f} over {len(tuned_totals)} runs",
             "", "![predicted vs measured](01_predicted_vs_measured.png)", "",
             "| Component | Predicted | Measured | Measured / predicted |",
             "|---|---:|---:|---:|"]
    for key in ("yolo", "camera", "stream", "map", "system", "lidar", "control"):
        p, m = predicted[key], measured[key]
        lines.append(f"| {charts.NAMES[key]} | {p:.1f} | {m:.1f} | {m / p:.2f}x |")
    lines += ["", "![ladder](02_ladder.png)", "", "![knobs](03_knobs.png)", "",
              "| Run | System CPU | YOLO | Inference p50 | Gait p99 late | Gait worst | Missed |",
              "|---|---:|---:|---:|---:|---:|---:|"]
    for r in shipped + tuned:
        y, c = r["yolo"], r["control"]
        lines.append(f"| {r['name']} | {r['system_pct']:.0f}% | {y['hz']:.1f} Hz | "
                     f"{y['ms_p50']:.0f} ms | {c['late_p99_ms']:.1f} ms | "
                     f"{c['late_max_ms']:.1f} ms | {c['missed']} |")
    lines += ["", f"Peak temperature {max(r['temp_max_c'] for r in rows):.0f} C, "
              f"throttle flags {sorted({r['throttled'] for r in rows})}.", ""]
    return "\n".join(lines)


def build_report(run_dir):
    out = Path(run_dir)
    rows = load(out)
    shipped = [_named(rows, "full robot")] + _group(rows, "repeat_shipped")
    tuned = [_named(rows, "full robot, tuned")] + _group(rows, "repeat_tuned")
    measured, predicted = _build_charts(rows, out, shipped, tuned)
    text = _markdown(rows, shipped, tuned, measured, predicted)
    extra = out / "NOTES.md"
    if extra.exists():
        text += "\n" + extra.read_text()
    (out / "REPORT.md").write_text(text)
    return f"wrote {out / 'REPORT.md'} and 3 PNGs"
