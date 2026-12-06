#!/usr/bin/env python3
"""How much CPU do the camera, YOLO and the lidar map take on the Pi 5?

    python3 qbi_dev_tests/test_perception_load.py --predict       # the math
    python3 qbi_dev_tests/test_perception_load.py --run           # all of it, ~40 min
    python3 qbi_dev_tests/test_perception_load.py --run --plan ladder    # ~15 min
    python3 qbi_dev_tests/test_perception_load.py --report RUN_DIR
    python3 qbi_dev_tests/test_perception_load.py --serve         # live page, port 8080
    python3 qbi_dev_tests/test_perception_load.py --serve --tuned # same, the cheap setup

--camera auto uses the real camera when it works and otherwise replays a clip of
real people through the same pipeline (results say which). Nothing here moves
the robot: the gait loop is a dry run with no servo driver.

Each scenario runs in its own process so nothing carries over. Close anything
heavy first, or it is measured too.
"""

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

os.environ.setdefault("YOLO_OFFLINE", "true")       # no telemetry, no auto-pip
os.environ.setdefault("YOLO_AUTOINSTALL", "false")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_dev_tests.perception_load.prediction import DEPLOYED, as_markdown  # noqa: E402
from qbi_dev_tests.perception_load.scenarios import PLANS, TUNED  # noqa: E402

RUNS = Path(__file__).resolve().parent / "perception_runs"
SETTLE_S = 8.0          # after everything is up, before the clock starts
PAUSE_S = 4.0           # between scenarios
FOREIGN_LIMIT_PCT = 10.0    # other processes using more than this spoil a run
MAX_ATTEMPTS, RETRY_WAIT_S = 3, 60.0


def build_parser():
    p = argparse.ArgumentParser(
        description="Benchmark camera + YOLO + lidar on the Pi 5.",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    what = p.add_mutually_exclusive_group(required=True)
    what.add_argument("--predict", action="store_true", help="print the math")
    what.add_argument("--run", action="store_true", help="run the benchmark")
    what.add_argument("--report", metavar="RUN_DIR", help="rebuild charts and report")
    what.add_argument("--serve", action="store_true", help="live camera + map page")
    what.add_argument("--one", metavar="JSON", help=argparse.SUPPRESS)
    p.add_argument("--plan", choices=sorted(PLANS), default="all")
    p.add_argument("--camera", choices=("auto", "live", "replay"), default="auto")
    p.add_argument("--out", metavar="DIR", help="results folder (default: a new one)")
    p.add_argument("--seconds", type=float, help="override each scenario's length")
    p.add_argument("--tuned", action="store_true",
                   help="--serve with the cheap setup: 640x360, 15 fps, YOLO on 1 core")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--host", default="0.0.0.0", help="--serve bind address")
    return p


def _load_stack(cfg):
    """Import in the same order PersonDetector does. Ultralytics also pins
    OpenCV to one thread, so every scenario must have it loaded to compare."""
    if cfg.get("omp_threads"):      # only works if set before torch loads
        os.environ["OMP_NUM_THREADS"] = str(cfg["omp_threads"])
    if cfg.get("yolo_cores"):       # so does this: OpenMP sizes itself at import
        os.sched_setaffinity(0, set(cfg["yolo_cores"]))
    if cfg.get("cv2_first", True):  # what the behaviors do: camera module first
        import cv2  # noqa: F401
    import torch
    torch.set_num_threads(cfg.get("omp_threads") or cfg["yolo_threads"])
    import ultralytics  # noqa: F401


def run_one(spec, camera_mode):
    """One scenario, in this (fresh) process. Prints one line of JSON."""
    _load_stack(spec["cfg"])        # first: before anything else pulls in OpenMP
    from qbi_dev_tests.perception_load.cpu_probe import CpuProbe, temperature_c
    from qbi_dev_tests.perception_load.rig import PerceptionRig

    probe = CpuProbe()
    rig = PerceptionRig(spec["cfg"], spec["parts"], probe, camera_mode)
    try:
        rig.start()
        time.sleep(SETTLE_S)
        rig.reset_counters()
        before, temps = probe.snapshot(), []
        end = time.monotonic() + spec["seconds"]
        while time.monotonic() < end:
            time.sleep(min(1.0, max(end - time.monotonic(), 0.0)))
            temps.append(temperature_c())
        after = probe.snapshot()
        usage = probe.delta(before, after)
        result = {**spec, **usage, **rig.results(usage["seconds"]),
                  "temp_max_c": max(temps), "temp_mean_c": sum(temps) / len(temps),
                  "throttled": _throttled(), "rss_mb": _rss_mb()}
    finally:
        rig.stop()
    print("RESULT " + json.dumps(result), flush=True)
    return 0


def _throttled():
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True,
                             text=True, timeout=2).stdout
        return out.strip().split("=")[-1]
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def _rss_mb():
    for line in Path("/proc/self/status").read_text().splitlines():
        if line.startswith("VmRSS"):
            return int(line.split()[1]) / 1024
    return 0.0


def run_plan(args):
    out = Path(args.out) if args.out else RUNS / time.strftime("%Y%m%d_%H%M")
    out.mkdir(parents=True, exist_ok=True)
    (out / "prediction.md").write_text(as_markdown(DEPLOYED))
    plan = PLANS[args.plan]
    log = out / "results.jsonl"
    print(f"{len(plan)} scenarios -> {out}", flush=True)
    for i, spec in enumerate(plan, 1):
        if args.seconds:
            spec = {**spec, "seconds": args.seconds}
        label = f"[{i}/{len(plan)}] {spec['group']}: {spec['name']}"
        print(f"{time.strftime('%H:%M:%S')} {label}", flush=True)
        result = _clean_result(spec, args.camera)
        if result is None:
            continue
        with log.open("a") as f:
            f.write(json.dumps(result) + "\n")
        print(f"   system {result['system_pct']:6.1f}%  of 400  "
              f"{result['temp_max_c']:.0f} C  {result['mean_mhz']:.0f} MHz  "
              f"others {result['foreign_pct']:.1f}%", flush=True)
        time.sleep(PAUSE_S)
    print(f"done: {log}", flush=True)
    return 0


def _clean_result(spec, camera):
    """Run a scenario, and again if some other job was eating the CPU (the
    first full run lost half its sweeps to Ubuntu's automatic updates)."""
    result = None
    for attempt in range(MAX_ATTEMPTS):
        result = _run_child(spec, camera)
        if result is None or result["foreign_pct"] < FOREIGN_LIMIT_PCT:
            return result
        print(f"   spoiled by {result['foreign_top']}, retrying in "
              f"{RETRY_WAIT_S:.0f} s", flush=True)
        time.sleep(RETRY_WAIT_S)
    result["contaminated"] = True
    return result


def _run_child(spec, camera):
    try:
        done = subprocess.run(
            [sys.executable, __file__, "--one", json.dumps(spec), "--camera", camera],
            capture_output=True, text=True, timeout=spec["seconds"] + SETTLE_S + 180)
    except subprocess.TimeoutExpired:
        print("   FAILED: timed out", flush=True)
        return None
    lines = [l for l in done.stdout.splitlines() if l.startswith("RESULT ")]
    if not lines:
        print(f"   FAILED (exit {done.returncode}):\n{done.stderr[-1500:]}", flush=True)
        return None
    return json.loads(lines[-1][7:])


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.predict:
        print(as_markdown(DEPLOYED))
        return 0
    if args.one:
        return run_one(json.loads(args.one), args.camera)
    if args.run:
        return run_plan(args)
    if args.report:
        from qbi_dev_tests.perception_load.report import build_report
        print(build_report(Path(args.report)))
        return 0
    cfg = {**DEPLOYED, **TUNED} if args.tuned else DEPLOYED
    _load_stack(cfg)                # first: before anything else pulls in OpenMP
    from qbi_dev_tests.perception_load.live_view import serve
    return serve(cfg, args.camera, args.host, args.port, args.seconds)


if __name__ == "__main__":
    sys.exit(main())
