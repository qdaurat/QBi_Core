"""Where the CPU actually goes, read from /proc.

Three levels, because each one answers a different question:
  system   /proc/stat: everything on the Pi, kernel and USB interrupts included
  group    schedstat per thread: how much of it was YOLO, the lidar, ...
  viewers  helper processes that only exist to pull the web stream

"% of one core" throughout, like top: the whole Pi 5 is 400%.
"""

import os
import time
from pathlib import Path

CLK_TCK = os.sysconf("SC_CLK_TCK")
FREQ_STATS = Path("/sys/devices/system/cpu/cpufreq/policy0/stats/time_in_state")
TEMP = Path("/sys/class/thermal/thermal_zone0/temp")
PF_KTHREAD = 0x00200000


def thread_ids():
    return {int(tid) for tid in os.listdir("/proc/self/task")}


def _on_cpu_ns(path):
    try:
        return int(Path(path).read_text().split()[0])
    except (OSError, ValueError, IndexError):
        return None             # the thread or process has gone


def _read_stat():
    """Per core: (busy ticks, of which kernel ticks, total ticks)."""
    cores = []
    for line in Path("/proc/stat").read_text().splitlines():
        if line.startswith("cpu") and line[3].isdigit():
            user, nice, system, idle, iowait, irq, soft, steal = map(
                int, line.split()[1:9])
            total = user + nice + system + idle + iowait + irq + soft + steal
            cores.append((total - idle - iowait, system + irq + soft, total))
    return cores


def _read_freq():
    pairs = (line.split() for line in FREQ_STATS.read_text().splitlines())
    return {int(khz): int(ticks) for khz, ticks in pairs}


def temperature_c():
    return int(TEMP.read_text()) / 1000.0


def _stat_fields(pid):
    """(name, fields after the name) of /proc/<pid>/stat, or None if gone."""
    try:
        raw = Path(f"/proc/{pid}/stat").read_text()
    except OSError:
        return None
    return raw[raw.index("(") + 1:raw.rindex(")")], raw[raw.rindex(")") + 2:].split()


def _own_ticks():
    """This whole process, INCLUDING threads that have already exited."""
    fields = _stat_fields("self")[1]
    return int(fields[11]) + int(fields[12])


def _other_processes():
    """{pid: (name, ticks)} of every userspace process that is not this one.
    It is how a background job (apt, say) gets caught spoiling a measurement."""
    found = {}
    for entry in os.listdir("/proc"):
        if not entry.isdigit() or int(entry) == os.getpid():
            continue
        parsed = _stat_fields(entry)
        if parsed is None or int(parsed[1][6]) & PF_KTHREAD:
            continue
        found[int(entry)] = (parsed[0], sum(int(v) for v in parsed[1][11:15]))
    return found


class CpuProbe:
    def __init__(self):
        self.groups = {}        # tid -> group name
        self.viewers = []       # pids of stream-pulling helper processes

    def tag(self, tids, group):
        for tid in tids:
            self.groups.setdefault(tid, group)

    def snapshot(self):
        threads = {tid: _on_cpu_ns(f"/proc/self/task/{tid}/schedstat")
                   for tid in thread_ids()}
        viewers = {pid: _on_cpu_ns(f"/proc/{pid}/schedstat") for pid in self.viewers}
        return {"t": time.monotonic(), "stat": _read_stat(), "freq": _read_freq(),
                "threads": threads, "viewers": viewers, "own": _own_ticks(),
                "others": _other_processes()}

    def delta(self, a, b):
        """CPU use between two snapshots."""
        seconds = b["t"] - a["t"]
        cores = [(100.0 * (y[0] - x[0]) / max(y[2] - x[2], 1))
                 for x, y in zip(a["stat"], b["stat"])]
        kernel = sum(100.0 * (y[1] - x[1]) / max(y[2] - x[2], 1)
                     for x, y in zip(a["stat"], b["stat"]))

        groups = {}
        for tid, end in b["threads"].items():
            start = a["threads"].get(tid)
            if end is None or start is None:
                continue
            name = self.groups.get(tid, "other")
            groups[name] = groups.get(name, 0.0) + (end - start) / 1e7 / seconds

        viewers = sum((end - a["viewers"][pid]) / 1e7 / seconds
                      for pid, end in b["viewers"].items()
                      if end is not None and a["viewers"].get(pid) is not None)

        ticks = {khz: b["freq"][khz] - a["freq"].get(khz, 0) for khz in b["freq"]}
        spent = sum(ticks.values())
        mhz = sum(k * t for k, t in ticks.items()) / spent / 1000 if spent else 0.0

        own = (b["own"] - a["own"]) * 100.0 / CLK_TCK / seconds
        foreign = {}
        for pid, (name, end) in b["others"].items():
            if pid in self.viewers:
                continue
            used = (end - a["others"].get(pid, (name, end))[1]) * 100.0 / CLK_TCK / seconds
            foreign[name] = foreign.get(name, 0.0) + used
        top = sorted(foreign.items(), key=lambda kv: -kv[1])[:3]
        return {"seconds": seconds, "system_pct": sum(cores), "per_core_pct": cores,
                "kernel_pct": kernel, "groups": groups, "viewer_pct": viewers,
                "process_pct": sum(groups.values()), "mean_mhz": mhz,
                "own_total_pct": own,
                "short_lived_pct": max(own - sum(groups.values()), 0.0),
                "foreign_pct": sum(foreign.values()),
                "foreign_top": [(n, round(v, 1)) for n, v in top]}
