"""The live page: camera with YOLO boxes, next to the lidar map as it builds.

Open http://<pi>:8080/ in a browser. The map redraws at cfg["map_hz"]: 5 Hz is
every second lidar turn, smooth to watch at under 4% of one core. The page and
the terminal both show the CPU in use right now.
"""

import time

from .cpu_probe import CpuProbe, temperature_c
from .rig import PerceptionRig

PARTS = ("camera", "yolo", "lidar", "map", "stream")
REPORT_EVERY_S = 2.0


def serve(cfg, camera_mode, host, port, seconds=None):
    probe = CpuProbe()
    rig = PerceptionRig(cfg, PARTS, probe, camera_mode, port=port, host=host,
                        viewers=False)
    try:
        rig.start()
        rig.reset_counters()
        print(f"Camera: {rig.camera_source}. Open http://<this-pi>:{port}/ "
              "(Ctrl+C to stop)", flush=True)
        began = time.monotonic()
        before = probe.snapshot()
        while seconds is None or time.monotonic() - began < seconds:
            time.sleep(REPORT_EVERY_S)
            after = probe.snapshot()
            use = probe.delta(before, after)
            before = after
            yolo_hz = len(rig.inference_s) / use["seconds"]
            people = rig.people[-1] if rig.people else 0
            rig.reset_counters()
            rig.status = (f"CPU {use['system_pct'] / 4:.0f}% of Pi | "
                          f"YOLO {yolo_hz:.1f} Hz | {temperature_c():.0f} C")
            print(f"{rig.status} | people {people}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        rig.stop()
    return 0
