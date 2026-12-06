"""What gets measured.

LADDER adds one component at a time, up to the full robot: that shows what each
part costs on its own and whether they cost more together.

SWEEPS turn one knob at a time. Those are the numbers you can act on. The YOLO
ones keep the 50 Hz loop running, because a setting that saves CPU but makes
the gait stutter is not a saving.

Why "omp_threads" and "yolo_cores" exist: torch.set_num_threads() does NOT limit
YOLO on this build (asking for 1, 2, 3 or 4 all use about 3 cores). What really
limits it is OMP_NUM_THREADS before torch is imported, plus CPU affinity.
"""

from .prediction import DEPLOYED

PERCEPTION = ("camera", "yolo", "lidar", "map")
FULL = PERCEPTION + ("stream", "control")
SWEEP_PARTS = PERCEPTION + ("control",)
FREE_RUN_HZ = 30.0             # above anything YOLO can reach, so it is uncapped

ONE_CORE = {"omp_threads": 1, "yolo_cores": [3]}
TWO_CORES = {"omp_threads": 2, "yolo_cores": [2, 3]}
THREE_CORES = {"omp_threads": 3, "yolo_cores": [1, 2, 3]}

# The cheapest setup that should see the same people: YOLO only ever looks at
# 320 px, so a 640x360 capture loses nothing, and 15 fps is still twice what
# the detector consumes.
TUNED = {**ONE_CORE, "width": 640, "height": 360, "fps": 15}


def scenario(name, group, parts, seconds=30, **cfg):
    return {"name": name, "group": group, "parts": list(parts),
            "seconds": seconds, "cfg": {**DEPLOYED, **cfg}}


LADDER = [
    scenario("idle", "ladder", (), 60),
    scenario("lidar", "ladder", ("lidar",), 60),
    scenario("lidar + map", "ladder", ("lidar", "map"), 60),
    scenario("camera", "ladder", ("camera",), 60),
    scenario("camera + YOLO", "ladder", ("camera", "yolo"), 60),
    scenario("camera + YOLO + lidar + map", "ladder", PERCEPTION, 60),
    scenario("+ web stream", "ladder", PERCEPTION + ("stream",), 60),
    scenario("full robot", "ladder", FULL, 90),
    scenario("full robot, tuned", "tuned", FULL, 90, **TUNED),
    scenario("idle (again)", "ladder", (), 60),
]

# The shipped YOLO setup is bimodal: the same config can land on quite different
# CPU from one process to the next. One sample of it would be a coin toss.
REPEATS = [scenario(f"full robot #{i}", "repeat_shipped", FULL, 60) for i in (2, 3, 4)] + [
    scenario(f"tuned #{i}", "repeat_tuned", FULL, 60, **TUNED) for i in (2, 3, 4)]

SWEEPS = (
    [scenario(f"{hz:g} Hz", "yolo_rate", SWEEP_PARTS, yolo_hz=float(hz))
     for hz in (2, 4, 6, 8)]
    + [scenario("uncapped", "yolo_rate", SWEEP_PARTS, yolo_hz=FREE_RUN_HZ)]
    + [scenario(name, "yolo_setup", SWEEP_PARTS, **setup) for name, setup in (
        ("as shipped", {}), ("1 thread, 1 core", ONE_CORE),
        ("2 threads, 2 cores", TWO_CORES), ("3 threads, 3 cores", THREE_CORES))]
    + [scenario(f"{px} px", "yolo_size", SWEEP_PARTS, imgsz=px,
                yolo_hz=FREE_RUN_HZ, **ONE_CORE)
       for px in (192, 256, 320, 416, 640)]
    + [scenario(f"{w}x{h}", "capture_size", ("camera", "yolo", "control"),
                width=w, height=h) for w, h in ((640, 360), (960, 540), (1280, 720))]
    + [scenario(f"{fps} fps", "capture_fps", ("camera", "yolo", "control"), fps=fps)
       for fps in (10, 15, 30)]
    + [scenario(f"{hz:g} Hz", "map_rate", ("lidar", "map", "stream"), map_hz=float(hz))
       for hz in (1, 2, 5, 10)]
)

# The whole robot as --hardware would run it, servos dry (dry_bus.py): what
# can the Pi 5 carry with camera, YOLO, lidar + map, web stream, IMU and the
# 50 Hz loop driving 12 servos' worth of bus traffic, all at once?
ROBOT = (FULL[:-1] + ("imu", "servos"))
ROBOT_LADDER = [
    scenario("idle", "robot", (), 30),
    scenario("IMU", "robot", ("imu",), 30),
    scenario("12 servos, dry bus + safety", "robot", ("servos",), 30),
    scenario("IMU + 12 servos", "robot", ("imu", "servos"), 30),
    scenario("perception + stream", "robot", PERCEPTION + ("stream",), 60),
    scenario("whole robot", "robot", ROBOT, 120),
    scenario("whole robot, tuned", "robot", ROBOT, 120, **TUNED),
    scenario("idle (again)", "robot", (), 30),
]

PLANS = {"ladder": LADDER, "robot": ROBOT_LADDER, "sweeps": SWEEPS, "repeats": REPEATS,
         "all": LADDER + REPEATS + SWEEPS}
