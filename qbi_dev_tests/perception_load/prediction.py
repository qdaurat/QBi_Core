"""The math, done BEFORE measuring: how much CPU should all of this cost?

Every input below is a spec, a count, or a guess labelled as one. Nothing here
was tuned after seeing a benchmark; the report compares against this as written.

Units: "% of one core", the way top shows it, so the whole Pi 5 is 400%.
"""

CORES = 4
CLOCK_HZ = 2.4e9

# What the robot would actually run.
DEPLOYED = {"width": 1280, "height": 720, "fps": 30, "rotate": 270,
            "imgsz": 320, "yolo_threads": 2, "yolo_hz": 8.0,
            "map_hz": 5.0, "stream_fps": 8.0, "control_hz": 50.0}

# -- YOLOv8n ---------------------------------------------------------------
GFLOPS_AT_320 = 2.21           # counted from the model graph (thop)
NEON_MAC_PER_CYCLE = 8         # Cortex-A76: 2 x 128-bit FMLA = 8 float MACs/cycle
FRAMEWORK_EFFICIENCY = 0.25    # GUESS: share of that peak PyTorch reaches on ARM
YOLO_PRE_POST_MS = 8.0         # GUESS: resize, tensor, NMS, on one thread
FRAME_HANDOFF_PCT = 1.0        # GUESS: frame copy + 2 ms polling in read_new()

# -- camera (per 720p frame) -----------------------------------------------
CONVERT_GB_S = 1.2             # GUESS: NV12 -> BGR in videoconvert, single thread
MEMCPY_GB_S = 4.0              # GUESS: plain copy on the Pi 5
ROTATE_CYCLES_PER_PX = 8       # GUESS: 90-degree turn is cache-unfriendly
PYTHON_FRAME_MS = 0.3          # GUESS: GIL, lock, bookkeeping per frame
LIBCAMERA_PCT = 8.0            # GUESS: libcamera + IPA. NOT in the stand-in.

# -- lidar -----------------------------------------------------------------
LIDAR_SAMPLES_S = 5000         # C1 spec
CAPSULE_BYTES, CAPSULE_SAMPLES = 84, 40    # SDK wire format
USB_PACKET_BYTES = 64          # USB full speed bulk
USB_PACKET_COST_US = 15        # GUESS: kernel, per packet
READER_WAKE_HZ = 33            # the driver's read timer
READER_WAKE_US = 60            # GUESS: wake + read() + numpy decode
TURN_ASSEMBLY_US = 100         # GUESS: per revolution, at 10 Hz

# -- map and web stream ----------------------------------------------------
MAP_INTEGRATE_MS = 1.5         # GUESS: ~500 beams, ~60 cells each, vectorised
MAP_DRAW_MS = 2.0              # GUESS
JPEG_MPX_S = 60.0              # GUESS: libjpeg-turbo, one A76 core
MAP_PX = 480
ANNOTATE_MS, HTTP_MS = 1.5, 0.3    # GUESS: draw boxes; socket write

# -- 50 Hz gait + IK in pure Python ----------------------------------------
CONTROL_TICK_MS = 1.0          # GUESS

BASELINE_PCT = 3.0             # GUESS: Ubuntu idling, plus the sampler


def yolo_timing(cfg=DEPLOYED):
    """(CPU ms per frame, wall ms per frame) for one inference."""
    macs = GFLOPS_AT_320 * (cfg["imgsz"] / 320) ** 2 / 2 * 1e9
    peak = NEON_MAC_PER_CYCLE * CLOCK_HZ
    cpu_ms = macs / (peak * FRAMEWORK_EFFICIENCY) * 1e3
    return cpu_ms + YOLO_PRE_POST_MS, cpu_ms / cfg["yolo_threads"] + YOLO_PRE_POST_MS


def camera_frame_ms(cfg=DEPLOYED):
    px = cfg["width"] * cfg["height"]
    bgr = px * 3
    convert = bgr / (CONVERT_GB_S * 1e9) * 1e3
    copy = bgr / (MEMCPY_GB_S * 1e9) * 1e3
    rotate = px * ROTATE_CYCLES_PER_PX / CLOCK_HZ * 1e3
    source = px * 1.5 / (MEMCPY_GB_S * 1e9) * 1e3     # the stand-in's file read
    return convert + copy + rotate + source + PYTHON_FRAME_MS


def predict(cfg=DEPLOYED):
    """{component: % of one core}."""
    cpu_ms, wall_ms = yolo_timing(cfg)
    rate = min(cfg["yolo_hz"], 1e3 / wall_ms)
    bytes_s = LIDAR_SAMPLES_S / CAPSULE_SAMPLES * CAPSULE_BYTES
    lidar_us_s = (bytes_s / USB_PACKET_BYTES * USB_PACKET_COST_US
                  + READER_WAKE_HZ * READER_WAKE_US + 10 * TURN_ASSEMBLY_US)
    map_jpeg_ms = MAP_PX ** 2 / (JPEG_MPX_S * 1e6) * 1e3
    cam_jpeg_ms = cfg["width"] * cfg["height"] / (JPEG_MPX_S * 1e6) * 1e3
    return {
        "baseline": BASELINE_PCT,
        "lidar": lidar_us_s / 1e6 * 100,
        "map": cfg["map_hz"] * (MAP_INTEGRATE_MS + MAP_DRAW_MS + map_jpeg_ms) / 10,
        "camera": camera_frame_ms(cfg) * cfg["fps"] / 10,
        "yolo": rate * cpu_ms / 10 + FRAME_HANDOFF_PCT,
        "stream": cfg["stream_fps"] * (ANNOTATE_MS + cam_jpeg_ms + HTTP_MS) / 10,
        "control": cfg["control_hz"] * CONTROL_TICK_MS / 10,
    }


def as_markdown(cfg=DEPLOYED):
    p = predict(cfg)
    cpu_ms, wall_ms = yolo_timing(cfg)
    work = sum(v for k, v in p.items() if k != "baseline")
    total = work + p["baseline"]
    lines = ["# Prediction (written before any benchmark ran)", "",
             f"Config: {cfg['width']}x{cfg['height']} @ {cfg['fps']} fps, YOLOv8n "
             f"@ {cfg['imgsz']} px on {cfg['yolo_threads']} threads capped at "
             f"{cfg['yolo_hz']:g} Hz, lidar map {cfg['map_hz']:g} Hz, web stream "
             f"{cfg['stream_fps']:g} fps, gait {cfg['control_hz']:g} Hz.", "",
             "| Component | % of one core |", "|---|---:|"]
    lines += [f"| {k} | {v:.1f} |" for k, v in p.items()]
    lines += [f"| **Total** | **{total:.0f}** |", "",
              f"**Expected: {total:.0f}% of one core = {total / CORES:.0f}% of the "
              f"whole Pi ({total / 100:.1f} of {CORES} cores).**",
              f"With the real camera, add about {LIBCAMERA_PCT:g}% of a core for "
              "libcamera, which the stand-in source does not include.", "",
              f"YOLO: {cpu_ms:.0f} ms of CPU and {wall_ms:.0f} ms of wall time per "
              f"frame, so it just about holds {cfg['yolo_hz']:g} Hz.",
              "50 Hz gait loop: 0 missed deadlines, wake-up lateness p99 under "
              "6 ms (Python's GIL hands over every 5 ms).", ""]
    return "\n".join(lines)


if __name__ == "__main__":
    print(as_markdown())
