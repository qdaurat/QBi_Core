# Camera + YOLO + lidar: CPU load on the Pi 5

Camera source: **replay** (see caveats).

- Predicted: **238%** of one core (59% of the Pi)
- Measured as shipped: **224%** (56% of the Pi), 214 to 228 over 4 runs
- Measured tuned: **100%** (25% of the Pi), 98 to 102 over 4 runs

![predicted vs measured](01_predicted_vs_measured.png)

| Component | Predicted | Measured | Measured / predicted |
|---|---:|---:|---:|
| YOLO | 191.6 | 149.4 | 0.78x |
| Camera | 20.1 | 48.0 | 2.38x |
| Web stream | 13.7 | 10.3 | 0.75x |
| Lidar map | 3.7 | 4.1 | 1.11x |
| OS + kernel | 3.0 | 7.9 | 2.62x |
| Lidar driver | 0.5 | 2.7 | 5.04x |
| 50 Hz gait | 5.0 | 1.3 | 0.26x |

![ladder](02_ladder.png)

![knobs](03_knobs.png)

| Run | System CPU | YOLO | Inference p50 | Gait p99 late | Gait worst | Missed |
|---|---:|---:|---:|---:|---:|---:|
| full robot | 214% | 8.0 Hz | 95 ms | 1.3 ms | 3.2 ms | 0 |
| full robot #2 | 228% | 8.0 Hz | 107 ms | 2.1 ms | 4.2 ms | 0 |
| full robot #3 | 224% | 8.0 Hz | 105 ms | 1.9 ms | 4.9 ms | 0 |
| full robot #4 | 228% | 8.0 Hz | 106 ms | 2.2 ms | 3.8 ms | 0 |
| full robot, tuned | 101% | 8.0 Hz | 105 ms | 0.2 ms | 0.6 ms | 0 |
| tuned #2 | 102% | 8.0 Hz | 106 ms | 0.2 ms | 0.7 ms | 0 |
| tuned #3 | 98% | 8.0 Hz | 103 ms | 0.2 ms | 0.9 ms | 0 |
| tuned #4 | 100% | 8.0 Hz | 104 ms | 0.1 ms | 0.7 ms | 0 |

Peak temperature 61 C, throttle flags ['0x0'].

## How this was measured

- 40 scenarios, each in a fresh process, 30-90 s measured after an 8 s settle.
- CPU comes from `/proc`: whole system, per thread (attributed to a component),
  and every other process, so a background job can be caught. A scenario where
  other processes used over 10% of a core is rerun. None were needed here.
- "% of one core" as in `top`: the whole Pi 5 is 400%.
- The prediction (`../00_prediction.md`) was written and checksummed before any
  timing, and the checksum still matches.
- "As shipped" is the repo's current setup: 1280x720 at 30 fps, YOLOv8n at 320 px,
  `torch.set_num_threads(2)`, 8 Hz. "Tuned" is 640x360 at 15 fps with YOLO limited
  to one thread on core 3 (`OMP_NUM_THREADS=1` and CPU affinity, set BEFORE torch
  is imported) and everything else on cores 0-2.

## Caveats

1. **The camera was not live.** The IMX708 does not answer on CAM1 (`failed to
   read chip id 708`), and Ubuntu's libcamera 0.2.0 has no Pi 5 (PiSP) pipeline.
   A clip of real people went through the same GStreamer conversion and `Camera`
   class instead. libcamera's own CPU is therefore NOT included; the prediction
   guessed about 8% of a core for it.
2. **The tuned setup's detection was only compared on that clip**: 78 of 78
   people, same count on 45 of 45 frames, median box overlap 0.97 against 720p.
3. **The gait loop is a dry run** of the real controller. The servo bus write is
   stood in for by a 4 ms sleep, the time measured earlier on the USB adapter.
4. **An unexplained high reading.** The first full run (`../run_1`) measured 264%
   for the as-shipped robot, with inference at about 147 ms instead of about
   105 ms. It did not come back in 10 later runs (207-236%, including an A/B test
   showing import order makes no difference). Treat 224% as typical, not a ceiling.
   The rest of `run_1` was spoiled by Ubuntu's automatic updates, which is why the
   contamination check exists.
5. **The map assumes the robot stays put.** There is no odometry, and the lidar's
   yaw on the robot (`LIDAR_YAW_OFFSET_DEG`) is not measured.
6. **NCNN was not tested.** It may well beat every number here, but installing it
   was outside what this run was cleared to do.
