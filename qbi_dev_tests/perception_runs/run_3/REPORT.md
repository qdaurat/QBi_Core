# Camera + YOLO + lidar: CPU load on the Pi 5

Camera source: **live** (see caveats).

- Predicted: **238%** of one core (59% of the Pi)
- Measured as shipped: **285%** (71% of the Pi), 279 to 293 over 4 runs
- Measured tuned: **110%** (27% of the Pi), 108 to 113 over 4 runs

![predicted vs measured](01_predicted_vs_measured.png)

| Component | Predicted | Measured | Measured / predicted |
|---|---:|---:|---:|
| YOLO | 191.6 | 150.9 | 0.79x |
| Camera | 20.1 | 111.6 | 5.54x |
| Web stream | 13.7 | 6.7 | 0.49x |
| Lidar map | 3.7 | 3.3 | 0.89x |
| OS + kernel | 3.0 | 8.6 | 2.87x |
| Lidar driver | 0.5 | 2.6 | 4.80x |
| 50 Hz gait | 5.0 | 1.3 | 0.27x |

![ladder](02_ladder.png)

![knobs](03_knobs.png)

| Run | System CPU | YOLO | Inference p50 | Gait p99 late | Gait worst | Missed |
|---|---:|---:|---:|---:|---:|---:|
| full robot | 279% | 7.4 Hz | 127 ms | 2.6 ms | 5.2 ms | 0 |
| full robot #2 | 279% | 7.5 Hz | 128 ms | 2.9 ms | 6.1 ms | 0 |
| full robot #3 | 293% | 6.7 Hz | 146 ms | 3.0 ms | 5.8 ms | 0 |
| full robot #4 | 289% | 6.8 Hz | 141 ms | 3.0 ms | 6.9 ms | 0 |
| full robot, tuned | 113% | 8.0 Hz | 110 ms | 0.2 ms | 1.5 ms | 0 |
| tuned #2 | 108% | 8.0 Hz | 109 ms | 0.2 ms | 0.8 ms | 0 |
| tuned #3 | 109% | 8.0 Hz | 110 ms | 0.2 ms | 1.6 ms | 0 |
| tuned #4 | 109% | 8.0 Hz | 110 ms | 0.2 ms | 1.1 ms | 0 |

Peak temperature 62 C, throttle flags ['0x0'].

## How this was measured

- Same 40 scenarios and method as `../run_2`, but with the **real IMX708 on CAM0**
  instead of a replayed clip. libcamera's own CPU is therefore included.
- libcamera is Raspberry Pi's `v0.8.0+rpt20261104`, built from source and installed
  in `~/.local/libcamera`. Run `source ~/.local/libcamera/env.sh` first, because
  Ubuntu's libcamera 0.2.0 cannot drive a Pi 5 camera.
- "As shipped" is 1280x720 at 30 fps, YOLOv8n at 320 px, `torch.set_num_threads(2)`,
  8 Hz. "Tuned" is 640x360 at 15 fps with YOLO limited to one thread on core 3 and
  everything else on cores 0-2.
- No scenario was contaminated (other processes peaked at 3.5% of a core), nothing
  throttled, the peak was 62 C, and the gait missed 0 deadlines in every scenario.

## What changed from the replay run

| Full robot | Replay (`run_2`) | Live camera (`run_3`) |
|---|---:|---:|
| As shipped | 224% | **285%** |
| Tuned | 100% | **110%** |
| YOLO rate, as shipped | 8.0 Hz | **6.7-7.5 Hz** |
| YOLO rate, tuned | 8.0 Hz | 8.0 Hz |

The as-shipped setup no longer holds its 8 Hz target on the live camera. The tuned
setup does.

## Caveats

1. **Nobody was in view.** The camera was facing close-up objects, so YOLO found 0
   people in every scenario. These numbers are CPU load only: person detection has
   not been tested on live images, and the 78-of-78 check in `run_2` used the clip.
2. **The 270 degree rotation is not confirmed.** The scene had no clear "up".
3. **The lidar's view was partly blocked**, so the map knew 1.1-3.5% of its grid
   against 4.0% in `run_2`. The map may cost slightly more in an open room. It is
   about 3% of one core here, so this cannot change the conclusion.
4. **The gait loop is a dry run** of the real controller. The servo bus write is
   stood in for by a 4 ms sleep.
5. **NCNN was not tested.**
