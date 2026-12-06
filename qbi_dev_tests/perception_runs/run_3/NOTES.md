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
