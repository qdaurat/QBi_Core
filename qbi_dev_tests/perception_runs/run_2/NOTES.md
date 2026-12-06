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
