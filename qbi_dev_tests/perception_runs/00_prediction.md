# Prediction (written before any benchmark ran)

Config: 1280x720 @ 30 fps, YOLOv8n @ 320 px on 2 threads capped at 8 Hz, lidar map 5 Hz, web stream 8 fps, gait 50 Hz.

| Component | % of one core |
|---|---:|
| baseline | 3.0 |
| lidar | 0.5 |
| map | 3.7 |
| camera | 20.1 |
| yolo | 191.6 |
| stream | 13.7 |
| control | 5.0 |
| **Total** | **238** |

**Expected: 238% of one core = 59% of the whole Pi (2.4 of 4 cores).**
With the real camera, add about 8% of a core for libcamera, which the stand-in source does not include.

YOLO: 238 ms of CPU and 123 ms of wall time per frame, so it just about holds 8 Hz.
50 Hz gait loop: 0 missed deadlines, wake-up lateness p99 under 6 ms (Python's GIL hands over every 5 ms).

