# run_4 -- whole robot, servos dry (2026-12-05)

`python3 qbi_dev_tests/test_perception_load.py --run --plan robot --camera live`

First run with the IMU (real BNO085, 50 Hz) and the 12 servos: the real
ServoDriver + SafetyMonitor driven by the 50 Hz RobotController on a simulated
wire (`perception_load/dry_bus.py`: 250k busy-wait, echo drain, sync-read
polls, nothing opens /dev/ttyAMA0, nothing moves). Lidar on J9 /
/dev/ttyAMA4. Live camera, nobody in view. % is of one core; the Pi is 400 %.

| scenario | Pi CPU | YOLO | camera | gait loop (6000 ticks) | IMU | temp |
|---|---|---|---|---|---|---|
| idle | 4 % | | | | | 51 C |
| IMU | 4 % | | | | 50 Hz, 0 err | |
| 12 servos dry + safety | 25 % | | | 0 missed, work p99 7.4 ms | | |
| perception + stream | 304 % | 5.5 Hz, 176 ms | 26.4 fps | | | 61 C |
| **whole robot, as shipped** | **296 %** | **4.4 Hz**, 221 ms | 28.7 fps | 0 missed, late max 10.3, work p99 10.6 / max 13.9 ms | 49.9 Hz, 14 err | 62 C |
| **whole robot, tuned** | **138 %** | **6.6 Hz**, 149 ms | 15 fps | 0 missed, late max 2.5, work p99 8.1 / max 10.0 ms | 49.9 Hz, 13 err | 59 C |

Tuned = 640x360, 15 fps, YOLO 1 thread pinned to core 3. No throttling (0x0)
in any scenario, 0 bad lidar capsules, lidar 10.0 turns/s throughout,
safety monitor RUNNING with all 12 servos reporting.

Findings:
- The Pi carries it all. The 50 Hz loop never missed a tick.
- YOLO is what gives: 8 Hz is the target, 4.4 Hz as shipped, 6.6 Hz tuned.
  Adding the servo loop costs YOLO ~20 % (5.5 -> 4.4 Hz) for only ~21 % of a
  core of its own: the bus busy-waits ~4 ms a tick holding the GIL, which
  YOLO's Python pre/post-processing waits behind. Vision in its own process
  would remove that contention.
- IMU read errors appear only under load (0 idle, ~13 in 120 s loaded = 0.2 %).
- Not simulated: the PL011 UART's own interrupts at 250k (small) and anyone in
  view (NMS + tracking cost more with people in frame).
