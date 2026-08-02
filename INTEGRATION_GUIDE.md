# QBi System Integration Guide

Complete walk-through for running QBi with native controller, vision, and autonomous behavior.

## System Architecture

```
┌─────────────────────────────────────────────────────────┐
│ Hardware Layer (50 Hz)                                  │
│ • qbi_hardware: servo driver, joint state monitor       │
│ • Actuators: 12×FeeTech STS3215 servos @ 1Mbaud        │
│ • IMU: BNO085 @ I2C 0x4b (in native_controller)        │
└─────────────────────────────────────────────────────────┘
         ↑                                   ↓
    /qbi/joint_commands              /qbi/joint_states
         ↑                                   ↓
┌─────────────────────────────────────────────────────────┐
│ Control Layer (50 Hz)                                   │
│ • Native controller OR walking_node                     │
│   - Joystick (PS4) + Gait engine + IK                   │
│   - IMU feedback for balance                            │
└─────────────────────────────────────────────────────────┘
         ↑                                   
    Joystick (/dev/input/eventX)            
                                            
┌─────────────────────────────────────────────────────────┐
│ Vision Layer (10 Hz detection)                          │
│ • qbi_vision: camera → YOLOv8 → tracking → ROS2       │
│ • Publishes: detections, target, debug annotated frame │
└─────────────────────────────────────────────────────────┘
         ↓
    /qbi/vision/target (bearing + closeness)
         ↓
┌─────────────────────────────────────────────────────────┐
│ Behavior Layer (50 Hz, ROS2)                            │
│ • qbi_behavior: looking_for_person, following_person   │
│ • High-level: search → detect → follow                 │
└─────────────────────────────────────────────────────────┘
```

## Hardware Prerequisites

### Fix Camera Config (Required)

The camera is on CAM1, but `/boot/firmware/config.txt` declares it on cam0.

```bash
sudo sed -i 's/dtoverlay=imx708,cam0/dtoverlay=imx708,cam1/' /boot/firmware/config.txt
sudo reboot
```

Verify after reboot:
```bash
media-ctl -d /dev/media0 -p | grep "entity.*imx708"
```

### Joystick Setup (Optional, for native controller)

Plug in PS4 controller via Bluetooth or USB. Find its event device:
```bash
ls -la /dev/input/event*
cat /proc/bus/input/devices | grep -A2 Sony
```

## Scenario 1: Manual Control (Native Controller)

Use PS4 joystick for direct gait control without ROS2.

### Terminal 1: Hardware Driver (ROS2, required)

```bash
source install/setup.bash
ros2 run qbi_hardware hardware_node
```

### Terminal 2: Native Controller

```bash
cd /home/qdaurat/Documents/repos/QBi_Core
python3 -m qbi_controller.native_controller_cli --hardware --imu
```

**Controls**:
- Left Stick Y: forward/backward
- Right Stick X: turn
- X: stand/sit
- Square/Triangle/Circle: trot/walk/gallop

Logs show gait parameters and IMU orientation (if enabled).

## Scenario 2: ROS2 Joystick Control

Use ROS2 joy_node for gamepad input (teleop stack).

### Terminal 1: Hardware Driver

```bash
ros2 run qbi_hardware hardware_node
```

### Terminal 2: Joystick Node

```bash
ros2 run joy joy_node
```

### Terminal 3: Walking Gait

```bash
ros2 run qbi_hardware walking_node
```

## Scenario 3: Autonomous Follow (Full Stack)

Robot searches for humans, detects them, and follows autonomously.

### Step 1: Fix Camera (if not done)
```bash
# See "Fix Camera Config" above
```

### Terminal 1: Hardware Driver

```bash
ros2 run qbi_hardware hardware_node
```

### Terminal 2: Vision Pipeline

```bash
ros2 run qbi_vision vision_node
```

Monitor detections:
```bash
# In another terminal:
ros2 topic echo /qbi/vision/target
```

### Terminal 3: Behavior Node

```bash
ros2 run qbi_behavior looking_for_person
```

Robot will:
1. Scan slowly side-to-side
2. Detect human when they appear in frame
3. Automatically switch to following (can add orchestrator node later)
4. Move toward target based on bearing and closeness
5. Stop when target lost for >30 frames

### (Optional) Terminal 4: Manual Override

```bash
python3 -m qbi_controller.native_controller_cli --hardware --no-imu
```

Will interrupt behavior node (both publish to same topic, last-write-wins).

## Camera Calibration

Run once to improve bearing accuracy:

```bash
ros2 run qbi_vision calibrate_camera \
  --output config/camera_intrinsics.yaml
```

Show checkerboard pattern. Press SPACE to capture, Q to finish (min 3 frames).

## Debugging

### Check servo communication

```bash
ros2 topic echo /qbi/joint_states
```

Should update at 50 Hz with position, effort, etc. for all 12 joints.

### Check vision detections

```bash
ros2 topic echo /qbi/vision/detections
ros2 topic echo /qbi/vision/target
```

When human in frame, target should have confidence > 0.3.

### Check joystick

```bash
ros2 topic echo /joy
```

Should see axes and buttons changing as you move sticks.

### View debug video

```bash
ros2 topic hz /qbi/vision/debug/compressed
```

Should be ~1 Hz (throttled). Use `rqt_image_view` to display annotated detections.

## Performance Notes

- **Native controller**: ~10 ms loop latency, non-ROS (can run standalone)
- **Vision detection**: 10 Hz on Pi 5 (YOLOv8n CPU), limited by servo bus
- **Behavior loop**: 50 Hz (waits for ROS wall time)
- **Hardware bus**: 50 Hz round-robin (reads 1 servo/tick to stay responsive)

## Troubleshooting

| Issue | Solution |
|-------|----------|
| Camera not detected | Check `/boot/firmware/config.txt` has `dtoverlay=imx708,cam1` and reboot |
| Joystick not found | Run `ls /dev/input/event*` and check device permissions |
| Servo errors in logs | Verify USB serial at `/dev/ttyUSB0` and 1Mbaud baud rate |
| Vision very slow | YOLOv8n on Pi 5 is CPU-intensive; can enable NCNN model export for speedup |
| Behavior not switching | Add separate orchestrator node to monitor vision confidence and call behavior services |

## Next Steps

1. **Balance feedback**: Use IMU pitch/roll to adjust leg stance dynamically
2. **Obstacle avoidance**: Add simple depth sensing or bump sensors
3. **Behavior switching**: ROS2 service-based state machine
4. **Audio**: Bark on person detection (using existing `sounds/dog-bark.mp3`)
5. **Multi-person**: Track mother vs. other humans, different behaviors per person
