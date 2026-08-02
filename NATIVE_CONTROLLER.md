# Native QBi Controller (Non-ROS2)

Standalone Python gait controller with PS4 joystick input and IMU feedback, running natively at 50Hz. Designed to work with or without ROS2 (ROS2 bridge layer can be added later).

## Quick Start

### Prerequisites

```bash
pip3 install evdev adafruit-circuitpython-bno08x --break-system-packages
```

### Run Dry-Run (Simulation)

```bash
cd /home/qdaurat/Documents/repos/QBi_Core
python3 -m qbi_controller.native_controller_cli --no-imu
```

### Run with Real Hardware

```bash
python3 -m qbi_controller.native_controller_cli --hardware
```

### Run with IMU (Default)

```bash
python3 -m qbi_controller.native_controller_cli
```

## Controls

| Input | Function |
|-------|----------|
| Left Stick Y | Forward/Backward stride |
| Right Stick X | Turn Left/Right |
| **X** (Square) | Stand/Sit toggle |
| **Square** | Trot gait |
| **Triangle** | Walk gait (slower) |
| **Circle** | Gallop gait |

## Architecture

### `joystick_handler.py`
- **evdev-based** input via `/dev/input/eventX`
- Auto-detects PS4/Sony wireless controller
- Non-blocking background thread reading
- Returns normalized stick/button state

### `gait_engine.py`
- **Smooth gait generation** at any stride/turn speed
- Supports **trot, walk, gallop** patterns
- **Differential steering**: turn via asymmetric leg stride
- Smooth blending of locomotion targets
- Sit/stand state machine

### `imu_driver.py`
- **BNO085 I2C driver** (address 0x4b)
- Reads accel, gyro, quaternion (rotation vector)
- Converts to Euler angles (roll/pitch/yaw)
- Background polling thread, thread-safe caching

### `native_controller.py`
- **50Hz main control loop**
- Joystick → gait engine → IK solver → servo commands
- Integrates hardware driver if enabled
- Logs state periodically

## Hardware Integration

When `--hardware` flag is used:
1. Connects to servo bus via `qbi_hardware.Feetech`
2. Applies calibration offsets and polarities from `qbi_robot_parameters.py`
3. Sync-writes joint commands to all 12 servos
4. Graceful shutdown (torque-disable on Ctrl+C)

## Future: ROS2 Bridge

Add a thin ROS2 wrapper node that:
- Subscribes to `/joy` (standard ROS Joy messages)
- Publishes to `/qbi/joint_commands`
- Can be used alongside or instead of native PS4 handler
