# QBi Vision Package

Real-time camera-based human detection and tracking for autonomous navigation and following behaviors.

## Hardware

- **Camera**: Arducam Raspberry Pi Camera Module 3 Wide (102° FOV, CSI/libcamera)
- **Mounted on**: CAM1 connector (note: `/boot/firmware/config.txt` must have `dtoverlay=imx708,cam1`)
- **Resolution**: 1280×720 @ 30 fps
- **Pipeline**: GStreamer `libcamerasrc` → YOLOv8 inference → tracking

## Quick Start

### Prerequisites

```bash
pip3 install ultralytics opencv-python pyyaml
apt-get install python3-yaml
```

### Run Vision Node (ROS2)

```bash
cd /home/qdaurat/Documents/repos/QBi_Core
colcon build --packages-select qbi_vision
ros2 run qbi_vision vision_node
```

### Calibrate Camera

```bash
ros2 run qbi_vision calibrate_camera --output config/camera_intrinsics.yaml
```

Show a 9×6 checkerboard pattern to camera. Press SPACE to capture frame, Q to finish. Minimum 3 frames required for calibration.

## Modules

### `camera.py`
- **GStreamer pipeline** wrapper using `cv2.VideoCapture(..., cv2.CAP_GSTREAMER)`
- Non-blocking background capture thread
- Returns latest frame on demand
- Publishes seeded camera intrinsics (focal length ~600px, principal point at center)

### `detector.py`
- **YOLOv8 inference** (COCO model, class 0 = "person")
- Configurable confidence threshold (default 0.5)
- Caches detections between runs (non-blocking)
- Returns list of bboxes with confidence scores

### `tracker.py`
- **Simple largest-box tracking** with hysteresis
- Picks highest-confidence person in frame
- Loses track after N frames without detection
- Prevents flickering between multiple people

### `geometry.py`
- **Bearing estimation** from bbox centroid (radians, 0 = center)
- **Closeness metric** = bbox area as fraction of frame
- Optional: undistort bbox corners for higher accuracy

### `vision_node.py`
- **Main ROS2 node** running at 10 Hz detection
- **Publishes**:
  - `/qbi/vision/detections` (vision_msgs/Detection2DArray) — all detections
  - `/qbi/vision/target` (geometry_msgs/Vector3Stamped) — tracked target
    - `x`: bearing (radians)
    - `y`: closeness (0–1)
    - `z`: confidence (0–1)
  - `/qbi/vision/debug/compressed` (sensor_msgs/CompressedImage) — annotated frame (10 Hz throttle)

## Configuration

### `config/camera_intrinsics.yaml`
Seeded from Arducam Module 3 Wide specs (102° FOV). Run `calibrate_camera` to update with real measurements.

### `config/camera_extrinsics.yaml`
Camera mount height, tilt, and forward offset relative to body center. Used for future 3D localization.

## Known Issues

1. **GStreamer Pipeline**: Uses hardcoded CSI path `/base/axi/pcie@120000/rp1/cfe`. Verify with:
   ```bash
   media-ctl -d /dev/media0 -p | grep entity
   ```

2. **YOLOv8 Inference**: Runs on CPU. Detection rate is ~5–10 Hz on Pi 5 with 2-thread throttle to preserve servo bus bandwidth.

3. **Distortion Correction**: Currently disabled (only bbox corner undistortion). Full-frame `cv2.undistort` too expensive.

## Roadmap

- [ ] NCNN model export for lightweight inference
- [ ] Calibrate real camera matrix on test rig
- [ ] Dual-target tracking (mother + human)
- [ ] 3D person localization via IMU + bearing
