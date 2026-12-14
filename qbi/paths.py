"""Where QBi's files live. Everything that reads or writes a file finds it here."""

from pathlib import Path

PACKAGE = Path(__file__).resolve().parent          # .../QBi_core/qbi
REPO = PACKAGE.parent                              # .../QBi_core

PARAMS_FILE = PACKAGE / "params.py"                # rewritten by the calibration tools
CALIBRATION_RECORDS = PACKAGE / "calibration" / "records"   # <LEG>.json per leg
POSES_FILE = PACKAGE / "calibration" / "poses.json"         # leg poser's saved poses
CAMERA_INTRINSICS = PACKAGE / "vision" / "camera_intrinsics.yaml"
SOUNDS = REPO / "sounds"
YOLO_MODEL = REPO / "models" / "yolov8n.pt"
# Raspberry Pi's libcamera, built by setup.sh; the camera needs it loaded.
LIBCAMERA_ENV = Path.home() / ".local" / "libcamera" / "env.sh"
LIBCAMERA_TUNING_DIR = (Path.home() / ".local" / "libcamera" / "share" / "libcamera"
                        / "ipa" / "rpi" / "pisp")
