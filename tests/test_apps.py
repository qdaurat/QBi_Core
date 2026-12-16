"""Every runnable module starts: `python3 -m <module> --help` exits 0.

Catches a broken import or argparse setup in a script that no other test
loads. Run in a subprocess, as a user would, from the repo root."""

import subprocess
import sys

import pytest

from qbi import paths

MODULES = [
    "qbi.demos.bark",
    "qbi.eyes.run",
    "qbi.demos.eyes_gui",
    "qbi.demos.walk_keyboard",
    "qbi.demos.leg_poser",
    "qbi.calibration.leg_calibration",
    "qbi.calibration.jog",
    "qbi.calibration.zero_from_pose",
    "qbi.runstop.daemon",
    "qbi.factory.bus_bringup",
    "qbi.factory.servo_id",
    "qbi.factory.scan",
    "qbi.factory.servo_registers",
    "qbi.factory.calibrate_camera",
    "qbi.monitor.servo_status",
    "qbi.monitor.check_battery",
    "qbi.vision.view",
    "qbi.app.server",
    "qbi.app.teleop",
    "qbi.app.hunt",
    "qbi.app.sim",
]


@pytest.mark.parametrize("module", MODULES)
def test_help(module):
    env = {"PATH": "/usr/bin:/bin", "HOME": str(paths.REPO),
           "QBI_LIBCAMERA_LOADED": "1"}      # the demo must not re-exec here
    out = subprocess.run([sys.executable, "-m", module, "--help"], cwd=paths.REPO,
                         env=env, capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    assert "usage:" in out.stdout
