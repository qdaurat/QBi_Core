"""Load Raspberry Pi's libcamera into a camera program before it starts.

Ubuntu's own libcamera 0.2 has no Pi 5 support and finds no camera; the Pi's
is built into ~/.local/libcamera by setup.sh. LD_LIBRARY_PATH is only read
at process start, so setting it from inside Python is too late: the program
re-runs itself once with the env from env.sh.
"""

import os
import sys

from qbi import paths

LOADED_FLAG = "QBI_LIBCAMERA_LOADED"


def libcamera_env(environ=None, env_file=None):
    """`environ` with env.sh's exports prepended, or None if there is no
    env.sh or it is loaded already."""
    environ = os.environ if environ is None else environ
    env_file = paths.LIBCAMERA_ENV if env_file is None else env_file
    if not env_file.exists() or environ.get(LOADED_FLAG):
        return None
    env = dict(environ, **{LOADED_FLAG: "1"})
    for line in env_file.read_text().splitlines():
        line = line.strip()
        if not line.startswith("export ") or "=" not in line:
            continue
        name, value = line[len("export "):].split("=", 1)
        path = value.split("$", 1)[0].rstrip(":")
        old = env.get(name, "")
        env[name] = path + (":" + old if old else "")
    return env


def with_libcamera(module, argv):
    """Re-run `python3 -m module argv` with libcamera loaded, if it is
    installed and not loaded yet. Call it before anything opens the camera."""
    env = libcamera_env()
    if env is not None:
        os.execve(sys.executable, [sys.executable, "-m", module, *argv], env)
