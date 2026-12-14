"""How other processes talk to the running eyes: one text line per datagram.

The eyes process owns the panels, so everything else -- the CLI, a behavior
-- sends it lines like "happy", "wink" or "look 0.4 0" instead of drawing.

It is a Linux *abstract* UNIX socket (the address starts with NUL): no file
on disk, nothing to clean up after a crash, no permissions to get wrong.
Datagrams are fire-and-forget and the sender is non-blocking, so a 50 Hz
control loop can never stall on the eyes.
"""

import socket
import time

import qbi_robot_parameters as params

MAX_LINE = 256


class CommandServer:
    """The eyes' end. `available` is False when another eyes process
    already holds the address -- which is how the CLI knows to forward."""

    def __init__(self, address=params.EYES_SOCKET):
        self._sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            self._sock.bind(address)
        except OSError:
            self._sock.close()
            self._sock = None

    @property
    def available(self):
        return self._sock is not None

    def poll(self, timeout):
        """Lines that arrive within `timeout` s. This IS the loop's sleep."""
        if self._sock is None:
            time.sleep(timeout)
            return []
        lines = []
        self._sock.settimeout(max(timeout, 1e-3))
        try:
            while True:
                data = self._sock.recv(MAX_LINE)
                lines.append(data.decode("utf-8", "replace"))
                self._sock.settimeout(0.0)    # got one: drain, don't wait
        except (BlockingIOError, TimeoutError):
            pass
        return lines

    def close(self):
        if self._sock is not None:
            self._sock.close()
            self._sock = None


class EyesClient:
    """The sender's end. send() returns False when no eyes are running (or
    they are swamped) -- it never blocks and never raises."""

    def __init__(self, address=params.EYES_SOCKET):
        self.address = address
        self._sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self._sock.setblocking(False)

    def send(self, line):
        try:
            self._sock.sendto(line.encode()[:MAX_LINE], self.address)
            return True
        except OSError:
            return False


def eyes_running(address=params.EYES_SOCKET):
    """True if an eyes process holds the command socket."""
    probe = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        probe.bind(address)
    except OSError:
        return True                                  # taken: eyes are up
    finally:
        probe.close()
    return False


def start_eyes(wait_s=5.0):
    """Start `python3 -m qbi_eyes.qbi_eyes` if no eyes are running.

    Returns the Popen to stop later (terminate() = SIGTERM, which switches the
    panels off), or None if eyes were already running or did not come up --
    eyes that someone else started are never ours to stop."""
    import subprocess
    import sys
    if eyes_running():
        return None
    proc = subprocess.Popen([sys.executable, "-m", "qbi_eyes.qbi_eyes"])
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        if eyes_running():
            return proc
        if proc.poll() is not None:
            return None
        time.sleep(0.1)
    return proc


def stop_eyes(proc):
    """Stop eyes started by start_eyes()."""
    import subprocess
    if proc is None:
        return
    proc.terminate()
    try:
        proc.wait(5)
    except subprocess.TimeoutExpired:
        proc.kill()
