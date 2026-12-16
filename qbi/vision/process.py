"""Person detection in its own process, so it cannot disturb the servo bus.

The bus releases its half-duplex line by busy-waiting ~600 us after each
request; the servos start replying 40-80 us after that. In one process, the
vision thread can take Python's GIL in that window and the release comes
milliseconds late, drowning the reply -- servos then read as "not
responding" only while the camera runs. Here camera + YOLO + tracker (and the
--stream server) run in a child process on cores 1-3 at lower priority, and
the control loop just polls a pipe for the newest sighting. No thread is
added to the control process.

Same interface the behaviors use from qbi.vision.source.VisionSource: available, start(),
stop(), latest().
"""

import importlib.util
import multiprocessing as mp
import os
import time

VISION_CORES = {1, 2, 3}      # core 0 stays free for the control loop
VISION_NICE = 10
START_TIMEOUT_S = 90.0        # camera open + detector warm-up


def keep_off_the_control_core():
    """Move this process to cores 1-3 at lower priority, so camera work
    never competes with the control loop."""
    try:
        os.sched_setaffinity(0, VISION_CORES & set(range(os.cpu_count() or 1)) or {0})
    except OSError:
        pass
    os.nice(VISION_NICE)


def _child(conn, rate_hz, stream_port, title, verbose):
    os.environ.setdefault("OMP_NUM_THREADS", "2")      # before torch loads
    keep_off_the_control_core()

    from qbi.vision.source import VisionSource
    from qbi.vision.camera import CameraError

    vision = VisionSource(rate_hz=rate_hz, annotate=stream_port is not None,
                          verbose=verbose)
    try:
        vision.start()
    except (CameraError, RuntimeError) as exc:
        conn.send(("error", str(exc)))
        return
    server = None
    if stream_port is not None:
        from qbi.vision.stream import MJPEGServer
        server = MJPEGServer(port=stream_port, title=title)
        server.start()
    conn.send(("ready", None))

    try:
        last_sent = None
        while not conn.poll(0.03):
            bearing, age, count = vision.latest()
            seen_at = time.monotonic() - age if age != float("inf") else 0.0
            msg = (bearing, seen_at, count)
            if msg[1:] != last_sent:
                conn.send(("seen", msg))
                last_sent = msg[1:]
            if server:
                frame = vision.annotated_frame()
                if frame is not None:
                    server.publish(frame)
    except (EOFError, BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        vision.stop()
        if server:
            server.stop()


class VisionProcess:
    def __init__(self, rate_hz=8.0, stream_port=None, title="QBi", verbose=True):
        self.rate_hz = rate_hz
        self.stream_port = stream_port
        self.title = title
        self.verbose = verbose
        self._conn = None
        self._proc = None
        self._latest = (None, 0.0, 0)

    @property
    def available(self):
        return importlib.util.find_spec("ultralytics") is not None

    def start(self):
        """Start the child and wait until the camera is up. Raises
        CameraError if it could not start."""
        from qbi.vision.camera import CameraError
        ctx = mp.get_context("spawn")       # a fresh interpreter: no torch here
        self._conn, child_conn = ctx.Pipe()
        self._proc = ctx.Process(target=_child, daemon=True, args=(
            child_conn, self.rate_hz, self.stream_port, self.title, self.verbose))
        self._proc.start()
        child_conn.close()
        if not self._conn.poll(START_TIMEOUT_S):
            self.stop()
            raise CameraError("vision process did not start in time")
        kind, detail = self._conn.recv()
        if kind == "error":
            self.stop()
            raise CameraError(detail)
        return self

    def latest(self):
        """(bearing_or_None, age_seconds, detection_count). Never blocks."""
        try:
            while self._conn is not None and self._conn.poll():
                kind, msg = self._conn.recv()
                if kind == "seen":
                    self._latest = msg
        except (EOFError, OSError):
            pass
        bearing, seen_at, count = self._latest
        age = time.monotonic() - seen_at if seen_at else float("inf")
        return bearing, age, count

    def annotated_frame(self):
        return None           # the child serves the stream itself

    def stop(self):
        if self._conn is not None:
            try:
                self._conn.send("stop")
            except (OSError, BrokenPipeError):
                pass
        if self._proc is not None:
            self._proc.join(timeout=5.0)
            if self._proc.is_alive():
                self._proc.terminate()
                self._proc.join(timeout=2.0)
            self._proc = None
        if self._conn is not None:
            self._conn.close()
            self._conn = None
