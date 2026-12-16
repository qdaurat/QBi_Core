#!/usr/bin/env python3
"""Stand-ins for the camera and the hunt, for `qbi_app --sim`.

    python3 -m qbi.app.sim --camera     # moving test picture on :8080
    python3 -m qbi.app.sim --hunt       # a pretend pursuit, no picture

The server starts these on a laptop so the app can be developed with no
robot: the picture has the real one's shape (portrait 360x640, 30 fps) and
the hunt walks through the real one's states, barks included.
"""

import argparse
import signal
import sys
import threading
import time

from qbi import params

# Portrait, like the real camera after its quarter turn.
WIDTH, HEIGHT = params.APP_CAMERA_HEIGHT, params.APP_CAMERA_WIDTH
FPS = params.APP_CAMERA_FPS

# (state, seconds), the order a real pursuit goes through them.
PURSUIT = (("searching", 4), ("approaching", 5), ("arrived", 4),
           ("backing off", 2), ("lost", 2))


def picture(t):
    """A dark gradient with something moving, so a frozen stream shows."""
    import cv2
    import numpy as np

    column = np.linspace(30, 90, HEIGHT, dtype=np.uint8)[:, None]
    frame = np.dstack([np.repeat(column, WIDTH, axis=1)] * 3)
    x = int(WIDTH / 2 + (WIDTH / 2 - 60) * np.sin(t))
    cv2.circle(frame, (x, HEIGHT // 2), 45, (80, 200, 255), -1)
    for row, text in enumerate(("QBi SIM", "camera", f"{t:7.1f}s")):
        cv2.putText(frame, text, (14, 34 + 30 * row),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    return frame


def build_parser():
    p = argparse.ArgumentParser(description="Fake robot parts for qbi_app --sim.",
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=__doc__)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--camera", action="store_true", help="a moving test picture")
    g.add_argument("--hunt", action="store_true", help="a pretend pursuit")
    p.add_argument("--port", type=int, default=params.APP_CAMERA_PORT)
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    stop = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())
    if args.hunt:
        _hunt(stop)
    else:
        _camera(stop, args.port)
    return 0


def _camera(stop, port):
    from qbi.vision.stream import MJPEGServer

    started = time.monotonic()
    next_tick = started
    server = MJPEGServer(port=port, title="QBi sim").start()
    try:
        while not stop.is_set():
            server.publish(picture(time.monotonic() - started))
            next_tick += 1.0 / FPS
            stop.wait(max(0.0, next_tick - time.monotonic()))
    finally:
        server.stop()


def _hunt(stop):
    from qbi.app.child_link import ServerLink

    started = time.monotonic()
    cycle = sum(seconds for _, seconds in PURSUIT)
    activity = PURSUIT[0][0]
    link = ServerLink()
    link.on("quit", lambda _: stop.set())
    link.start()
    link.report(lambda: {"standing": True, "torque": True, "fault": "",
                         "activity": activity})
    while not stop.wait(0.1):
        now = activity_at((time.monotonic() - started) % cycle)
        if now != activity:
            activity = now
            if activity in ("approaching", "arrived"):
                link.send(sound="bark")


def activity_at(t):
    for state, seconds in PURSUIT:
        if t < seconds:
            return state
        t -= seconds
    return PURSUIT[-1][0]


if __name__ == "__main__":
    sys.exit(main())
