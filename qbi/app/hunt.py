#!/usr/bin/env python3
"""The bark demo (qbi.demos.bark), run by the app server as "hunt".

    python3 -m qbi.app.hunt --lost-grace 8

Takes every option of qbi_bark (the robot moves unless --dry-run). What this adds
is the server's pipe: quit on request (or SIGTERM) with a clean sit-down,
barks through the server's speaker, and the current state for the app.
"""

import signal
import sys
import threading

from qbi.app.child_link import ServerLink, ServerVoice, controller_state
from qbi.vision.libcamera_env import with_libcamera


def describe(behavior):
    """What the app shows: searching, approaching, arrived, backing off or
    lost."""
    return dict(controller_state(behavior.controller),
                activity=behavior.state)


def main(argv=None):
    from qbi.demos.bark import main as bark_main

    stop = threading.Event()
    link = ServerLink()
    link.on("quit", lambda _: stop.set())
    link.start()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    return bark_main(argv, voice=ServerVoice(link), stop=stop,
                     on_behavior=lambda behavior: link.report(
                         lambda: describe(behavior)))


if __name__ == "__main__":
    with_libcamera(__spec__.name, sys.argv[1:])   # before the camera opens
    sys.exit(main())
