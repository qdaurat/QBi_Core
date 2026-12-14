#!/usr/bin/env python3
"""Keyboard walking (qbi.demos.walk_keyboard) with the app's sticks as the pad.

Started by qbi.app.server, which feeds it commands on stdin. By hand, one
JSON per line (the robot moves unless --dry-run; every qbi_walk option works):

    python3 -m qbi.app.teleop
    {"cmd": "button", "name": "stand"}
    {"cmd": "drive", "left_y": 0.5}
    {"cmd": "sit"}
    {"cmd": "quit"}
"""

import sys

from qbi.app.child_link import (AppGamepad, ServerLink, ServerVoice,
                                controller_state)
from qbi.demos.walk_keyboard import main as walk_main

# The app's button names -> the pad's.
BUTTONS = {"stand": "cross"}


def main(argv=None):
    pad = AppGamepad()
    link = ServerLink()

    def button(message):
        name = BUTTONS.get(message.get("name"))
        if name:
            pad.press(name)

    link.on("drive", pad.drive).on("button", button)
    link.on("quit", lambda _: pad.press("options"))

    def on_controller(controller):
        # Unlike the stand button this is not a toggle, so a stop can never
        # stand the robot up.
        link.on("sit", lambda _: controller.gait.set_stand(False))
        link.report(lambda: dict(controller_state(controller),
                                 activity="driving"))

    link.start()
    return walk_main(argv, pad=pad, voice=ServerVoice(link),
                     on_controller=on_controller)


if __name__ == "__main__":
    sys.exit(main())
