"""QBi's eyes: two portrait SSD1306 OLEDs, a white rounded eye + black pupil.

    python3 -m qbi.apps.eyes --help

One process owns the panels (qbi.eyes.py -- eventually started at boot), and
everything else sends it one-line commands:

    from qbi.eyes import EyesClient
    eyes = EyesClient()
    eyes.send("happy")
    eyes.send("wink")
    eyes.send("look 0.4 0")     # +x = the robot's LEFT, +y = up

send() never blocks and never raises; with no eyes running it returns False.
"""

from qbi.eyes.command_link import EyesClient
from qbi.eyes.gestures import GESTURES
from qbi.eyes.moods import MOODS

__all__ = ["EyesClient", "GESTURES", "MOODS"]
