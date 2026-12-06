"""QBi's eyes: two portrait SSD1306 OLEDs, a white rounded eye + black pupil.

    python3 -m qbi_eyes.qbi_eyes --help

One process owns the panels (qbi_eyes.py -- eventually started at boot), and
everything else sends it one-line commands:

    from qbi_eyes import EyesClient
    eyes = EyesClient()
    eyes.send("happy")
    eyes.send("wink")
    eyes.send("look 0.4 0")     # +x = the robot's LEFT, +y = up

send() never blocks and never raises; with no eyes running it returns False.
"""

from .command_link import EyesClient
from .gestures import GESTURES
from .moods import MOODS

__all__ = ["EyesClient", "GESTURES", "MOODS"]
