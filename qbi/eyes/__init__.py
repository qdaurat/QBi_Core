"""QBi's eyes: two portrait SSD1306 OLEDs, each a white rounded eye + black pupil.

One process (`python3 -m qbi.apps.eyes`) owns both panels; everything else
sends it one-line commands through qbi.eyes.command_link:

    from qbi.eyes.command_link import EyesClient
    eyes = EyesClient()
    eyes.send("happy")          # a mood
    eyes.send("wink")           # a gesture
    eyes.send("look 0.4 0")     # +x = the ROBOT's left, +y = up

send() never blocks and never raises; with no eyes running it returns False.
"""
