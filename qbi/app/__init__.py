"""The robot's end of the QBi iPhone/Mac app.

`server.py` is the one long-lived process. It owns the WebSocket, the
speaker and the battery reading, and starts the programs you would run by
hand as child processes: teleop (walk_keyboard with the app's sticks) plus
the camera view, or hunt (the bark demo). The children own the servo bus
and the camera, so the server holds neither and a crash in one never takes
the connection down.

PROTOCOL.md is the contract with the app.
"""
