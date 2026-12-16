# QBi app protocol, version 1

The contract between `qbi.app.server` (`qbi_app`, this repo, on the Pi) and QBi_app
(iPhone/Mac). Change it on both sides at once, and bump `protocol` when an old
app would break.

No authentication or encryption: home Wi-Fi prototype. Do not expose the ports.

| | |
|---|---|
| Finding the robot | Bonjour service `_qbi._tcp`, or `<hostname>.local`, or an IP typed in |
| Control, status, voice | WebSocket `ws://<robot>:8765/` |
| Camera | MJPEG at `http://<robot>:<camera.port><camera.path>` |

Text frames are JSON objects with a `type`. Binary frames are microphone audio.

## App → robot

| Message | Effect |
|---|---|
| `{"type": "mode", "mode": "teleop"}` | `idle`, `teleop` or `hunt` (find, follow, bark). The newest request wins; the old mode is always completely stopped, robot sitting, before the new one starts. |
| `{"type": "drive", "left_x": 0, "left_y": 0, "right_x": 0, "pose": false}` | Thumbsticks, teleop only. See below. |
| `{"type": "button", "name": "stand"}` | `stand` toggles stand/sit (teleop only). `bark` works in any mode, the same as the `bark` sound. |
| `{"type": "sound", "name": "quack"}` | Play one of `status.sounds`, in any mode. It cuts off the sound still playing; a talk wins over it. |
| `{"type": "talk", "on": true}` | Start / stop talking. Audio frames count only in between. |
| `{"type": "runstop", "engage": true}` | Cut servo torque now (the robot drops) / release it. The mode, and teleop's camera, carry on. |
| *binary* | Raw PCM: 16 kHz, mono, signed 16-bit little-endian. ~20–100 ms per frame, 64 KB at most. |

**Sticks** are -1..1, up and right positive, exactly like the gamepad:
`left_y` walks, `left_x` strafes, `right_x` turns. With `pose: true` (the
pad's L2) the feet stay planted and the same sticks tilt and yaw the body.

- Send `drive` **20 times a second for as long as the teleop screen is open**,
  centred sticks included. After 0.3 s without one the robot stops walking.
- A missing axis is 0, not "unchanged".
- One device drives at a time. Another takes over by moving a stick once the
  driver's sticks have been centred, or silent, for 1 s.

**Talking**: more than 0.6 s of audio sent ahead is dropped, a talk with no
audio for 2 s ends, and barks are dropped meanwhile.

## Robot → app

`status`, on connecting, on every change (checked 5 times a second) and at
least once a second:

```json
{"type": "status", "protocol": 1,
 "mode": "teleop", "phase": "running", "hardware": true,
 "battery": {"percent": 79, "voltage": 7.9},
 "camera": {"running": true, "port": 8080, "path": "/view/stream.mjpg"},
 "robot": {"standing": true, "torque": true, "fault": "", "activity": "driving"},
 "runstop": "run", "speaker": true, "talking": false, "notice": "",
 "sounds": ["bark", "faah", "stomp", "quack"]}
```

| Field | |
|---|---|
| `phase` | `idle`, `starting` (hunt loads YOLO: ~10 s), `running`, `stopping` |
| `hardware` | `false` = dry run: everything works except the servos |
| `battery` | `null` when unknown |
| `camera.running` | there is a stream (teleop only); it answers a few seconds later, so retry |
| `robot` | `null` until the script reports. `activity`: `driving` in teleop; `searching`, `approaching`, `arrived`, `backing off`, `lost` in hunt |
| `robot.fault` | why the safety monitor cut torque; it retries by itself after a minute |
| `runstop` | `run`, `stopped`, `shutdown`, or `unavailable` (no daemon: the servos refuse to move) |
| `notice` | why a script ended by itself. Stays until the next mode starts |
| `sounds` | the sounds the robot has, in the order to show them. Older servers leave it out: then it is `["bark"]` |

`{"type": "error", "message": "..."}` answers a message that could not be
carried out, to its sender only.

The picture is **portrait** (the camera is mounted sideways): 360x640 at
30 fps, teleop only and without person detection. Hunt does not stream: YOLO
needs the camera and the CPU to itself.

Without the runstop daemon, `engage` sits the robot down instead (teleop) or
ends the hunt, and answers with an `error` saying so.

## When the connection drops

- Teleop: the robot stops walking after 0.3 s and sits down after 30 s with no
  app connected.
- Hunt: **carries on**, so locking the phone does not end the prank. Reconnect,
  or press the robot's own button, to stop it.
