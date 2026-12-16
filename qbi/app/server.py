#!/usr/bin/env python3
"""The robot's end of the iPhone/Mac app: one WebSocket for control, voice
and status.

    python3 -m qbi.app.server              # the robot moves
    python3 -m qbi.app.server --dry-run    # everything but the servos
    python3 -m qbi.app.server --sim        # on a laptop, no robot

    sudo python3 -m qbi.app.server --install   # start at boot

Needs `sudo apt install python3-websockets avahi-daemon` (avahi is what makes
the app find the robot by itself). The messages are in PROTOCOL.md.

There is NO authentication: anyone on the same network can drive the robot.
That is deliberate for a prototype on a home Wi-Fi. Do not expose the port.
"""

import argparse
import asyncio
import collections
import importlib.util
import json
import os
import pwd
import shutil
import signal
import socket
import statistics
import subprocess
import sys
import time
from pathlib import Path

from qbi import params, paths
from qbi.app.child_link import AppGamepad, clean_axis
from qbi.app.mode_runner import MODES, ModeRunner, log, mode_scripts
from qbi.monitor.battery import percent_from_voltage
from qbi.options import add_dry_run

SERVICE_NAME = "qbi-app-server.service"
SERVICE_PATH = Path("/etc/systemd/system") / SERVICE_NAME
TEMPLATE = Path(__file__).resolve().parent / "systemd" / SERVICE_NAME
AVAHI_PATH = Path("/etc/avahi/services/qbi.service")


class Battery:
    """Smoothed pack voltage for the app's percentage. Display only: the
    low-battery cut-off belongs to the SafetyMonitor in the running script."""

    def __init__(self, read):
        self._read = read
        self._window = collections.deque(maxlen=params.APP_BATTERY_WINDOW)
        self._missed = 0

    def poll(self):
        volts = self._read()
        if volts is not None:
            self._missed = 0
            self._window.append(volts)
            return
        self._missed += 1
        if self._missed >= 3:
            self._window.clear()     # say "unknown" rather than an old number

    def status(self):
        if not self._window:
            return None
        volts = statistics.median(self._window)
        return {"percent": round(percent_from_voltage(volts)),
                "voltage": round(volts, 2)}


class Runstop:
    """The PHAT button's daemon, seen from the app."""

    def __init__(self, reader=None, request=None):
        if reader is None:
            from qbi.runstop.link import RunstopStateReader
            reader = RunstopStateReader()
        if request is None:
            from qbi.runstop.daemon import send_request as request
        self._reader = reader
        self._request = request

    def state(self):
        """run | stopped | shutdown, or unavailable with no live daemon."""
        snap = self._reader.snapshot()
        if snap is None or snap.age_s() > self._reader.lease_s:
            return "unavailable"
        return snap.state_name

    async def engage(self, on):
        """True if the daemon took it."""
        loop = asyncio.get_running_loop()
        reply = await loop.run_in_executor(
            None, self._request, "trigger" if on else "clear")
        return bool(reply) and "error" not in reply


class MacVoice:
    """--sim on a Mac: the sound buttons play through its speakers (afplay).
    The microphone does not: that needs the robot's aplay."""

    card = None

    def __init__(self):
        self._player = shutil.which("afplay")
        self._playing = None
        self.available = self._player is not None

    def play_file(self, path):
        if not self.available or not Path(path).exists():
            return False
        self._playing = subprocess.Popen([self._player, str(path)])
        return True

    def bark(self, force=False):
        return self.play_file(paths.SOUNDS / params.APP_SOUNDS["bark"])

    def say(self, name, force=False):
        log(f"voice: {name}")
        return False

    def silence(self):
        playing, self._playing = self._playing, None
        if playing is not None and playing.poll() is None:
            playing.terminate()
            playing.wait()


class SimRunstop:
    """--sim: a daemon that always works, so Stop and Resume can be tried."""

    def __init__(self):
        self._stopped = False

    def state(self):
        return "stopped" if self._stopped else "run"

    async def engage(self, on):
        self._stopped = on
        return True


class AppServer:
    def __init__(self, runner, speaker, battery, runstop, hardware=False,
                 camera_port=params.APP_CAMERA_PORT, clock=time.monotonic):
        self.runner = runner
        self.speaker = speaker
        self.battery = battery
        self.runstop = runstop
        self.hardware = hardware
        self.camera_port = camera_port
        self._clock = clock
        self.clients = set()
        self._driver = None          # the client whose sticks count
        self._driver_moved = 0.0     # when its sticks were last off centre
        self._talker = None
        self._alone_since = None
        self._sounds = speaker.sounds()

    # -- status ----------------------------------------------------------------

    def status(self):
        runner = self.runner
        return {
            "type": "status",
            "protocol": params.APP_PROTOCOL_VERSION,
            "mode": runner.mode,
            "phase": runner.phase,
            "hardware": self.hardware,
            "battery": self.battery.status(),
            "camera": {"running": runner.camera_running,
                       "port": self.camera_port,
                       "path": params.APP_CAMERA_PATH},
            "robot": runner.robot,
            "runstop": self.runstop.state(),
            "speaker": self.speaker.available,
            "talking": self.speaker.talking,
            "sounds": self._sounds,
            "notice": runner.notice,
        }

    async def _send(self, client, message):
        try:
            await asyncio.wait_for(client.send(json.dumps(message)), 1.0)
        except Exception:  # noqa: BLE001 - gone or stalled; its own handler
            pass           # notices, and the others must still hear us

    async def _broadcast(self, message):
        await asyncio.gather(*(self._send(c, message)
                               for c in list(self.clients)))

    async def _error(self, client, text):
        await self._send(client, {"type": "error", "message": text})

    async def status_loop(self):
        last, sent_at, battery_at = None, 0.0, None
        while True:
            now = self._clock()
            if battery_at is None or now - battery_at >= params.APP_BATTERY_PERIOD_S:
                self.battery.poll()
                battery_at = now
            self.housekeeping(now)
            status = self.status()
            if status != last or now - sent_at >= params.APP_STATUS_PERIOD_S:
                await self._broadcast(status)
                last, sent_at = status, now
            await asyncio.sleep(params.APP_POLL_S)

    def housekeeping(self, now):
        """The timeouts: a talk that went silent, a teleop nobody is at."""
        if self.speaker.expire():
            self._talker = None
        if self.clients or self.runner.mode != "teleop":
            self._alone_since = None
        elif self._alone_since is None:
            self._alone_since = now
        elif now - self._alone_since >= params.APP_TELEOP_ORPHAN_S:
            log("teleop with nobody connected: sitting down")
            self.runner.request("idle")

    # -- one connection -----------------------------------------------------------

    async def handle(self, client, _path=None):
        self.clients.add(client)
        log(f"app connected ({len(self.clients)})")
        try:
            await self._send(client, self.status())
            async for message in client:
                if isinstance(message, (bytes, bytearray)):
                    if client is self._talker:
                        self.speaker.feed(bytes(message))
                else:
                    await self._command(client, message)
        except Exception as exc:  # noqa: BLE001
            # A dropped link is normal; anything else is a bug worth a line,
            # but never a reason to take the server down.
            if type(exc).__name__ not in ("ConnectionClosedError",
                                          "ConnectionClosedOK"):
                log(f"connection error: {type(exc).__name__}: {exc}")
        finally:
            self.clients.discard(client)
            if client is self._talker:
                self._talker = None
                self.speaker.stop_talk()
            if client is self._driver:
                self._driver = None   # its sticks go stale by themselves
            log(f"app disconnected ({len(self.clients)} left)")

    async def _command(self, client, text):
        try:
            message = json.loads(text)
            kind = message["type"]
        except (ValueError, TypeError, KeyError):
            await self._error(client, "not a JSON message with a type")
            return
        if kind == "drive":
            self._drive(client, message)
        elif kind == "mode":
            mode = message.get("mode")
            if mode in MODES:
                self.runner.request(mode)
            else:
                await self._error(client, f"unknown mode {mode!r}")
        elif kind == "sound":
            name = message.get("name")
            if name in self._sounds:
                self.speaker.play(name)
            else:
                await self._error(client, f"no sound called {name!r}")
        elif kind == "button":
            await self._button(client, message.get("name"))
        elif kind == "talk":
            await self._talk(client, message.get("on") is True)
        elif kind == "runstop":
            await self._runstop(client, message.get("engage") is True)
        else:
            await self._error(client, f"unknown message type {kind!r}")

    def _drive(self, client, message):
        # Control goes to whoever moves a stick. A Drive screen left open
        # sends centred sticks forever, so those never hold it against a
        # device that moves, and never take it from the one driving.
        now = self._clock()
        axes = {a: clean_axis(message.get(a, 0.0)) for a in AppGamepad.AXES}
        pose = message.get("pose") is True
        moving = pose or any(axes.values())
        if self._driver not in (None, client):
            if (not moving or now - self._driver_moved
                    < params.APP_DRIVER_HOLD_S):
                return
        self._driver = client
        if moving:
            self._driver_moved = now
        if self.runner.mode == "teleop":
            self.runner.send(dict(axes, cmd="drive", pose=pose),
                             droppable=True)

    async def _button(self, client, name):
        if name == "bark":
            self.speaker.play("bark")
        elif name == "stand":
            if not (self.runner.mode == "teleop" and self.runner.send(
                    {"cmd": "button", "name": "stand"})):
                await self._error(client, "stand/sit only works in teleop")
        else:
            await self._error(client, f"unknown button {name!r}")

    async def _talk(self, client, on):
        if on:
            if self._talker not in (None, client):
                await self._error(client, "someone else is talking")
                return
            self._talker = client
            self.speaker.start_talk()
            if not self.speaker.available:
                await self._error(client, "the robot has no speaker")
        elif client is self._talker:
            self._talker = None
            self.speaker.stop_talk()

    async def _runstop(self, client, engage):
        if await self.runstop.engage(engage):
            return
        if engage:
            # Second best, and said out loud: this sits the robot down over a
            # second or two instead of cutting torque now. Teleop itself
            # stays, because its camera must outlive a stop.
            if not (self.runner.mode == "teleop"
                    and self.runner.send({"cmd": "sit"})):
                self.runner.request("idle")
            await self._error(client, "no runstop daemon: sitting down "
                                      "instead")
        else:
            await self._error(client, "no runstop daemon to release")


async def serve(args):
    import websockets
    from qbi.app.speaker import Speaker
    from qbi.monitor.pack_voltage import PackVoltage

    runstop = SimRunstop() if args.sim else Runstop()
    if args.sim:
        # On a Mac the robot's speaker is not there: play on the Mac's own.
        voice = MacVoice() if sys.platform == "darwin" else None
        speaker, pack = Speaker(voice=voice), None
        battery = Battery(lambda: params.APP_SIM_PACK_V)
    else:
        speaker, pack = Speaker(), PackVoltage()
        battery = Battery(pack.read)
        if not pack.available:
            log("no battery monitor on the I2C bus: the app shows no "
                "percentage")

    def on_sound(name):
        speaker.bark() if name == "bark" else speaker.say(name)

    runner = ModeRunner(
        lambda mode: mode_scripts(mode, hardware=args.hardware, sim=args.sim,
                                  camera_port=args.camera_port),
        on_sound=on_sound, before_kill=lambda: runstop.engage(True))
    app = AppServer(runner, speaker, battery, runstop,
                    hardware=args.hardware, camera_port=args.camera_port)

    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for number in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(number, stop.set)

    # Pings find a phone that vanished without saying goodbye; without
    # compression, since 20 ms of audio would only be delayed by it.
    async with websockets.serve(app.handle, "0.0.0.0", args.port,
                                ping_interval=params.APP_PING_INTERVAL_S,
                                ping_timeout=params.APP_PING_TIMEOUT_S,
                                max_size=params.APP_MAX_MESSAGE_BYTES,
                                compression=None):
        kind = ("SIMULATED" if args.sim else
                "HARDWARE" if args.hardware else "dry run, servos untouched")
        log(f"listening on ws://{socket.gethostname()}:{args.port} ({kind})")
        status = asyncio.ensure_future(app.status_loop())
        stopping = asyncio.ensure_future(stop.wait())
        # status_loop never returns, so it finishing means it crashed.
        await asyncio.wait({status, stopping},
                           return_when=asyncio.FIRST_COMPLETED)
        log("shutting down")
        crashed = status.done()
        stopping.cancel()
        if not crashed:
            status.cancel()
        await runner.shutdown()
    speaker.close()
    if pack is not None:
        pack.close()
    if crashed:
        status.result()              # raises what killed it
    return 0


# -- systemd + avahi -----------------------------------------------------------------

def avahi_xml(port):
    return f"""<?xml version="1.0" standalone='no'?>
<!DOCTYPE service-group SYSTEM "avahi-service.dtd">
<service-group>
  <name replace-wildcards="yes">QBi on %h</name>
  <service><type>{params.APP_BONJOUR_TYPE}</type><port>{port}</port></service>
</service-group>
"""


def unit_text(user, hardware, port, camera_port, python=sys.executable):
    flags = f"--port {port} --camera-port {camera_port}"
    return TEMPLATE.read_text().format(
        user=user, repo=paths.REPO, python=python,
        flags=flags + ("" if hardware else " --dry-run"))


def install(args):
    user = os.environ.get("SUDO_USER")
    if os.geteuid() != 0 or not user or user == "root":
        flag = "" if args.hardware else " --dry-run"
        print("Run it with sudo, from the robot's normal user:\n"
              f"  sudo {sys.executable} -m qbi.app.server --install{flag}")
        return 1
    pwd.getpwnam(user)               # a user that does not exist fails here
    SERVICE_PATH.write_text(unit_text(user, args.hardware, args.port,
                                      args.camera_port))
    if AVAHI_PATH.parent.is_dir():
        AVAHI_PATH.write_text(avahi_xml(args.port))
    else:
        print("avahi is not installed, so the app needs the robot's address "
              "typed in.\nTo fix: sudo apt install avahi-daemon, then "
              "--install again.")
    subprocess.run(["systemctl", "daemon-reload"], check=True)
    subprocess.run(["systemctl", "enable", SERVICE_NAME], check=True)
    subprocess.run(["systemctl", "restart", SERVICE_NAME], check=True)
    print(f"Installed {SERVICE_PATH}, running as {user}"
          + (" with the servos ENABLED." if args.hardware else
             " in DRY RUN (install without --dry-run to move).")
          + f"\nLogs: journalctl -u {SERVICE_NAME} -f")
    return 0


def uninstall():
    if os.geteuid() != 0:
        print(f"Needs root:\n  sudo {sys.executable} -m "
              f"qbi.app.server --uninstall")
        return 1
    subprocess.run(["systemctl", "disable", "--now", SERVICE_NAME])
    for path in (SERVICE_PATH, AVAHI_PATH):
        if path.exists():
            path.unlink()
    subprocess.run(["systemctl", "daemon-reload"])
    print(f"Removed {SERVICE_NAME}.")
    return 0


def build_parser():
    p = argparse.ArgumentParser(
        description="Serve the QBi iPhone/Mac app.",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    add_dry_run(p, "the servos from the app (the scripts run dry)")
    p.add_argument("--sim", action="store_true",
                   help="no robot at all: fake camera, battery, runstop "
                        "and hunt, for working on the app")
    p.add_argument("--port", type=int, default=params.APP_WS_PORT,
                   help=f"WebSocket port (default {params.APP_WS_PORT})")
    p.add_argument("--camera-port", type=int, default=params.APP_CAMERA_PORT,
                   help=f"teleop camera stream port "
                        f"(default {params.APP_CAMERA_PORT})")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--install", action="store_true",
                   help="install and start the systemd service (root)")
    g.add_argument("--uninstall", action="store_true",
                   help="stop and remove the systemd service (root)")
    return p


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.sim:
        if args.install:
            parser.error("--sim is for development: not with --install")
        args.hardware = False          # no robot: nothing to move
    if args.install:
        return install(args)
    if args.uninstall:
        return uninstall()
    if importlib.util.find_spec("websockets") is None:
        print("Needs the websockets package: "
              "sudo apt install python3-websockets")
        return 1
    try:
        return asyncio.run(serve(args))
    except OSError as exc:
        print(f"Could not serve on port {args.port}: {exc}\n"
              f"Is it already running?  systemctl status {SERVICE_NAME}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
