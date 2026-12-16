"""Starts and stops the robot programs, one mode at a time.

    idle     nothing running; the servo bus and the camera are free
    teleop   qbi.app.teleop + the plain camera stream (qbi.vision.view)
    hunt     qbi.app.hunt. No stream: the camera and the CPU are YOLO's

Only one process can own the servo bus and one the camera, so a switch always
waits for the old mode's programs to be gone before starting the new ones.
"""

import asyncio
import collections
import json
import os
import signal
import sys

from qbi import params, paths
from qbi.app.child_link import decode_line

MODES = ("idle", "teleop", "hunt")


def log(message):
    print(f"app_server: {message}", flush=True)


def mode_scripts(mode, hardware=False, sim=False,
                 camera_port=params.APP_CAMERA_PORT):
    """[(name, python arguments)] for a mode. The first one IS the mode: when
    it exits the mode is over. The rest are extras it can live without."""
    # Spelled out both ways: the scripts move the robot unless told not to.
    move = ("--hardware",) if hardware else ("--dry-run",)
    port = ("--port", str(camera_port))
    if mode == "teleop":
        camera = (("-m", "qbi.app.sim", "--camera") + port if sim else
                  ("-m", "qbi.vision.view",
                   "--width", str(params.APP_CAMERA_WIDTH),
                   "--height", str(params.APP_CAMERA_HEIGHT),
                   "--fps", str(params.APP_CAMERA_FPS)) + port)
        return [("teleop", ("-m", "qbi.app.teleop", "--quiet", *move)),
                ("camera", camera)]
    if mode == "hunt":
        if sim:
            return [("hunt", ("-m", "qbi.app.sim", "--hunt"))]
        return [("hunt", ("-m", "qbi.app.hunt",
                          "--lost-grace", f"{params.APP_HUNT_LOST_GRACE_S:g}",
                          *move))]
    return []


def child_env():
    """The server's environment, with the repo importable whatever directory
    the server was started from."""
    env = dict(os.environ)
    old = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = str(paths.REPO) + (os.pathsep + old if old else "")
    return env


class Script:
    """One running child process."""

    def __init__(self, name, process, piped):
        self.name = name
        self.process = process
        # True for the programs that take commands on stdin.
        self.piped = piped
        self.last_lines = collections.deque(maxlen=3)

    @classmethod
    async def start(cls, name, arguments, piped):
        process = await asyncio.create_subprocess_exec(
            sys.executable, "-u", *arguments, cwd=str(paths.REPO),
            env=child_env(),
            stdin=(asyncio.subprocess.PIPE if piped
                   else asyncio.subprocess.DEVNULL),
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
            limit=1 << 20,
            # Its own group: Ctrl+C in the server's terminal must reach the
            # robot once, through us.
            start_new_session=True)
        return cls(name, process, piped)

    @property
    def running(self):
        return self.process.returncode is None

    def send(self, message, droppable=False):
        if not self.piped or not self.running:
            return False
        pipe = self.process.stdin
        if droppable and pipe.transport.get_write_buffer_size() > 4096:
            return False     # it is stuck; stale sticks help nobody
        try:
            pipe.write(json.dumps(message).encode() + b"\n")
        except (OSError, RuntimeError):
            return False
        return True

    def ask_to_quit(self):
        if not self.send({"cmd": "quit"}):
            self.signal(signal.SIGINT)

    def signal(self, number):
        if self.running:
            try:
                self.process.send_signal(number)
            except ProcessLookupError:
                pass

    async def wait(self, timeout):
        """True once it has exited."""
        try:
            await asyncio.wait_for(self.process.wait(), timeout)
            return True
        except asyncio.TimeoutError:
            return False


class ModeRunner:
    """Keeps the running programs matching the mode last asked for.

    `on_sound(name)` is called when a child wants something played, and
    `before_kill()` is awaited before the last resort, SIGKILL, which would
    otherwise leave the servos holding torque with nobody in charge.
    """

    def __init__(self, scripts_for, on_sound=None, before_kill=None):
        self._scripts_for = scripts_for
        self._on_sound = on_sound or (lambda name: None)
        self._before_kill = before_kill
        self.mode = "idle"
        self.phase = "idle"          # idle | starting | running | stopping
        self.robot = None            # the child's last reported state
        self.notice = ""             # why the last mode ended by itself
        self._wanted = "idle"
        self._scripts = []
        self._readers = []
        self._task = None

    # -- what the server calls -------------------------------------------------

    def request(self, mode):
        """Switch to `mode`. Returns at once; the newest request wins."""
        if mode not in MODES:
            raise ValueError(f"unknown mode {mode!r}")
        if mode != "idle":
            self.notice = ""
        self._wanted = mode
        if self._task is None or self._task.done():
            self._task = asyncio.ensure_future(self._reconcile())

    def send(self, message, droppable=False):
        """Pass a command to the mode's program."""
        return bool(self._scripts) and self._scripts[0].send(message, droppable)

    @property
    def camera_running(self):
        """Whether there is a stream to watch."""
        return any(s.name == "camera" and s.running for s in self._scripts)

    async def shutdown(self):
        self.request("idle")
        await self._task

    # -- switching -----------------------------------------------------------

    async def _reconcile(self):
        while self.mode != self._wanted:
            if self._scripts:
                self.phase = "stopping"
                await self._stop_scripts()
            self.mode, self.robot = self._wanted, None
            self.phase = "idle"
            if self.mode != "idle":
                await self._start_scripts()

    async def _start_scripts(self):
        self.phase = "starting"
        log(f"mode {self.mode}: starting")
        for index, (name, arguments) in enumerate(self._scripts_for(self.mode)):
            try:
                script = await Script.start(name, arguments, piped=index == 0)
            except OSError as exc:
                self._end_by_itself(f"could not start {name}: {exc}")
                return
            self._scripts.append(script)
            self._readers.append(
                asyncio.ensure_future(self._follow(script, primary=index == 0)))

    async def _stop_scripts(self):
        log(f"mode {self.mode}: stopping")
        scripts, readers = self._scripts, self._readers
        self._scripts, self._readers = [], []
        for script in scripts:
            script.ask_to_quit()
        await asyncio.gather(*(self._stop(s) for s in scripts))
        await asyncio.gather(*readers)

    async def _stop(self, script):
        if await script.wait(params.APP_QUIT_TIMEOUT_S):
            return
        log(f"{script.name} ignored the request to quit, sending SIGTERM")
        script.signal(signal.SIGTERM)
        if await script.wait(params.APP_TERM_TIMEOUT_S):
            return
        log(f"{script.name} is stuck, killing it")
        if script.piped and self._before_kill is not None:
            await self._before_kill()
        script.signal(signal.SIGKILL)
        await script.process.wait()

    def _end_by_itself(self, why):
        log(f"mode {self.mode} ended: {why}")
        self.notice = why
        self._wanted = "idle"
        if self._task is None or self._task.done():
            self._task = asyncio.ensure_future(self._reconcile())

    # -- listening to a child --------------------------------------------------

    async def _follow(self, script, primary):
        """Read a child's output until it exits."""
        while True:
            try:
                raw = await script.process.stdout.readline()
            except ValueError:
                continue             # an absurdly long line: skip it
            if not raw:
                break
            event, text = decode_line(raw.decode("utf-8", "replace"))
            if text.strip():
                script.last_lines.append(text.strip())
                print(f"[{script.name}] {text}", flush=True)
            if event is not None and script in self._scripts:
                self._event(event)
        code = await script.process.wait()
        if script not in self._scripts:
            return                   # we stopped it
        if primary:
            fault = (self.robot or {}).get("fault")
            self._end_by_itself(fault or _why(script, code))
        else:
            self.notice = f"{script.name} stopped: {_why(script, code)}"
            log(self.notice)

    def _event(self, event):
        if isinstance(event.get("state"), dict):
            self.robot = event["state"]
            if self.phase == "starting":
                self.phase = "running"
                log(f"mode {self.mode}: running")
        if isinstance(event.get("sound"), str):
            self._on_sound(event["sound"])


def _why(script, code):
    tail = " / ".join(script.last_lines)
    return tail or f"{script.name} exited with code {code}"
