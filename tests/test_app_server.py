"""The app server (qbi.app): no robot, no camera, no speaker, no app.

The mode-runner tests start real (tiny, or dry-run) child processes; the
last test talks to `qbi.app.server --sim` over a real WebSocket and is
skipped without the websockets package.
"""

import asyncio
import io
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
import urllib.request

import pytest

import qbi.params as params
from qbi import paths
from qbi.app import mode_runner as mr
from qbi.app.child_link import (
    AppGamepad, ServerLink, ServerVoice, clean_axis, controller_state,
    decode_line, encode_event)
from qbi.app.server import AppServer, Battery, Runstop, avahi_xml, unit_text
from qbi.app.speaker import Speaker
from qbi.behavior.controller import PAD_AXES, PAD_BUTTONS, RobotController
from qbi.monitor.pack_voltage import PackVoltage
from qbi.vision.geometry import TargetBearing


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class FakeVoice:
    available = True
    card = 2

    def __init__(self):
        self.played = []
        self.silenced = 0

    def bark(self, force=False):
        self.played.append("bark")
        return True

    def say(self, name, force=False):
        self.played.append(name)
        return True

    def play_file(self, path):
        self.played.append(Path(path).name)
        return True

    def silence(self):
        self.silenced += 1


class FakePlayer:
    """Popen's shape, with a real pipe so short and blocked writes are real."""

    def __init__(self, command, **_):
        self.command = command
        self.read_fd, write_fd = os.pipe()
        self.stdin = os.fdopen(write_fd, "wb", buffering=0)
        self.terminated = False

    def poll(self):
        return None

    def terminate(self):
        self.terminated = True

    def wait(self, timeout=None):
        return 0


# -- sticks ------------------------------------------------------------------

def test_the_app_pad_is_shaped_like_the_controllers_pad():
    assert set(AppGamepad.AXES) == set(PAD_AXES)
    pad = AppGamepad()
    assert pad.connected and pad.start() is not False
    for name in PAD_BUTTONS:
        assert pad.was_pressed(name) is False


def test_stale_sticks_read_as_centred():
    clock = Clock()
    pad = AppGamepad(clock=clock)
    pad.drive({"left_y": 1.0, "pose": True})
    assert pad.axis("left_y") == 1.0 and pad.button("l2")
    clock.now += params.APP_DRIVE_STALE_S + 0.01
    assert pad.axis("left_y") == 0.0, "kept walking on a dead link"
    assert not pad.button("l2")


def test_no_sticks_yet_is_centred():
    assert AppGamepad().axis("left_y") == 0.0


def test_a_missing_axis_is_centred_not_remembered():
    pad = AppGamepad()
    pad.drive({"left_y": 1.0})
    pad.drive({"right_x": 0.5})
    assert pad.axis("left_y") == 0.0


def test_garbage_axes_are_zero():
    for bad in (None, "1", float("nan"), float("inf"), True, [1]):
        assert clean_axis(bad) == 0.0, bad
    assert clean_axis(5) == 1.0 and clean_axis(-5) == -1.0


def test_the_controller_stops_when_the_link_goes_quiet():
    """Through the real RobotController: a robot out of reach must not walk
    on when the Wi-Fi drops."""
    clock = Clock()
    pad = AppGamepad(clock=clock)
    controller = RobotController(pad=pad, verbose=False)
    controller.gait.set_stand(True)
    for _ in range(100):
        pad.drive({"left_y": 1.0})
        controller.step()
    assert controller.gait.stride_mm > 5
    clock.now += 1.0
    for _ in range(150):
        controller.step()
    assert abs(controller.gait.stride_mm) < 0.5, controller.gait.stride_mm


def test_quit_works_on_a_dead_link():
    pad = AppGamepad()
    controller = RobotController(pad=pad, verbose=False)
    controller.running = True
    pad.press("options")
    controller.step()
    assert controller.running is False


def test_controller_state_for_the_app():
    controller = RobotController(verbose=False)
    assert controller_state(controller) == {
        "standing": False, "torque": True, "fault": ""}
    controller.gait.set_stand(True)
    controller.runstopped = True
    state = controller_state(controller)
    assert state["standing"] and not state["torque"]


# -- the pipe --------------------------------------------------------------------

def test_events_survive_being_printed_mid_line():
    """print() writes its text and its newline separately, so an event from
    another thread can land between them."""
    event, text = decode_line("  some log" + encode_event({"sound": "bark"}))
    assert event == {"sound": "bark"} and text == "  some log"


def test_ordinary_lines_are_not_events():
    for line in ("hello\n", "@qbi not json\n", ""):
        assert decode_line(line)[0] is None


def test_the_server_dying_means_quit():
    quits = []
    link = ServerLink(stdin=io.StringIO('{"cmd": "drive"}\nnot json\n[]\n'),
                      stdout=io.StringIO())
    link.on("quit", quits.append)
    link.start()
    assert link.closed.wait(2.0)
    time.sleep(0.05)
    assert len(quits) == 1


def test_a_child_barks_through_the_server():
    out = io.StringIO()
    voice = ServerVoice(ServerLink(stdin=io.StringIO(), stdout=out))
    voice.bark()
    voice.say_and_wait("battery_critical")
    events = [decode_line(line)[0] for line in out.getvalue().splitlines()]
    assert events == [{"sound": "bark"}, {"sound": "battery_critical"}]


# -- speaker -----------------------------------------------------------------------

def speaker_rig():
    clock, voice, players = Clock(), FakeVoice(), []

    def popen(command, **kwargs):
        players.append(FakePlayer(command, **kwargs))
        return players[-1]
    return clock, voice, players, Speaker(voice=voice, popen=popen, clock=clock)


def test_microphone_audio_reaches_the_player():
    _, voice, players, speaker = speaker_rig()
    speaker.start_talk()
    speaker.feed(b"\x01\x02" * 320)
    assert os.read(players[0].read_fd, 4096) == b"\x01\x02" * 320
    assert "plughw:2,0" in players[0].command and "16000" in players[0].command


def test_talking_wins_over_a_bark():
    _, voice, players, speaker = speaker_rig()
    speaker.bark()
    silenced = voice.silenced
    speaker.start_talk()
    assert voice.silenced == silenced + 1, "bark still holds the device"
    assert speaker.bark() is False
    speaker.stop_talk()


def test_a_new_talk_frees_the_device_from_the_last_one():
    _, _, players, speaker = speaker_rig()
    speaker.start_talk()
    speaker.start_talk()
    assert len(players) == 2 and players[0].terminated


def test_mashed_bark_does_not_overlap():
    clock, voice, _, speaker = speaker_rig()
    speaker.bark()
    speaker.bark()
    assert voice.played == ["bark"]
    clock.now += 2
    speaker.bark()
    assert voice.played == ["bark", "bark"]


def test_a_network_burst_does_not_become_lasting_delay():
    _, _, _, speaker = speaker_rig()
    speaker.start_talk()
    for _ in range(100):                       # 2 s of audio, all at once
        speaker.feed(b"\0" * 640)
    assert speaker.dropped_bytes > 100 * 640 * 0.6
    assert speaker._queued_until - 100.0 <= params.APP_MAX_QUEUED_AUDIO_S + 0.021


def test_samples_never_split():
    """A full pipe takes part of a chunk. The rest must go out first, or
    every later sample is made of two halves."""
    clock, _, players, speaker = speaker_rig()
    speaker.start_talk()
    sent = bytearray()
    for i in range(200):
        chunk = bytes([i, 255 - i]) * 501
        dropped = speaker.dropped_bytes
        speaker.feed(chunk + b"\x07")          # an odd trailing byte, too
        if speaker.dropped_bytes == dropped:
            sent += chunk
        clock.now += 0.05
    got = bytearray()
    os.set_blocking(players[0].read_fd, False)
    while True:
        try:
            got += os.read(players[0].read_fd, 65536)
        except BlockingIOError:
            if not speaker._pending:
                break
            speaker.feed(b"")
    assert got == sent


def test_a_silent_talk_ends():
    clock, _, _, speaker = speaker_rig()
    speaker.start_talk()
    assert not speaker.expire()
    clock.now += params.APP_TALK_STALE_S + 0.1
    assert speaker.expire() and not speaker.talking


def test_voice_silence_cuts_off_the_last_sound(monkeypatch):
    from qbi.monitor import voice as voice_module

    started = []

    class Player(FakePlayer):
        def __init__(self, command, **kwargs):
            super().__init__(command, **kwargs)
            started.append(self)

    monkeypatch.setattr(voice_module.subprocess, "Popen", Player)
    voice = voice_module.Voice(card=2, verbose=False)
    voice._mpg123 = "/usr/bin/mpg123"
    assert voice.bark(force=True)
    voice.silence()
    assert started[0].terminated
    voice.silence()                            # nothing playing: no-op


# -- battery ------------------------------------------------------------------------

class FakeINA226:
    def __init__(self, volts):
        self.raw = round(volts / 1.25e-3).to_bytes(2, "big")

    def writeto_then_readfrom(self, address, out, into):
        assert address == params.PACK_MONITOR_I2C_ADDRESS and out == b"\x02"
        into[:] = self.raw

    def deinit(self):
        pass


def test_pack_voltage_decodes_the_register():
    pack = PackVoltage(i2c=FakeINA226(7.4))
    assert pack.available and abs(pack.read() - 7.4) < 1e-3
    pack.close()


def test_no_phat_is_not_an_error():
    pack = PackVoltage(bus=250)
    assert not pack.available and pack.read() is None


def test_one_sag_does_not_move_the_percentage():
    volts = [8.4] * 6
    battery = Battery(lambda: volts.pop())
    for _ in range(5):
        battery.poll()
    volts[:] = [6.0]
    battery.poll()
    assert battery.status() == {"percent": 100, "voltage": 8.4}


def test_battery_goes_unknown_rather_than_stale():
    reading = [8.0]
    battery = Battery(lambda: reading[0])
    battery.poll()
    reading[0] = None
    battery.poll()
    assert battery.status() is not None, "one missed read is nothing"
    battery.poll()
    battery.poll()
    assert battery.status() is None


# -- what runs in each mode ---------------------------------------------------------

def test_nothing_moves_without_hardware():
    """The scripts move the robot by default, so a dry run must say so."""
    from qbi.demos.bark import build_parser as bark
    from qbi.demos.walk_keyboard import build_parser as walk
    parsers = {"teleop": walk(), "hunt": bark()}
    for mode in mr.MODES:
        for name, arguments in mr.mode_scripts(mode):
            if name in parsers:
                assert "--dry-run" in arguments
                assert not parsers[name].parse_args(arguments[2:]).hardware
        moving = [a for _, a in mr.mode_scripts(mode, hardware=True)]
        if moving:
            assert "--dry-run" not in moving[0]


def test_the_real_programs_accept_their_arguments():
    """The flags are plain strings here; a renamed one must fail in a test,
    not on the robot."""
    from qbi.demos.bark import build_parser as bark
    from qbi.demos.walk_keyboard import build_parser as walk
    from qbi.vision.view import build_parser as view

    (_, t), (_, c) = mr.mode_scripts("teleop", hardware=True)
    assert t[:2] == ("-m", "qbi.app.teleop") and c[:2] == ("-m", "qbi.vision.view")
    args = walk().parse_args(t[2:])
    assert args.hardware and args.ramp > 0
    args = view().parse_args(c[2:])
    assert (args.width, args.height, args.fps, args.port) == (640, 360, 30, 8080)

    (_, h), = mr.mode_scripts("hunt", hardware=True)
    assert h[:2] == ("-m", "qbi.app.hunt")
    args = bark().parse_args(h[2:])
    assert args.hardware and not args.no_bark
    assert args.lost_grace == params.APP_HUNT_LOST_GRACE_S == 8.0
    assert not args.stream, "the hunt must not spend CPU on a stream"


def test_sim_uses_the_stand_ins():
    (_, t), (_, c) = mr.mode_scripts("teleop", sim=True, camera_port=1234)
    assert t[:2] == ("-m", "qbi.app.teleop")
    assert c == ("-m", "qbi.app.sim", "--camera", "--port", "1234")
    assert mr.mode_scripts("hunt", sim=True) == [
        ("hunt", ("-m", "qbi.app.sim", "--hunt"))]


def test_children_can_import_qbi_from_anywhere():
    assert mr.child_env()["PYTHONPATH"].split(os.pathsep)[0] == str(paths.REPO)


def test_the_protocol_constants():
    """PROTOCOL.md is the contract with an app already built."""
    assert params.APP_PROTOCOL_VERSION == 1
    assert params.APP_WS_PORT == 8765 and params.APP_CAMERA_PORT == 8080
    assert params.APP_CAMERA_PATH == "/view/stream.mjpg"
    assert params.APP_BONJOUR_TYPE == "_qbi._tcp"
    assert params.APP_DRIVE_STALE_S == 0.3 and params.APP_DRIVER_HOLD_S == 1.0
    assert params.APP_TELEOP_ORPHAN_S == 30.0
    assert params.APP_MAX_QUEUED_AUDIO_S == 0.6 and params.APP_TALK_STALE_S == 2.0
    assert params.APP_PCM_RATE == 16000
    protocol = (paths.PACKAGE / "app" / "PROTOCOL.md").read_text()
    assert params.APP_CAMERA_PATH in protocol and params.APP_BONJOUR_TYPE in protocol


def test_service_files():
    unit = unit_text("qbi", True, 8765, 8080, python="/usr/bin/python3")
    assert "User=qbi\n" in unit and f"WorkingDirectory={paths.REPO}\n" in unit
    assert ("ExecStart=/usr/bin/python3 -u -m qbi.app.server --port 8765 "
            "--camera-port 8080\n") in unit
    assert "{" not in unit.split("[Service]")[1], "unfilled field"
    assert "--dry-run\n" in unit_text("qbi", False, 1, 2).split("[Service]")[1]
    assert "<port>8765</port>" in avahi_xml(8765)
    assert "<type>_qbi._tcp</type>" in avahi_xml(8765)


# -- server rules, with a fake runner ----------------------------------------------------

class FakeRunner:
    def __init__(self, mode="teleop"):
        self.mode, self.phase = mode, "running"
        self.robot, self.notice, self.camera_running = None, "", True
        self.sent, self.requested = [], []

    def send(self, message, droppable=False):
        self.sent.append(message)
        return True

    def request(self, mode):
        self.requested.append(mode)


class FakeClient:
    def __init__(self):
        self.got = []

    async def send(self, text):
        self.got.append(json.loads(text))


class FakeRunstop:
    def __init__(self, works=True):
        self.works, self.calls = works, []

    def state(self):
        return "run"

    async def engage(self, on):
        self.calls.append(on)
        return self.works


def server_rig(mode="teleop", runstop_works=True):
    clock = Clock()
    app = AppServer(FakeRunner(mode), speaker_rig()[3], Battery(lambda: 8.0),
                    FakeRunstop(runstop_works), clock=clock)
    return clock, app


def command(app, client, **message):
    asyncio.run(app._command(client, json.dumps(message)))


def test_the_status_message():
    _, app = server_rig()
    app.battery.poll()
    status = app.status()
    assert status == {
        "type": "status", "protocol": 1, "mode": "teleop", "phase": "running",
        "hardware": False, "battery": {"percent": 83, "voltage": 8.0},
        "camera": {"running": True, "port": 8080, "path": "/view/stream.mjpg"},
        "robot": None, "runstop": "run", "speaker": True, "talking": False,
        "sounds": ["bark", "faah", "stomp", "quack"], "notice": ""}


def test_two_phones_do_not_fight_over_the_sticks():
    clock, app = server_rig()
    first, second = FakeClient(), FakeClient()
    command(app, first, type="drive", left_y=1.0)
    command(app, second, type="drive", left_y=-1.0)
    assert [m["left_y"] for m in app.runner.sent] == [1.0]
    clock.now += params.APP_DRIVER_HOLD_S + 0.1
    command(app, second, type="drive", left_y=-1.0)
    assert app.runner.sent[-1]["left_y"] == -1.0, "never handed over"


def test_a_drive_screen_left_open_does_not_hold_the_sticks():
    """An idle device sends centred sticks 20 times a second, forever."""
    clock, app = server_rig()
    idle, driver = FakeClient(), FakeClient()
    command(app, idle, type="drive")
    command(app, driver, type="drive", left_y=1.0)
    assert app.runner.sent[-1]["left_y"] == 1.0, "the idle one kept control"
    for _ in range(40):
        clock.now += 0.05
        command(app, idle, type="drive")
        command(app, driver, type="drive", left_y=1.0)
    assert all(m["left_y"] == 1.0 for m in app.runner.sent[1:]), \
        "the idle device's centred sticks stopped the walk"
    command(app, driver, type="drive")
    assert app.runner.sent[-1]["left_y"] == 0.0, "the driver can stop"


def test_a_drive_carries_every_axis_and_the_pose():
    _, app = server_rig()
    command(app, FakeClient(), type="drive", left_x=0.5, pose=True)
    assert app.runner.sent == [{"cmd": "drive", "left_x": 0.5, "left_y": 0.0,
                                "right_x": 0.0, "pose": True}]


def test_sticks_only_reach_teleop():
    _, app = server_rig("hunt")
    command(app, FakeClient(), type="drive", left_y=1.0)
    assert app.runner.sent == []


def test_bad_messages_get_an_error_not_a_crash():
    _, app = server_rig()
    client = FakeClient()
    for text in ("nope", "[]", "{}", "3", '{"type": "fly"}',
                 '{"type": "mode", "mode": "dance"}',
                 '{"type": "mode", "mode": []}',
                 '{"type": "button", "name": {}}'):
        before = len(client.got)
        asyncio.run(app._command(client, text))
        assert client.got[before]["type"] == "error", text
    assert app.runner.requested == []


def test_stand_only_in_teleop_and_bark_anywhere():
    _, app = server_rig("hunt")
    client = FakeClient()
    command(app, client, type="button", name="stand")
    assert client.got[-1]["type"] == "error" and app.runner.sent == []
    command(app, client, type="button", name="bark")
    assert app.speaker.voice.played == ["bark"]


def test_the_sounds_are_there_and_play():
    clock, voice, _, speaker = speaker_rig()
    assert speaker.sounds() == list(params.APP_SOUNDS), "a sound file is missing"
    assert speaker.play("quack") and voice.played == ["duck-quack.mp3"]
    assert not speaker.play("quack"), "mashed: within the gap"
    clock.now += params.APP_SOUND_MIN_GAP_S
    assert speaker.play("faah") and voice.silenced >= 2, "cuts off the last"
    assert speaker.play("bark") and voice.played[-1] == "bark"
    assert not speaker.play("whistle")
    speaker.start_talk()
    clock.now += 10
    assert not speaker.play("stomp"), "a talk wins"


def test_the_app_can_play_the_sounds():
    _, app = server_rig("hunt")
    client = FakeClient()
    command(app, client, type="sound", name="stomp")
    command(app, client, type="sound", name="whistle")
    assert app.speaker.voice.played == ["thud-sound.mp3"]
    assert client.got[-1]["type"] == "error"


def test_stop_without_the_daemon_still_stops():
    """Teleop only sits down: ending the mode would take the camera too."""
    for mode, sent, requested in (("teleop", [{"cmd": "sit"}], []),
                                  ("hunt", [], ["idle"])):
        _, app = server_rig(mode, runstop_works=False)
        client = FakeClient()
        command(app, client, type="runstop", engage=True)
        assert app.runner.sent == sent and app.runner.requested == requested
        assert client.got[-1]["type"] == "error"


def test_stop_with_the_daemon_keeps_the_mode():
    """The daemon cuts torque and the program resumes after it clears, so
    ending the mode as well would lose the task for nothing."""
    _, app = server_rig()
    command(app, FakeClient(), type="runstop", engage=True)
    assert app.runstop.calls == [True] and app.runner.requested == []


def test_abandoned_teleop_sits_down_but_a_hunt_goes_on():
    for mode, expected in (("teleop", ["idle"]), ("hunt", [])):
        clock, app = server_rig(mode)
        app.housekeeping(clock.now)
        app.housekeeping(clock.now + params.APP_TELEOP_ORPHAN_S + 1)
        assert app.runner.requested == expected, mode


def test_only_the_talker_is_heard():
    _, app = server_rig()
    first, second = FakeClient(), FakeClient()
    command(app, first, type="talk", on=True)
    command(app, second, type="talk", on=True)
    assert second.got[-1]["type"] == "error"
    command(app, second, type="talk", on=False)
    assert app.speaker.talking, "someone else hung up the talk"


def test_no_daemon_reads_as_unavailable():
    class NoFile:
        lease_s = 0.5

        def snapshot(self):
            return None
    assert Runstop(reader=NoFile()).state() == "unavailable"


def test_runstop_requests_go_to_the_daemon():
    asked = []

    def request(command):
        asked.append(command)
        return {"state": "stopped"} if command == "trigger" else None

    runstop = Runstop(reader=object(), request=request)
    assert asyncio.run(runstop.engage(True)) is True
    assert asyncio.run(runstop.engage(False)) is False, "no reply = no daemon"
    assert asked == ["trigger", "clear"]


# -- walk_keyboard's hooks -------------------------------------------------------------

def test_walk_keyboard_takes_the_apps_pad_voice_and_reports_its_controller():
    from qbi.demos import walk_keyboard

    pad, seen = AppGamepad(), []
    voice = ServerVoice(ServerLink(stdin=io.StringIO(), stdout=io.StringIO()))

    def on_controller(controller):
        seen.append(controller)
        pad.press("cross")                    # stand
        pad.press("options")                  # then quit

    code = walk_keyboard.main(["--dry-run", "--quiet", "--duration", "2"], pad=pad,
                              voice=voice, on_controller=on_controller)
    assert code == 0
    controller, = seen
    assert controller.pad is pad and controller.voice is voice
    assert controller.gait.standing and controller.ramp_seconds == 1.5


def test_walk_keyboard_without_hooks_uses_the_keyboard(monkeypatch):
    from qbi.demos import walk_keyboard

    used = []
    monkeypatch.setattr(walk_keyboard, "_run",
                        lambda args, pad, voice, on_controller: used.append(
                            (pad, voice, on_controller)) or 0)
    assert walk_keyboard.main(["--dry-run", "--quiet"]) == 0
    pad, voice, on_controller = used[0]
    assert isinstance(pad, walk_keyboard.KeyboardHandler)
    assert voice is None and on_controller is None


# -- qbi.vision.view ----------------------------------------------------------------------

def test_camera_view_options():
    from qbi.vision import view

    args = view.build_parser().parse_args([])
    assert (args.width, args.height, args.fps) == (1280, 720, 30)
    assert args.port == params.CAMERA_STREAM_PORT
    args = view.build_parser().parse_args(
        ["--width", "640", "--height", "360", "--fps", "15", "--port", "9000"])
    assert (args.width, args.height, args.fps, args.port) == (640, 360, 15, 9000)
    for bad in (["--width", "0"], ["--fps", "-1"], ["--port", "70000"]):
        with pytest.raises(SystemExit):
            view.main(bad)


def test_the_stream_answers_the_apps_path():
    from qbi.vision.stream import MJPEGServer

    port = free_port()
    server = MJPEGServer(port=port).start()
    try:
        for path in ("/stream.mjpg", params.APP_CAMERA_PATH):
            request = urllib.request.Request(f"http://127.0.0.1:{port}{path}")
            with urllib.request.urlopen(request, timeout=5) as reply:
                assert reply.headers["Content-Type"].startswith(
                    "multipart/x-mixed-replace")
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(f"http://127.0.0.1:{port}/nope", timeout=5)
    finally:
        server.stop()


def test_libcamera_env_is_loaded_once(tmp_path):
    from qbi.vision.libcamera_env import LOADED_FLAG, libcamera_env

    env_file = tmp_path / "env.sh"
    env_file.write_text(
        "# comment\n"
        "export LD_LIBRARY_PATH=/opt/lc/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}\n"
        "export GST_PLUGIN_PATH=/opt/lc/gst${GST_PLUGIN_PATH:+:$GST_PLUGIN_PATH}\n")
    env = libcamera_env({"LD_LIBRARY_PATH": "/usr/lib"}, env_file)
    assert env["LD_LIBRARY_PATH"] == "/opt/lc/lib:/usr/lib"
    assert env["GST_PLUGIN_PATH"] == "/opt/lc/gst" and env[LOADED_FLAG] == "1"
    assert libcamera_env(env, env_file) is None, "would re-exec forever"
    assert libcamera_env({}, tmp_path / "missing.sh") is None


# -- bark.py's hooks, and the hunt as the server runs it ---------------------------------

class StubVisionProcess:
    """VisionProcess without camera or YOLO: nobody for 0.6 s, then a person
    far away and dead ahead."""

    available = True

    def __init__(self, **_):
        self.started = time.monotonic()

    def start(self):
        return self

    def stop(self):
        pass

    def latest(self):
        if time.monotonic() - self.started < 0.6:
            return None, float("inf"), 0
        return TargetBearing(0.0, 0.0, 0.0, 0.2, 0.9), 0.0, 1

    def annotated_frame(self):
        return None


def test_bark_demo_hooks(monkeypatch):
    from qbi.demos import bark
    from qbi.vision import process

    monkeypatch.setattr(process, "VisionProcess", StubVisionProcess)
    stop, seen = threading.Event(), []
    voice = FakeVoice()

    def on_behavior(behavior):
        seen.append(behavior)
        threading.Timer(1.5, stop.set).start()

    started = time.monotonic()
    code = bark.main(["--dry-run", "--no-eyes", "--quiet", "--duration", "20"], voice=voice,
                     stop=stop, on_behavior=on_behavior)
    assert code == 0 and time.monotonic() - started < 10, "stop was ignored"
    behavior, = seen
    assert behavior.voice is voice and behavior.stop is stop
    assert behavior.state == "approaching"
    assert "bark" in voice.played


def test_a_stopped_follower_does_not_even_stand():
    from qbi.behavior.follow import FollowingPerson

    controller = RobotController(verbose=False)
    stop = threading.Event()
    stop.set()
    behavior = FollowingPerson(controller, StubVisionProcess(), stop=stop,
                               verbose=False)
    behavior.run(duration=5.0)
    assert not controller.gait.standing and controller.tick == 0


def test_the_hunt_searches_follows_barks_and_quits(monkeypatch):
    """All of the bark demo as the server runs it, dry, vision stubbed."""
    from qbi.app import hunt
    from qbi.vision import process

    monkeypatch.setattr(process, "VisionProcess", StubVisionProcess)
    read_fd, write_fd = os.pipe()
    out = io.StringIO()
    monkeypatch.setattr(sys, "stdin", os.fdopen(read_fd))
    monkeypatch.setattr(sys, "stdout", out)
    sigterm = signal.getsignal(signal.SIGTERM)
    quitter = threading.Timer(2.5, os.write, (write_fd, b'{"cmd": "quit"}\n'))
    quitter.start()
    try:
        (_, arguments), = mr.mode_scripts("hunt")
        code = hunt.main([*arguments[2:], "--no-eyes"])
    finally:
        signal.signal(signal.SIGTERM, sigterm)
        os.close(write_fd)
    events = [e for e in (decode_line(x)[0] for x in out.getvalue().splitlines())
              if e]
    activities = [e["state"]["activity"] for e in events if "state" in e]
    assert code == 0, out.getvalue()
    assert activities[0] == "searching" and activities[-1] == "approaching", activities
    assert {"sound": "bark"} in events


def test_the_sim_hunt_walks_through_the_real_states():
    from qbi.app import sim

    states = {sim.activity_at(t / 10) for t in range(170)}
    assert states == {"searching", "approaching", "arrived", "backing off", "lost"}


# -- mode runner, with real (tiny) processes ------------------------------------------------

STATE = "print('@qbi {\"state\": {\"n\": 1}}')\n"
POLITE = ("-c", "import sys\n" + STATE +
          "for l in sys.stdin:\n  if 'quit' in l: break\n")
CRASHES = ("-c", STATE + "print('camera on fire'); raise SystemExit(3)")
DEAF = ("-c", "import signal,time\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
        + STATE + "time.sleep(60)")


async def until(condition, timeout=20.0, what="condition"):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, f"timed out waiting for {what}"
        await asyncio.sleep(0.02)


def test_modes_never_overlap():
    async def scenario():
        runner = mr.ModeRunner(lambda mode: [] if mode == "idle"
                               else [(mode, POLITE)])
        runner.request("teleop")
        await until(lambda: runner.phase == "running", what="teleop")
        old = runner._scripts[0]
        runner.request("hunt")
        await until(lambda: runner.mode == "hunt" and runner._scripts,
                    what="hunt")
        assert not old.running, "the new mode started over the old one"
        assert old.process.returncode == 0, "it was killed, not asked"
        await runner.shutdown()
        assert runner.mode == "idle" and not runner._scripts
    asyncio.run(scenario())


def test_a_crash_returns_to_idle_and_says_why():
    async def scenario():
        runner = mr.ModeRunner(lambda mode: [] if mode == "idle"
                               else [(mode, CRASHES)])
        runner.request("teleop")
        await until(lambda: runner.notice and runner.mode == "idle",
                    what="idle")
        assert "camera on fire" in runner.notice, runner.notice
        runner.request("idle")
        assert runner.notice, "the reason must outlive the mode"
    asyncio.run(scenario())


def test_losing_the_camera_does_not_end_teleop():
    async def scenario():
        runner = mr.ModeRunner(lambda mode: [] if mode == "idle" else
                               [(mode, POLITE), ("camera", CRASHES)])
        runner.request("teleop")
        await until(lambda: "camera" in runner.notice, what="the notice")
        assert runner.mode == "teleop" and not runner.camera_running
        await runner.shutdown()
    asyncio.run(scenario())


def test_a_stuck_script_is_killed_after_the_runstop(monkeypatch):
    calls = []

    async def before_kill():
        calls.append("runstop")

    async def scenario():
        runner = mr.ModeRunner(lambda mode: [] if mode == "idle"
                               else [(mode, DEAF)], before_kill=before_kill)
        runner.request("teleop")
        await until(lambda: runner.phase == "running", what="the script")
        script = runner._scripts[0]
        await runner.shutdown()
        assert not script.running and calls == ["runstop"]

    monkeypatch.setattr(params, "APP_QUIT_TIMEOUT_S", 0.3)
    monkeypatch.setattr(params, "APP_TERM_TIMEOUT_S", 0.3)
    asyncio.run(scenario())


def test_sit_is_not_a_toggle():
    """The real teleop program, dry: two stops in a row must not stand it
    up, and a stick held meanwhile must not walk it."""
    async def scenario():
        runner = mr.ModeRunner(lambda mode: mr.mode_scripts(mode)[:1])
        runner.request("teleop")
        await until(lambda: runner.phase == "running", what="teleop")
        runner.send({"cmd": "button", "name": "stand"})
        await until(lambda: runner.robot["standing"], what="standing")
        for _ in range(2):
            runner.send({"cmd": "sit"})
            for _ in range(15):
                runner.send({"cmd": "drive", "left_y": 1.0})
                await asyncio.sleep(0.05)
            assert runner.robot["standing"] is False
        assert runner.mode == "teleop"
        await runner.shutdown()
    asyncio.run(scenario())


# -- the whole thing, as the app sees it ------------------------------------------------------

def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_the_app_can_drive_hunt_and_watch(tmp_path):
    websockets = pytest.importorskip("websockets")
    port, camera_port = free_port(), free_port()
    seen = {}

    async def scenario():
        # Started from elsewhere, as systemd or a user might.
        process = await asyncio.create_subprocess_exec(
            sys.executable, "-m", "qbi.app.server", "--sim",
            "--port", str(port), "--camera-port", str(camera_port),
            cwd=str(tmp_path), env=dict(os.environ, PYTHONPATH=str(paths.REPO)),
            stdout=asyncio.subprocess.DEVNULL)
        try:
            for _ in range(200):
                try:
                    ws = await websockets.connect(f"ws://127.0.0.1:{port}")
                    break
                except OSError:
                    await asyncio.sleep(0.1)

            async def status_where(condition, what, keep_driving=False):
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    if keep_driving:
                        await ws.send(json.dumps(
                            {"type": "drive", "left_y": 1.0}))
                    s = json.loads(await asyncio.wait_for(ws.recv(), 5))
                    if s["type"] == "status":
                        seen.update(s)
                        if condition(s):
                            return s
                raise AssertionError(f"never saw {what}; last {seen}")

            first = await status_where(lambda s: s["battery"], "a battery")
            assert first["protocol"] == params.APP_PROTOCOL_VERSION
            assert first["mode"] == "idle" and 0 < first["battery"]["percent"] <= 100
            assert first["hardware"] is False

            await ws.send(json.dumps({"type": "mode", "mode": "teleop"}))
            s = await status_where(lambda s: s["phase"] == "running", "teleop")
            assert s["robot"]["standing"] is False
            assert s["robot"]["activity"] == "driving"
            await ws.send(json.dumps({"type": "button", "name": "stand"}))
            await status_where(lambda s: (s["robot"] or {}).get("standing"),
                               "the robot standing", keep_driving=True)

            def first_jpeg():
                url = f"http://127.0.0.1:{camera_port}{s['camera']['path']}"
                with urllib.request.urlopen(url, timeout=5) as r:
                    return r.read(20000)
            loop = asyncio.get_running_loop()
            data = b""
            for attempt in range(50):
                try:
                    data = await loop.run_in_executor(None, first_jpeg)
                    break
                except OSError:
                    await asyncio.sleep(0.1)
            assert b"\xff\xd8" in data, "no JPEG in the stream"

            for engage, state in ((True, "stopped"), (False, "run")):
                await ws.send(json.dumps({"type": "runstop", "engage": engage}))
                s = await status_where(lambda s: s["runstop"] == state, state)
                assert s["mode"] == "teleop" and s["camera"]["running"], (
                    "a stop took the camera with it")

            await ws.send(json.dumps({"type": "mode", "mode": "hunt"}))
            s = await status_where(lambda s: s["mode"] == "hunt" and
                                   (s["robot"] or {}).get("activity") == "searching",
                                   "the hunt")
            assert not s["camera"]["running"]
            await ws.send(json.dumps({"type": "mode", "mode": "idle"}))
            await status_where(lambda s: s["mode"] == "idle", "idle")
            await ws.close()
        finally:
            process.terminate()
            assert await asyncio.wait_for(process.wait(), 30) == 0
    asyncio.run(scenario())


def test_the_server_says_what_it_needs_without_websockets():
    """No websockets installed: a clear message, not a traceback."""
    out = subprocess.run(
        [sys.executable, "-c",
         "import importlib.util, sys; "
         "importlib.util.find_spec = lambda name, *a: None; "
         "from qbi.app.server import main; sys.exit(main(['--sim']))"],
        cwd=paths.REPO, capture_output=True, text=True, timeout=60)
    assert out.returncode == 1 and "python3-websockets" in out.stdout
