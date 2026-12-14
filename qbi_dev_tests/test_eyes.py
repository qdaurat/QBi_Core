#!/usr/bin/env python3
"""qbi_eyes checks. No panel, no I2C.

    python3 qbi_dev_tests/test_eyes.py

What is pinned: the pixel -> chip-byte packing (get it wrong and the eye is
scrambled, not just rotated); the gaze sign (+x is the ROBOT's left, so both
pupils move to YOUR right); that a mood mirrors between the eyes while gaze
does not; that resting eyes send nothing over I2C; and that every mood and
gesture is reachable from the CLI and the socket.
"""

import os
import random
import sys
import time
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_eyes.animator import EyeAnimator  # noqa: E402
from qbi_eyes.command_link import CommandServer, EyesClient  # noqa: E402
from qbi_eyes.eye_shape import FIELDS, SIDES, EyeShape  # noqa: E402
from qbi_eyes.gestures import GESTURES, duration  # noqa: E402
from qbi_eyes.idle_life import BLINK_EVERY_S  # noqa: E402
from qbi_eyes.moods import MOODS, mood_eyes  # noqa: E402
from qbi_eyes.qbi_eyes import build_parser  # noqa: E402
from qbi_eyes.renderer import CX, CY, W, render  # noqa: E402
from qbi_eyes.ssd1306 import SSD1306, dirty_windows, pack  # noqa: E402
import qbi_eyes.qbi_eyes as eyes_main  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

GAZES = [(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)]


class FakeClock:
    t = 0.0

    def __call__(self):
        return self.t


class FakePanel:
    def __init__(self):
        self.calls, self.frames = 0, []

    def show(self, rows):
        self.calls += 1
        if not self.frames or rows != self.frames[-1]:
            self.frames.append(list(rows))

    def close(self):
        pass


def run_for(eyes, clock, seconds, frame=1 / 30):
    end = clock.t + seconds
    while clock.t < end:
        eyes.step()
        clock.t += frame


def lit(rows):
    return sum(1 for row in rows if row)


def one_run(row):
    """True if the set bits are a single unbroken run (no pupil hole)."""
    if row:
        row >>= (row & -row).bit_length() - 1
    return (row & (row + 1)) == 0


def mirror(row):
    return int(format(row, "064b")[::-1], 2)


def pupil_centre(shape, side):
    """Mean (x, y) of the pixels the pupil blacks out."""
    white = render(replace(shape, pupil=0.0), side)
    eye = render(shape, side)
    hole = [(x, y) for y, (w, e) in enumerate(zip(white, eye))
            for x in range(W) if (w & ~e) >> x & 1]
    return (sum(x for x, _ in hole) / len(hole) + 0.5,
            sum(y for _, y in hole) / len(hole) + 0.5)


# -- drawing ---------------------------------------------------------------

def test_pack_puts_each_pixel_in_its_chip_byte():
    """Portrait row y is chip column y; pixel x is bit x%8 of page x//8."""
    rows = [0] * 128
    rows[5] = 1 << 19
    frame = pack(rows)
    assert len(frame) == 1024
    assert frame[2 * 128 + 5] == 1 << 3
    assert sum(1 for b in frame if b) == 1


def test_every_mood_fits_the_panel_and_is_visible():
    for name in MOODS:
        for side, shape in mood_eyes(name).items():
            rows = render(shape, side)
            assert len(rows) == 128, name
            assert all(0 <= r < 1 << 64 for r in rows), name
            assert lit(rows) > 20, f"{name}: the {side} eye is nearly gone"


def test_a_shut_eye_is_a_clean_line():
    rows = render(EyeShape(open=0.0))
    assert 1 <= lit(rows) <= 3, lit(rows)
    assert all(one_run(r) for r in rows), "the pupil punched a hole in it"


def test_an_open_eye_has_a_pupil():
    assert not one_run(render(EyeShape())[int(CY)])


def test_the_pupil_never_touches_the_outline():
    """White all round the pupil at every gaze extreme -- a dot, not a notch."""
    for name in MOODS:
        for side, shape in mood_eyes(name).items():
            bare = replace(shape, lid_top=0.0, lid_slant=0.0, lid_bottom=0.0)
            for gx, gy in GAZES:
                s = replace(bare, gaze_x=gx, gaze_y=gy)
                white = render(replace(s, pupil=0.0), side)
                for y, (w, e) in enumerate(zip(white, render(s, side))):
                    ok = w == 0 or (e & -e == w & -w
                                    and e.bit_length() == w.bit_length())
                    assert ok, f"{name} {side} gaze ({gx}, {gy}) row {y}"


def test_a_mood_mirrors_between_the_eyes():
    for name, spec in MOODS.items():
        if "left" in spec or "right" in spec:
            continue                        # deliberately lopsided
        eyes = {s: replace(e, gaze_x=0.0) for s, e in mood_eyes(name).items()}
        left = render(eyes["left"], "left")
        right = render(eyes["right"], "right")
        assert left == [mirror(r) for r in right], name


def test_positive_gaze_moves_both_pupils_to_the_robots_left():
    """+x is the robot's left = YOUR right as you face it = canvas +x. A
    plain mirror of one eye would send the two pupils opposite ways."""
    for side in SIDES:
        x, _ = pupil_centre(EyeShape(gaze_x=1.0), side)
        assert x > CX + 5, f"{side} eye looked the wrong way (x={x:.1f})"


def test_positive_gaze_y_looks_up():
    _, y = pupil_centre(EyeShape(gaze_y=1.0), "left")
    assert y < CY - 5, y


def test_sad_droops_the_outer_corners_and_angry_the_inner():
    def top_edge(rows, x):
        return next(y for y, r in enumerate(rows) if r >> x & 1)

    for side in SIDES:
        outer, inner = (46, 17) if side == "left" else (17, 46)
        sad = render(mood_eyes("sad")[side], side)
        angry = render(mood_eyes("angry")[side], side)
        assert top_edge(sad, outer) > top_edge(sad, inner), f"sad {side}"
        assert top_edge(angry, outer) < top_edge(angry, inner), f"angry {side}"


def test_drawing_a_frame_is_cheap():
    """The whole point: gait and YOLO need the cores."""
    shape = mood_eyes("confused")["right"]
    start = time.perf_counter()
    for _ in range(200):
        pack(render(shape, "right"))
    per_frame = (time.perf_counter() - start) / 200
    assert per_frame < 1e-3, f"{per_frame * 1e3:.2f} ms per frame"


# -- moods and gestures ----------------------------------------------------

def test_every_override_names_a_real_field():
    """A typo like "gaze-x" would crash the eyes the first time it played."""
    specs = [(f"mood {n}", s) for n, s in MOODS.items()]
    specs += [(f"gesture {n} key {i}", o) for n, keys in GESTURES.items()
              for i, (_, o) in enumerate(keys)]
    for label, spec in specs:
        for key, value in spec.items():
            if key in SIDES:
                assert set(value) <= set(FIELDS), f"{label}: {value}"
            else:
                assert key in FIELDS, f"{label}: unknown field {key!r}"


def test_every_gesture_hands_the_eyes_back_to_the_mood():
    for name in GESTURES:
        clock = FakeClock()
        eyes = EyeAnimator({"left": FakePanel()}, life=False, clock=clock)
        eyes.set_mood("happy")
        run_for(eyes, clock, 1.0)
        eyes.play(name)
        run_for(eyes, clock, duration(name) + 0.5)
        assert eyes.current(clock.t) == mood_eyes("happy"), name


# -- the animator ----------------------------------------------------------

def test_resting_eyes_draw_nothing():
    clock, panel = FakeClock(), FakePanel()
    eyes = EyeAnimator({"left": panel}, life=False, clock=clock)
    run_for(eyes, clock, 0.5)
    calls = panel.calls
    run_for(eyes, clock, 5.0)
    assert panel.calls == calls, "rendered frames while nothing moved"


def test_the_eyes_blink_on_their_own():
    clock, panel = FakeClock(), FakePanel()
    eyes = EyeAnimator({"left": panel}, clock=clock, rng=random.Random(1))
    run_for(eyes, clock, BLINK_EVERY_S[1] + 1.0)
    assert any(lit(f) <= 3 for f in panel.frames), "never blinked"


def test_commands_do_what_they_say_and_ignore_the_rest():
    eyes = EyeAnimator({}, life=False, clock=FakeClock())
    assert eyes.command("happy") and eyes.mood == "happy"
    assert eyes.command("look-left"), "dashes should work like underscores"
    assert eyes.command("look 0.5 -0.25") and eyes._look == (0.5, -0.25)
    for junk in ("", "dance", "look", "look up down", "look nan 0"):
        assert not eyes.command(junk), repr(junk)


# -- the panel driver, CLI and socket --------------------------------------

def test_only_what_changed_is_sent():
    old = [0] * 128
    new = list(old)
    new[40] = 1 << 20
    assert dirty_windows(old, new) == [(40, 40, 2, 2)]
    new[100] = 1 << 63
    assert dirty_windows(old, new) == [(40, 40, 2, 2), (100, 100, 7, 7)]
    assert dirty_windows(old, old) == []


def test_every_mood_and_gesture_is_on_the_cli():
    parser = build_parser()
    for name in MOODS:
        assert parser.parse_args([f"--{name}"]).mood == name
    assert parser.parse_args(["--play", *GESTURES]).play == list(GESTURES)


def test_a_command_reaches_the_running_eyes():
    address = f"\0qbi_eyes_test_{os.getpid()}"
    server = CommandServer(address)
    try:
        assert server.available
        assert not CommandServer(address).available, "two owners of one socket"
        assert EyesClient(address).send("happy")
        assert server.poll(0.5) == ["happy"]
    finally:
        server.close()
    assert not EyesClient(address).send("happy"), "nobody is listening now"


def test_each_eye_has_its_own_phat_bus():
    """QBi_PHAT V0: left eye J10 -> i2c-0, right eye J11 -> i2c-3, both at
    the factory 0x3C. Bus 1 is the IMU's and the INA226's."""
    left, right = params.EYES_PANELS["left"], params.EYES_PANELS["right"]
    assert (left["bus"], left["address"]) == (0, 0x3C), left
    assert (right["bus"], right["address"]) == (3, 0x3C), right
    assert 1 not in (left["bus"], right["bus"]), "bus 1 is the IMU's"


def test_each_panel_opens_on_its_own_bus():
    opened = []

    class Recorder:
        def __init__(self, bus, address, pins, contrast):
            opened.append((bus, address, pins))
            self.available = True

    real = eyes_main.SSD1306
    eyes_main.SSD1306 = Recorder
    try:
        args = build_parser().parse_args([])
        panels = eyes_main._open_panels(args)
    finally:
        eyes_main.SSD1306 = real
    want = sorted((c["bus"], c["address"], c["pins"])
                  for c in params.EYES_PANELS.values())
    assert sorted(opened) == want, opened
    assert set(panels) == set(params.EYES_PANELS)


def test_a_missing_panel_or_bus_does_not_raise():
    panel = SSD1306(bus=99, address=0x3C, verbose=False)   # no /dev/i2c-99
    assert not panel.available
    panel.show([0] * 128)          # a no-op, not a crash
    panel.close()


def test_gui_turns_page_requests_into_eyes_commands_and_nothing_else():
    from qbi_eyes.qbi_eyes_gui import command_for
    from qbi_eyes.moods import MOODS
    from qbi_eyes.gestures import GESTURES
    for m in MOODS:
        assert command_for({"mood": m}) == m
    for g in GESTURES:
        assert command_for({"gesture": g}) == g
    assert command_for({"center": True}) == "center"
    assert command_for({"look": [0.5, -0.25]}) == "look 0.50 -0.25"
    assert command_for({"look": [9, -9]}) == "look 1.00 -1.00", "clamped to -1..1"
    for junk in (None, [], {}, {"mood": "bogus"}, {"gesture": "rm -rf"},
                 {"look": [1]}, {"look": ["a", 0]}, {"look": [float("nan"), 0]}):
        assert command_for(junk) is None, junk


def test_gui_http_sends_through_the_client_and_reports_no_eyes():
    import json as _json
    import threading
    import urllib.request
    from http.server import ThreadingHTTPServer
    from qbi_eyes.qbi_eyes_gui import make_handler

    class FakeClient:
        def __init__(self):
            self.sent, self.up = [], True
        def send(self, line):
            self.sent.append(line)
            return self.up
    client = FakeClient()
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(client))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        def post(body):
            req = urllib.request.Request(url + "/api/cmd", data=_json.dumps(body).encode(), method="POST")
            return _json.loads(urllib.request.urlopen(req, timeout=5).read())
        assert "QBi eyes" in urllib.request.urlopen(url + "/", timeout=5).read().decode()
        assert post({"mood": "happy"}) == {"ok": True, "command": "happy"}
        assert post({"mood": "nope"})["ok"] is False
        client.up = False
        r = post({"gesture": "wink"})
        assert r["ok"] is False and "not running" in r["error"]
        assert client.sent == ["happy", "wink"], client.sent
    finally:
        server.shutdown()
        server.server_close()


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    passed = 0
    for test in tests:
        try:
            test()
        except AssertionError as exc:
            print(f"  FAIL  {test.__name__}\n        {exc}")
        except Exception as exc:  # noqa: BLE001 - report, don't hide
            print(f"  ERROR {test.__name__}\n        {type(exc).__name__}: {exc}")
        else:
            print(f"  PASS  {test.__name__}")
            passed += 1
    print(f"\n{passed}/{len(tests)} passed.")
    return 0 if passed == len(tests) else 1


if __name__ == "__main__":
    sys.exit(main())
