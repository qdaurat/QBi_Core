#!/usr/bin/env python3
"""QBi's eyes: two OLEDs that blink, glance around and pull faces.

    python3 -m qbi.apps.eyes                  # idle eyes, listening for commands
    python3 -m qbi.apps.eyes --happy          # a mood (see --list)
    python3 -m qbi.apps.eyes --play wink look_left
    python3 -m qbi.apps.eyes --look 1 0       # +X = the ROBOT's left, +Y = up
    python3 -m qbi.apps.eyes --ascii --demo   # every mood + gesture, no panel needed
    python3 -m qbi.apps.eyes --test-pattern   # is each panel the right way up?

One process owns both panels. Run this again while it is up and it only
forwards the mood / gesture / look to it and exits -- the same way other
code drives the eyes (qbi.eyes.command_link.EyesClient). Ctrl+C or SIGTERM
closes the eyes and switches the panels off (an SSD1306 otherwise holds its
last frame forever).
"""

import argparse
import os
import signal
import sys
import time

from qbi import params

from qbi.eyes.animator import EyeAnimator
from qbi.eyes.command_link import CommandServer, EyesClient
from qbi.eyes.gestures import GESTURES, duration
from qbi.eyes.moods import MOODS
from qbi.eyes.renderer import orientation_pattern
from qbi.eyes.ssd1306 import SSD1306
from qbi.eyes.terminal_display import TerminalDisplay


def build_parser():
    p = argparse.ArgumentParser(
        description="Animated OLED eyes for QBi.",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    moods = p.add_mutually_exclusive_group()
    for name in MOODS:
        moods.add_argument(f"--{name}", dest="mood", action="store_const",
                           const=name, help=f"{name} eyes")
    p.add_argument("--play", nargs="+", metavar="GESTURE",
                   choices=list(GESTURES),
                   help="one-off gestures, in order: " + ", ".join(GESTURES))
    p.add_argument("--look", nargs=2, type=float, metavar=("X", "Y"),
                   help="aim the eyes, -1..1 (+X = robot's left, +Y = up)")
    p.add_argument("--demo", action="store_true",
                   help="show every mood and gesture once, then stop")
    p.add_argument("--still", action="store_true",
                   help="no idle blinking or glancing (for tuning a mood)")
    p.add_argument("--ascii", action="store_true",
                   help="draw in this terminal instead of on the panels")
    p.add_argument("--test-pattern", action="store_true",
                   help="an arrow UP and a bar on the robot's LEFT, per panel")
    p.add_argument("--list", action="store_true", help="list moods and gestures")
    p.add_argument("--duration", type=float, metavar="SEC",
                   help="stop after this long")
    p.add_argument("--contrast", type=int, default=params.EYES_CONTRAST,
                   metavar="0-255", help="panel brightness (OLEDs burn in)")
    return p


def commands_from(args):
    """The command lines the flags ask for, in the order they happen."""
    lines = [args.mood] if args.mood else []
    lines += args.play or []
    if args.look:
        lines.append("look {:g} {:g}".format(*args.look))
    return lines


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.list:
        print("moods:   ", " ".join(f"--{name}" for name in MOODS))
        print("gestures:", " ".join(GESTURES))
        return 0

    commands = commands_from(args)
    server = CommandServer()
    if not server.available:
        return _forward(commands)

    panels = _open_panels(args)
    if not panels:
        where = ", ".join(f"{side} i2c-{cfg['bus']} {hex(cfg['address'])}"
                          for side, cfg in params.EYES_PANELS.items())
        print(f"No eye panel answered ({where}). Check the J10/J11 wiring, "
              "`i2cdetect -y <bus>` and EYES_PANELS in qbi/params.py "
              "-- or try --ascii.")
        return 1

    signal.signal(signal.SIGTERM, _interrupt)     # systemd stop = Ctrl+C
    os.nice(10)                                   # the gait loop wins the CPU
    try:
        if args.test_pattern:
            _show_pattern(panels, args.duration)
        else:
            _run_eyes(args, panels, server, commands)
    finally:
        server.close()
    return 0


def _run_eyes(args, panels, server, commands):
    eyes = EyeAnimator(panels, fps=params.EYES_FPS, life=not args.still)
    for line in commands:
        eyes.command(line)
    script = _demo_script(time.monotonic()) if args.demo else []
    until = None
    if args.duration:
        until = time.monotonic() + args.duration
    elif script:
        until = script[-1][0] + 2.0
    announce = (lambda _: None) if args.ascii else (lambda n: print("demo:", n))
    try:
        eyes.run(_waiter(server, script, announce), until)
    except KeyboardInterrupt:
        pass
    finally:
        eyes.shutdown()


def _waiter(server, script, announce):
    """wait(timeout) for EyeAnimator.run: socket commands, plus the demo's
    own commands as they come due."""
    def wait(timeout):
        if script:
            timeout = min(timeout, max(script[0][0] - time.monotonic(), 0.0))
        lines = server.poll(timeout)
        while script and script[0][0] <= time.monotonic():
            line = script.pop(0)[1]
            announce(line)
            lines.append(line)
        return lines
    return wait


def _demo_script(start):
    """(time, command) for every mood, then every gesture."""
    t, script = start + 1.0, []
    for name in MOODS:
        script.append((t, name))
        t += 2.5
    script.append((t, "neutral"))
    t += 1.0
    for name in GESTURES:
        script.append((t, name))
        t += duration(name) + 1.0
    return script


def _open_panels(args):
    if args.ascii:
        return {side: TerminalDisplay(side) for side in params.EYES_PANELS}
    panels = {}
    for side, cfg in params.EYES_PANELS.items():
        panel = SSD1306(cfg["bus"], cfg["address"], cfg["pins"],
                        args.contrast)
        if panel.available:
            panels[side] = panel
    return panels


def _show_pattern(panels, seconds):
    for panel in panels.values():
        panel.show(orientation_pattern())
    print(f"Showing on: {', '.join(panels)} eye. Each panel should have an "
          "arrow pointing UP and a bar on the ROBOT's left (your right, "
          "facing it).\nArrow pointing down? Swap that eye's \"pins\" in "
          "EYES_PANELS. Ctrl+C to finish.")
    try:
        time.sleep(seconds or 24 * 3600)
    except KeyboardInterrupt:
        pass
    finally:
        for panel in panels.values():
            panel.close()


def _forward(commands):
    if not commands:
        print("The eyes are already running (stop them for --demo, --ascii "
              "or --test-pattern). To change them, send e.g. --happy, "
              "--play wink, --look 1 0")
        return 1
    client = EyesClient()
    if not all([client.send(line) for line in commands]):
        print("could not reach the running eyes")
        return 1
    print("sent to the running eyes:", ", ".join(commands))
    return 0


def _interrupt(*_):
    raise KeyboardInterrupt


if __name__ == "__main__":
    sys.exit(main())
