"""QBi_PHAT button daemon: runstop, clean shutdown, button LED.

    short press           runstop: every servo limp, Pi stays up.
                          LED blinks 1 Hz once the torque-off is CONFIRMED
                          (no blink = the stop did not happen).
    short press again     resume: the script holding the bus brings torque
                          back at the measured pose. LED solid.
    hold 2 s              clean shutdown: LED 5 Hz = let go, then poweroff;
                          gpio-poweroff (GPIO27) cuts the board at halt.
    hold ~5.3 s           hardware force-off by the LTC2955, whatever runs.

Torque needs this daemon: the bus layer (RunstopGuard, inside whatever
process owns the servos) allows position writes only while this process is
alive, renewing its heartbeat, and says RUN. Stop it and every servo goes
limp within LEASE_S. Set QBI_NO_RUNSTOP=1 to bypass it for bench work.

Usage (from the repo root):
    sudo python3 -m qbi.runstop.daemon              # run in the foreground
    sudo python3 -m qbi.runstop.daemon --no-button  # software trigger/clear only
    sudo python3 -m qbi.runstop.daemon --install    # systemd, start at boot
    sudo python3 -m qbi.runstop.daemon --uninstall
    python3 -m qbi.runstop.daemon --status
    python3 -m qbi.runstop.daemon --trigger         # software runstop
    python3 -m qbi.runstop.daemon --clear           # software resume
"""

import argparse
import json
import os
import queue
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

from qbi import params, paths
from qbi.runstop import runstop_params as rp
from qbi.runstop.bus_backstop import IDLE, StopSupervisor
from qbi.runstop.button_io import PRESS
from qbi.runstop.button_logic import RESUME, SHUTDOWN, STOP, ButtonLogic
from qbi.runstop.link import (
    REASON_BUTTON,
    REASON_NONE,
    REASON_SHUTDOWN,
    REASON_SOFTWARE,
    STATE_NAMES,
    STATE_RUN,
    STATE_SHUTDOWN,
    STATE_STOPPED,
    RunstopStateReader,
    RunstopStateWriter,
    read_owner_record,
)

SERVICE_NAME = "qbi-runstop.service"
SERVICE_PATH = Path("/etc/systemd/system") / SERVICE_NAME
TEMPLATE = Path(__file__).resolve().parent / "systemd" / SERVICE_NAME

LOOP_PERIOD_S = 0.01


def log(message):
    print(f"qbi-runstop: {message}", flush=True)


class RunstopDaemon:
    """The daemon's loop. Every piece of I/O is injectable, so tests drive it
    with fakes and a fake clock (no GPIO, no bus, no poweroff)."""

    def __init__(self, button=None, led=None, poweroff=None, supervisor=None,
                 directory=None, clock=time.monotonic, logger=log):
        self.clock = clock
        self.log = logger
        self.events = queue.Queue()
        self.button = button
        self.led = led
        self.poweroff = poweroff or _systemctl_poweroff
        self.writer = RunstopStateWriter(directory)
        if self.writer.state == STATE_SHUTDOWN:
            # Restarted half-way through a shutdown that never finished: stay
            # stopped rather than come back to RUN on our own.
            self.writer.set_state(STATE_STOPPED, REASON_BUTTON)
        self.supervisor = supervisor or StopSupervisor(
            default_port=params.SERIAL_PORT, servo_ids=params.SERVO_IDS,
            log=self.log, clock=clock)
        self.logic = ButtonLogic(rp.SHUTDOWN_HOLD_S, rp.RESUME_MAX_PRESS_S,
                                 stopped=self.writer.state != STATE_RUN)
        self.running = False
        self._next_heartbeat = 0.0
        if self.logic.stopped:
            self.supervisor.begin(self.writer.seq)

    # -- one iteration -----------------------------------------------------------

    def step(self, timeout=0.0):
        """Handle queued edges, the hold timer, the backstop and the
        heartbeat. Blocks at most `timeout` waiting for an edge."""
        try:
            event = self.events.get(timeout=timeout) if timeout else \
                self.events.get_nowait()
            self._edge(*event)
            while True:
                self._edge(*self.events.get_nowait())
        except queue.Empty:
            pass
        now = self.clock()
        for action in self.logic.tick(now):
            self._apply(action, REASON_SHUTDOWN)
        if self.supervisor.state != IDLE:
            self.supervisor.poll()
        self._update_led()
        if now >= self._next_heartbeat:
            self.writer.heartbeat()
            self._next_heartbeat = now + rp.HEARTBEAT_S

    def _edge(self, kind, t):
        handler = self.logic.press if kind == PRESS else self.logic.release
        for action in handler(t):
            self._apply(action, REASON_BUTTON)

    def request(self, command):
        """A software request from the control socket. Returns a reply dict."""
        if command == "trigger":
            for action in self.logic.software_stop():
                self._apply(action, REASON_SOFTWARE)
        elif command == "clear":
            for action in self.logic.software_clear():
                self._apply(action, REASON_NONE)
        elif command != "status":
            return {"error": f"unknown command {command!r}"}
        self._update_led()
        return self.status()

    def _apply(self, action, reason):
        if action == STOP:
            seq = self.writer.set_state(STATE_STOPPED, reason)
            self.log(f"RUNSTOP ({'button' if reason == REASON_BUTTON else 'software'}),"
                     f" seq {seq}")
            self.supervisor.begin(seq)
            self.supervisor.poll()
        elif action == RESUME:
            seq = self.writer.set_state(STATE_RUN, REASON_NONE)
            self.supervisor.cancel()
            self.log(f"runstop released, seq {seq}")
        elif action == SHUTDOWN:
            seq = self.writer.set_state(STATE_SHUTDOWN, REASON_SHUTDOWN)
            self.supervisor.begin(seq)
            self._update_led()
            self.log(f"button held {rp.SHUTDOWN_HOLD_S:g} s: shutting down "
                     f"(let go now)")
            self.supervisor.poll()
            self.poweroff()

    def _update_led(self):
        if self.led is None:
            return
        if self.logic.shutting_down:
            self.led.blink(rp.SHUTDOWN_BLINK_HZ)
        elif self.logic.stopped and self.supervisor.confirmed:
            self.led.blink(rp.RUNSTOP_BLINK_HZ)
        else:
            # Running -- or stopped but NOT yet confirmed: no blink means
            # "the stop has not happened", which is the honest answer.
            self.led.solid()

    def status(self):
        return {
            "state": STATE_NAMES.get(self.writer.state, "?"),
            "seq": self.writer.seq,
            "stop_confirmed": self.supervisor.confirmed,
            "confirmed_by": self.supervisor.how,
            "backstop": self.supervisor.state,
            "led": None if self.led is None else self.led.pattern,
            "owner": read_owner_record(),
            "daemon_pid": os.getpid(),
        }

    # -- the real thing ----------------------------------------------------------------

    def run(self):
        sock = _bind_control_socket()
        self.running = True
        signal.signal(signal.SIGTERM, self._on_signal)
        signal.signal(signal.SIGINT, self._on_signal)
        if self.button is not None:
            self.button.events = self.events
            self.button.open()
            self.logic.start(held=self.button.is_pressed())
        if self.led is not None:
            self.led.open()
            self.log(f"LED: {self.led.describe()}")
        self.log(f"running: state {STATE_NAMES[self.writer.state]}, "
                 f"heartbeat every {rp.HEARTBEAT_S * 1000:.0f} ms, "
                 f"lease {rp.LEASE_S:g} s, files in {self.writer.path}")
        try:
            while self.running:
                self.step(timeout=LOOP_PERIOD_S)
                self._serve(sock)
        finally:
            if self.button is not None:
                self.button.close()
            if self.led is not None:
                self.led.close(leave_pattern=self.logic.shutting_down)
            sock.close()
            self.log("stopped (servo torque is refused until it runs again)")

    def _serve(self, sock):
        while True:
            try:
                data, sender = sock.recvfrom(256)
            except (BlockingIOError, InterruptedError):
                return
            reply = self.request(data.decode(errors="replace").strip())
            if sender:
                try:
                    sock.sendto(json.dumps(reply).encode(), sender)
                except OSError:
                    pass

    def _on_signal(self, _signum, _frame):
        self.running = False


def _systemctl_poweroff():
    try:
        subprocess.Popen(["systemctl", "poweroff"])
    except OSError as exc:
        log(f"poweroff failed: {exc} -- hold the button 5 s to cut power")


def _bind_control_socket():
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        sock.bind(rp.CONTROL_SOCKET)
    except OSError:
        sock.close()
        raise SystemExit("qbi-runstop: another runstop daemon is already "
                         "running (its control socket is taken)")
    sock.setblocking(False)
    return sock


# -- client side (--status / --trigger / --clear) -----------------------------------

def send_request(command, timeout=1.0):
    """Ask the running daemon. Returns its reply dict, or None if it is not
    running."""
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        sock.bind(f"\0qbi_runstop_client_{os.getpid()}")
        sock.settimeout(timeout)
        sock.sendto(command.encode(), rp.CONTROL_SOCKET)
        data, _ = sock.recvfrom(4096)
        return json.loads(data)
    except (OSError, ValueError):
        return None
    finally:
        sock.close()


def offline_status():
    reader = RunstopStateReader()
    snap = reader.snapshot()
    ok, why = reader.permits()
    return {
        "daemon": "not answering",
        "torque_allowed": ok,
        "why_not": why,
        "last_state": None if snap is None else snap.state_name,
        "heartbeat_age_s": None if snap is None else round(snap.age_s(), 3),
        "owner": read_owner_record(),
    }


# -- systemd ---------------------------------------------------------------------------

def install():
    if os.geteuid() != 0:
        print(f"Needs root:\n  sudo {sys.executable} -m "
              f"qbi.runstop.daemon --install")
        return 1
    unit = TEMPLATE.read_text().format(python=sys.executable, repo=paths.REPO)
    SERVICE_PATH.write_text(unit)
    subprocess.run(["systemctl", "daemon-reload"], check=True)
    subprocess.run(["systemctl", "enable", "--now", SERVICE_NAME], check=True)
    print(f"Installed {SERVICE_PATH} and started it. It starts at boot.\n"
          f"Logs: journalctl -u {SERVICE_NAME} -f")
    return 0


def uninstall():
    if os.geteuid() != 0:
        print(f"Needs root:\n  sudo {sys.executable} -m "
              f"qbi.runstop.daemon --uninstall")
        return 1
    subprocess.run(["systemctl", "disable", "--now", SERVICE_NAME])
    if SERVICE_PATH.exists():
        SERVICE_PATH.unlink()
    subprocess.run(["systemctl", "daemon-reload"])
    print(f"Removed {SERVICE_NAME}. Servo torque is now refused unless "
          f"{rp.BYPASS_ENV}=1 is set.")
    return 0


def build_parser():
    p = argparse.ArgumentParser(
        description="QBi_PHAT button daemon: runstop, clean shutdown, LED.",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    g = p.add_mutually_exclusive_group()
    g.add_argument("--status", action="store_true",
                   help="print the daemon's state and the bus owner")
    g.add_argument("--trigger", action="store_true",
                   help="engage the runstop from software")
    g.add_argument("--clear", action="store_true",
                   help="release the runstop from software")
    g.add_argument("--install", action="store_true",
                   help="install and start the systemd service (root)")
    g.add_argument("--uninstall", action="store_true",
                   help="stop and remove the systemd service (root)")
    p.add_argument("--no-button", action="store_true",
                   help="run without GPIO22/23 (software trigger/clear only)")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.install:
        return install()
    if args.uninstall:
        return uninstall()
    if args.status or args.trigger or args.clear:
        command = "status" if args.status else (
            "trigger" if args.trigger else "clear")
        reply = send_request(command)
        if reply is None:
            if args.status:
                print(json.dumps(offline_status(), indent=2))
                return 1
            print("qbi-runstop: the daemon is not running "
                  "(sudo systemctl start qbi-runstop)")
            return 1
        print(json.dumps(reply, indent=2))
        return 0

    button = led = None
    if not args.no_button:
        from qbi.runstop.button_io import ButtonInput, ButtonLed
        button = ButtonInput()
        led = ButtonLed()
    daemon = RunstopDaemon(button=button, led=led)
    daemon.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
