"""The bus owner's half of the runstop: it lives inside whichever process
holds the servo bus.

FeetechQBi.open() creates one (unless bypassed) and hands it to the
ProtocolPacketHandler as its `gate`. From then on:

* **Every packet** asks `check()`. While torque is allowed it costs one mmap
  read. The first packet after the daemon says stop (or after its lease
  lapses) latches the guard, sends the torque-off right there, and is itself
  dropped unless it is harmless (qbi.runstop.gate).

* **A watcher thread** polls the daemon every 5 ms, so a process that is NOT
  writing -- a script waiting at input() with torque on -- still goes limp,
  and the daemon gets its acknowledgement within a few ms instead of having
  to kill every idle script.

* **The latch never clears by itself.** When the daemon says RUN again the
  gate stays shut until the application calls `resume()` (via
  ServoDriver.resume_after_runstop). Only code that knows where the robot is
  can bring torque back without a snap; a script that never asks stays limp.

Lock order: the port's RLock is the only lock. Both the caller of check()
(already inside the port lock) and the watcher (which takes it) serialise on
it, so the torque-off can never interleave with another packet.
"""

import os
import sys
import threading
import time

from qbi.runstop import runstop_params as rp
from qbi.runstop.gate import TORQUE_ENABLE_ADDR, allowed_while_stopped
from qbi.runstop.link import (
    STATE_RUN,
    RunstopStateReader,
    remove_owner_record,
    write_owner_record,
)

BROADCAST_ID = 0xFE


def bypass_requested():
    """True when $QBI_NO_RUNSTOP is set to something truthy."""
    return os.environ.get(rp.BYPASS_ENV, "").strip().lower() in (
        "1", "true", "yes", "on")


def bypass_banner(where=""):
    return ("\n" + "!" * 72 + "\n"
            f"!! RUNSTOP BYPASSED{(' (' + where + ')') if where else ''}: "
            "the button will NOT stop these servos.\n"
            "!! Only for factory/bench work. Hold the robot.\n"
            + "!" * 72 + "\n")


class RunstopGuard:
    """The gate ProtocolPacketHandler asks before every packet, plus the
    watcher thread that makes an idle bus owner comply."""

    def __init__(self, protocol, port_name, servo_ids=(), directory=None,
                 reader=None, verbose=True):
        self.protocol = protocol
        self.port_name = str(port_name)
        self.servo_ids = list(servo_ids)
        self.directory = directory
        self.reader = reader if reader is not None else RunstopStateReader(
            directory)
        self.verbose = verbose
        self.watch_period_s = rp.WATCH_PERIOD_S
        self.repeats = rp.TORQUE_OFF_REPEATS

        self.latched = True
        self.reason = "not started"
        self.last_torque_off_verified = None
        self._acked_seq = None
        self._warned_drop = False
        self._stop = threading.Event()
        self._thread = None
        self.pid = os.getpid()

    @property
    def lock(self):
        return self.protocol.port_handler.lock

    # -- lifecycle -------------------------------------------------------------

    def start(self, watch=True):
        with self.lock:
            ok, why = self.reader.permits()
            if ok:
                self.latched = False
                self.reason = ""
                self._publish()
            else:
                self._say(f"torque refused at start: {why}.\n"
                          f"    Start it:  sudo systemctl start qbi-runstop\n"
                          f"    or bypass for bench work:  "
                          f"{rp.BYPASS_ENV}=1")
                self.latched = False      # so _engage() runs in full
                self._engage(why)
        if watch:
            self._thread = threading.Thread(target=self._watch,
                                            name="runstop-guard", daemon=True)
            self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        remove_owner_record(self.pid, self.directory)
        self.reader.close()

    # -- the gate ----------------------------------------------------------------

    def check(self, instruction, params):
        """Called by ProtocolPacketHandler, inside the port lock, for every
        packet. True = send it."""
        if not self.latched:
            ok, why = self.reader.permits()
            if ok:
                return True
            self._engage(why)
        if allowed_while_stopped(instruction, params):
            return True
        if not self._warned_drop:
            self._warned_drop = True
            self._say(f"servo writes dropped while stopped ({self.reason})")
        return False

    @property
    def clear_to_resume(self):
        """True when the daemon would allow torque (the latch may still be set)."""
        return self.reader.permits()[0]

    def resume(self):
        """Reopen the gate, if the daemon allows it. The caller must then
        command the servos' MEASURED positions before anything else."""
        with self.lock:
            ok, why = self.reader.permits()
            if not ok:
                self.reason = why
                return False
            self.latched = False
            self.reason = ""
            self._warned_drop = False
            self._publish()
        self._say("runstop released, torque allowed again")
        return True

    def latch(self, why):
        """Engage from the application side (e.g. a failed resume)."""
        with self.lock:
            self._engage(why)

    # -- internals -------------------------------------------------------------------

    def _engage(self, why):
        """Latch and make the servos limp. Caller holds the port lock."""
        first = not self.latched
        self.latched = True
        self.reason = why
        if first:
            self._say(f"RUNSTOP -- {why}: torque OFF")
        self._torque_off_and_ack()

    def _torque_off_and_ack(self):
        snap = self.reader.snapshot()
        self.last_torque_off_verified = self._torque_off()
        self._acked_seq = snap.seq if snap is not None else None
        self._publish(torque_off_ns=time.monotonic_ns())

    def _torque_off(self):
        """Broadcast Torque_Enable = 0, then read it back. Returns True when
        every known servo confirmed, False when one didn't, None when there
        is nothing to verify against (no servo ids given)."""
        with self.lock:
            for attempt in range(3):
                for _ in range(self.repeats):
                    try:
                        self.protocol.write(BROADCAST_ID, TORQUE_ENABLE_ADDR,
                                            [0])
                    except Exception as exc:  # bus gone: nothing better to do
                        self._say(f"torque-off write failed: {exc}")
                if not self.servo_ids:
                    return None
                try:
                    replies = self.protocol.sync_read(self.servo_ids,
                                                      TORQUE_ENABLE_ADDR, 1)
                except Exception:
                    replies = {}
                still_on = [sid for sid, (_err, data) in replies.items()
                            if data and data[0] != 0]
                silent = [sid for sid in self.servo_ids if sid not in replies]
                if not still_on and not silent:
                    return True
                if still_on:
                    continue          # a real "still on": broadcast again
                # Only silent servos (a loose connector, say): they cannot be
                # helped from here, and the daemon must not kill us for it.
                self._say(f"torque-off sent, but servos {silent} did not "
                          f"confirm")
                return False
            self._say(f"servos still report torque on after 3 tries: "
                      f"{still_on}")
            return False

    def _publish(self, torque_off_ns=None):
        write_owner_record({
            "pid": self.pid,
            "port": self.port_name,
            "servo_ids": self.servo_ids,
            "latched": self.latched,
            "reason": self.reason,
            "acked_seq": self._acked_seq,
            "verified": self.last_torque_off_verified,
            "torque_off_ns": torque_off_ns,
        }, self.directory)

    def _watch(self):
        while not self._stop.wait(self.watch_period_s):
            try:
                self.poll_once()
            except Exception as exc:   # never let the watcher die silently
                self._say(f"watcher error: {exc}")

    def poll_once(self):
        """One watcher iteration (separate so tests can drive it)."""
        ok, why = self.reader.permits()
        snap = self.reader.snapshot()
        if not self.latched and not ok:
            with self.lock:
                if not self.latched:
                    self._engage(why)
        elif (self.latched and snap is not None and snap.state != STATE_RUN
              and snap.seq != self._acked_seq):
            # A new stop request (daemon restarted, or a stop that came while
            # we were already latched for another reason): do it again and ack
            # THIS seq, or the daemon will think we are hung.
            with self.lock:
                self.reason = why
                self._torque_off_and_ack()

    def _say(self, message):
        if self.verbose:
            print(f"RunstopGuard: {message}", file=sys.stderr, flush=True)
