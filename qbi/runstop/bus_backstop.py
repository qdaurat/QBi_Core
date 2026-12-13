"""Making sure a stop really happened: the daemon's backstop.

After the daemon publishes STOPPED (seq N), StopSupervisor watches for the
proof and, failing that, does the job itself:

  owner alive, holding the port, acked N  -> confirmed (LED 1 Hz)
  owner alive but silent for ACK_TIMEOUT_S -> SIGKILL it, wait for the port
                                              to free, then...
  no owner (none recorded, dead, or not    -> open the port ourselves and
  holding the port)                           broadcast torque off

"Silent" means hung: a healthy owner's watcher thread acks within a few ms
even while its main thread sits at input(). Killing it is what makes the
runstop hold unless Linux itself is hung.

All the side effects (reading the record, /proc, kill, the bus) are
injected, so the decisions are tested without a robot or a process to kill.
"""

import os
import signal
import time

from qbi.runstop import runstop_params as rp
from qbi.runstop.gate import TORQUE_ENABLE_ADDR
from qbi.runstop.link import pid_alive, read_owner_record

IDLE = "idle"
WAIT_ACK = "waiting for the bus owner"
KILLING = "killing the hung bus owner"
BROADCAST = "torque-off from the daemon"
CONFIRMED = "confirmed"

# Between attempts to open the port for the daemon's own torque-off.
RETRY_S = 0.05


def owner_holds_port(pid, port):
    """True if process `pid` has `port` open (guards against a reused pid)."""
    target = os.path.realpath(port)
    fd_dir = os.path.join("/proc", str(pid), "fd")
    try:
        names = os.listdir(fd_dir)
    except PermissionError:
        return True     # cannot look (not root): assume it is the owner
    except OSError:
        return False
    for name in names:
        try:
            if os.path.realpath(os.path.join(fd_dir, name)) == target:
                return True
        except OSError:
            continue
    return False


def kill_process(pid):
    try:
        os.kill(pid, signal.SIGKILL)
        return True
    except ProcessLookupError:
        return True
    except OSError:
        return False


def torque_off_on_port(port, servo_ids):
    """Open the bus (exclusive), broadcast Torque_Enable = 0, read it back.

    Returns (sent, verified, error). `sent` False means the port could not
    be opened -- usually because a new owner just took it, who will ack.
    """
    from qbi.hardware.feetech.port_handler import PortHandler
    from qbi.hardware.feetech.protocol_packet_handler import (
        BROADCAST_ID, ProtocolPacketHandler)

    handler = PortHandler(port=port, verbose=False)
    try:
        handler.open()
    except Exception as exc:
        return False, None, str(exc)
    try:
        proto = ProtocolPacketHandler(handler)     # ungated: this IS the stop
        for _ in range(rp.TORQUE_OFF_REPEATS):
            proto.write(BROADCAST_ID, TORQUE_ENABLE_ADDR, [0])
        verified = None
        if servo_ids:
            replies = proto.sync_read(list(servo_ids), TORQUE_ENABLE_ADDR, 1)
            verified = (len(replies) == len(servo_ids) and all(
                data and data[0] == 0 for _err, data in replies.values()))
        return True, verified, ""
    except Exception as exc:
        return False, None, str(exc)
    finally:
        handler.close()


class StopSupervisor:
    """Drives one stop (seq) from published to confirmed; see the module
    docstring for the steps. Call poll() every loop iteration."""

    def __init__(self, default_port, servo_ids, log=print,
                 read_owner=read_owner_record, alive=pid_alive,
                 holds_port=owner_holds_port, kill=kill_process,
                 torque_off=torque_off_on_port, clock=time.monotonic):
        self.default_port = default_port
        self.servo_ids = list(servo_ids)
        self.log = log
        self.read_owner = read_owner
        self.alive = alive
        self.holds_port = holds_port
        self.kill = kill
        self.torque_off = torque_off
        self.clock = clock
        self.ack_timeout_s = rp.ACK_TIMEOUT_S
        self.kill_wait_s = rp.KILL_WAIT_S
        self.retry_s = RETRY_S

        self.state = IDLE
        self.seq = None
        self.how = ""
        self._deadline = 0.0
        self._port = default_port
        self._pid = None
        self._next_try = 0.0
        self._last_error = None

    @property
    def confirmed(self):
        return self.state == CONFIRMED

    def begin(self, seq):
        """A new stop (seq) was published: start looking for proof."""
        self.state = WAIT_ACK
        self.seq = seq
        self.how = ""
        self._deadline = self.clock() + self.ack_timeout_s
        self._next_try = 0.0
        self._last_error = None

    def cancel(self):
        self.state = IDLE
        self.seq = None

    def _owner(self):
        """The live owner's record, or None."""
        record = self.read_owner()
        if not record:
            return None
        pid, port = record.get("pid"), record.get("port")
        if not self.alive(pid) or not port or not self.holds_port(pid, port):
            return None
        return record

    def poll(self):
        """Advance. Returns True once the stop is confirmed."""
        if self.state in (IDLE, CONFIRMED):
            return self.state == CONFIRMED
        now = self.clock()
        owner = self._owner()

        if owner is not None and owner.get("acked_seq") == self.seq:
            verified = owner.get("verified")
            return self._confirm(
                f"bus owner pid {owner['pid']} acked"
                + {True: ", all servos confirmed torque off",
                   False: ", but not every servo confirmed",
                   None: ""}.get(verified, ""))

        if self.state == WAIT_ACK:
            if owner is None:
                # Nobody to wait for: do it now rather than on the next poll.
                self._enter_broadcast(self.default_port)
                return self.poll()
            if now >= self._deadline:
                self._pid, self._port = owner["pid"], owner["port"]
                self.log(f"bus owner pid {self._pid} did not confirm the stop "
                         f"within {self.ack_timeout_s * 1000:.0f} ms: killing it")
                if self.kill(self._pid):
                    self.state = KILLING
                    self._deadline = now + self.kill_wait_s
                else:
                    self.log(f"could not kill pid {self._pid}; trying the bus "
                             f"anyway")
                    self._enter_broadcast(self._port)
            return False

        if self.state == KILLING:
            if not self.alive(self._pid) or now >= self._deadline:
                self._enter_broadcast(self._port)
                return self.poll()
            return False

        # BROADCAST
        if owner is not None:
            # Someone (re)took the bus meanwhile; their guard will ack.
            self.state = WAIT_ACK
            self._deadline = now + self.ack_timeout_s
            return False
        if now < self._next_try:
            return False
        sent, verified, error = self.torque_off(self._port, self.servo_ids)
        if sent:
            return self._confirm(
                f"daemon broadcast torque off on {self._port}"
                + {True: ", all servos confirmed",
                   False: ", but not every servo confirmed",
                   None: ""}.get(verified, ""))
        if error != self._last_error:
            self.log(f"torque-off on {self._port} failed: {error}")
            self._last_error = error
        self._next_try = now + self.retry_s
        return False

    def _enter_broadcast(self, port):
        self.state = BROADCAST
        self._port = port or self.default_port
        self._next_try = 0.0

    def _confirm(self, how):
        self.state = CONFIRMED
        self.how = how
        self.log(f"stop confirmed: {how}")
        return True
