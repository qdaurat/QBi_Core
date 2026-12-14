"""The two files the daemon and the bus owner talk through, in /run/qbi.

`runstop` -- written ONLY by the daemon, read by the bus owner on every
servo write and by its watcher thread every 5 ms. A fixed 32-byte struct in
an mmap, so a read is a memcpy, not a syscall. Guarded by a seqlock (`gen`
is odd while a write is in progress) so a reader never sees half an update.

`bus_owner` -- written ONLY by the process that holds the servo bus, read by
the daemon after it asks for a stop. Small JSON, replaced atomically
(write a temp file, rename), so it is readable with `cat` and a reader never
sees half a file. It changes only on open, close and each runstop, so the
rename's cost is irrelevant.

One writer per file, so there is no locking anywhere.

**The lease rule** lives in `RunstopStateReader.permits()`: torque is allowed
only while the state is RUN *and* the daemon's heartbeat is younger than
LEASE_S. A daemon that is missing, crashed, hung or starved of CPU therefore
reads exactly like a pressed button.
"""

import json
import mmap
import os
import struct
import time
from dataclasses import dataclass

from . import runstop_params as rp

MAGIC = b"QBRS"
VERSION = 1

# 0 is deliberately not a state: a zero-filled file must never read as RUN.
STATE_RUN = 1
STATE_STOPPED = 2
STATE_SHUTDOWN = 3
STATE_NAMES = {STATE_RUN: "run", STATE_STOPPED: "stopped",
               STATE_SHUTDOWN: "shutdown"}

REASON_NONE = 0
REASON_BUTTON = 1
REASON_SOFTWARE = 2
REASON_SHUTDOWN = 3
REASON_NAMES = {REASON_NONE: "", REASON_BUTTON: "button",
                REASON_SOFTWARE: "software trigger",
                REASON_SHUTDOWN: "shutting down"}

# magic, version, state, gen, seq, heartbeat_ns, daemon_pid, reason, reserved
_LAYOUT = struct.Struct("<4sHHIIQIHH")
SIZE = _LAYOUT.size  # 32
_GEN_OFFSET = 8      # 4s + H + H


def runstop_dir(directory=None):
    """The link directory: explicit argument, then $QBI_RUNSTOP_DIR, then
    the systemd RuntimeDirectory."""
    if directory is not None:
        return str(directory)
    return os.environ.get("QBI_RUNSTOP_DIR", rp.RUNSTOP_DIR)


def state_path(directory=None):
    return os.path.join(runstop_dir(directory), rp.STATE_FILE)


def owner_path(directory=None):
    return os.path.join(runstop_dir(directory), rp.OWNER_FILE)


@dataclass
class Snapshot:
    state: int
    seq: int
    heartbeat_ns: int
    daemon_pid: int
    reason: int

    @property
    def state_name(self):
        return STATE_NAMES.get(self.state, f"invalid({self.state})")

    @property
    def reason_name(self):
        return REASON_NAMES.get(self.reason, f"reason {self.reason}")

    def age_s(self, now_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        return (now_ns - self.heartbeat_ns) / 1e9


# -- daemon side ---------------------------------------------------------------

class RunstopStateWriter:
    """The daemon's end. Keeps state and seq across a daemon restart, since
    the file lives in tmpfs and outlives the process (not a reboot)."""

    def __init__(self, directory=None, clock_ns=time.monotonic_ns):
        self.clock_ns = clock_ns
        self.path = state_path(directory)
        os.makedirs(os.path.dirname(self.path), mode=0o775, exist_ok=True)
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            # Readers run as another user: the file must stay world-readable
            # whatever the daemon's umask was.
            os.fchmod(fd, 0o644)
            if os.fstat(fd).st_size != SIZE:
                os.ftruncate(fd, SIZE)
            self._mm = mmap.mmap(fd, SIZE)
        finally:
            os.close(fd)

        previous = _decode(self._mm)
        self._gen = 0
        if previous is not None:
            self.state, self.seq, self.reason = (previous.state, previous.seq,
                                                 previous.reason)
            self._gen = struct.unpack_from("<I", self._mm, _GEN_OFFSET)[0] & ~1
        else:
            self.state, self.seq, self.reason = STATE_RUN, 0, REASON_NONE
        self.pid = os.getpid()
        self._write()

    def set_state(self, state, reason=REASON_NONE):
        """Change state. Bumps seq, which is what the bus owner acknowledges."""
        self.state = state
        self.reason = reason
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self._write()
        return self.seq

    def heartbeat(self):
        self._write()

    def _write(self):
        # Seqlock: gen odd while writing, even (and bumped) when done.
        self._gen = (self._gen + 1) & 0xFFFFFFFF
        struct.pack_into("<I", self._mm, _GEN_OFFSET, self._gen)
        body = _LAYOUT.pack(MAGIC, VERSION, self.state, self._gen, self.seq,
                            self.clock_ns(), self.pid, self.reason, 0)
        self._mm[:SIZE] = body
        self._gen = (self._gen + 1) & 0xFFFFFFFF
        struct.pack_into("<I", self._mm, _GEN_OFFSET, self._gen)

    def close(self):
        try:
            self._mm.close()
        except (BufferError, ValueError):
            pass


# -- bus-owner side --------------------------------------------------------------

class RunstopStateReader:
    """The bus owner's end. Never raises: a missing file is just "no daemon"."""

    REOPEN_EVERY_S = 0.2

    def __init__(self, directory=None, clock_ns=time.monotonic_ns,
                 lease_s=rp.LEASE_S):
        self.clock_ns = clock_ns
        self.lease_s = lease_s
        self.path = state_path(directory)
        self._mm = None
        self._ino = None
        self._next_open_ns = 0

    def _open(self):
        now = self.clock_ns()
        if now < self._next_open_ns:
            return
        self._next_open_ns = now + int(self.REOPEN_EVERY_S * 1e9)
        try:
            fd = os.open(self.path, os.O_RDONLY)
        except OSError:
            return
        try:
            st = os.fstat(fd)
            if st.st_size < SIZE:
                return
            mm = mmap.mmap(fd, SIZE, prot=mmap.PROT_READ)
        except (OSError, ValueError):
            return
        finally:
            os.close(fd)
        self.close()
        self._mm, self._ino = mm, st.st_ino

    def snapshot(self):
        """Current daemon state, or None when there is no (valid) file."""
        if self._mm is None:
            self._open()
            if self._mm is None:
                return None
        snap = _read_consistent(self._mm)
        if snap is None or snap.age_s(self.clock_ns()) > self.lease_s:
            # Stale: the daemon may have recreated the file (a new inode we
            # are not mapping). Look again, rate-limited.
            if self._replaced():
                self._mm = None
                self._next_open_ns = 0
                return self.snapshot()
        return snap

    def _replaced(self):
        try:
            return os.stat(self.path).st_ino != self._ino
        except OSError:
            return False

    def permits(self):
        """(True, "") if torque is allowed now, else (False, why)."""
        snap = self.snapshot()
        if snap is None:
            return False, "runstop daemon not running"
        if snap.age_s(self.clock_ns()) > self.lease_s:
            return False, "runstop daemon not responding (stale heartbeat)"
        if snap.state != STATE_RUN:
            return False, f"runstop: {snap.state_name}" + (
                f" ({snap.reason_name})" if snap.reason_name else "")
        return True, ""

    def close(self):
        if self._mm is not None:
            try:
                self._mm.close()
            except (BufferError, ValueError):
                pass
        self._mm = None


def _decode(buf):
    try:
        (magic, version, state, gen, seq, hb, pid, reason,
         _reserved) = _LAYOUT.unpack_from(buf, 0)
    except struct.error:
        return None
    if magic != MAGIC or version != VERSION or state not in STATE_NAMES:
        return None
    return Snapshot(state=state, seq=seq, heartbeat_ns=hb, daemon_pid=pid,
                    reason=reason)


# How long a reader keeps retrying while the daemon is mid-write. The
# daemon is Python: a thread switch can pause it between the two halves of a
# write for a few milliseconds, and a reader that gives up sooner reports a
# healthy daemon as "not running" (a false runstop).
READ_RETRY_S = 0.02


def _read_consistent(mm, budget_s=READ_RETRY_S):
    deadline = time.monotonic() + budget_s
    spins = 0
    while True:
        gen1 = struct.unpack_from("<I", mm, _GEN_OFFSET)[0]
        if not gen1 & 1:
            raw = mm[:SIZE]
            gen2 = struct.unpack_from("<I", mm, _GEN_OFFSET)[0]
            if gen1 == gen2:
                return _decode(raw)
        if time.monotonic() >= deadline:
            return None
        spins += 1
        if spins > 50:
            time.sleep(0.0002)      # let the writer's thread run


# -- the bus-owner record ------------------------------------------------------------

def write_owner_record(record, directory=None):
    """Atomically replace /run/qbi/bus_owner. Returns False if the directory
    is missing or not writable (then the daemon simply sees no owner)."""
    path = owner_path(directory)
    tmp = f"{path}.{os.getpid()}.tmp"
    try:
        with open(tmp, "w") as f:
            json.dump(record, f)
        os.chmod(tmp, 0o664)
        os.replace(tmp, path)
        return True
    except OSError:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        return False


def read_owner_record(directory=None):
    try:
        with open(owner_path(directory)) as f:
            record = json.load(f)
    except (OSError, ValueError):
        return None
    return record if isinstance(record, dict) else None


def remove_owner_record(pid, directory=None):
    """Delete the record, but only if it is still ours."""
    record = read_owner_record(directory)
    if record is not None and record.get("pid") == pid:
        try:
            os.unlink(owner_path(directory))
        except OSError:
            pass


def pid_alive(pid):
    if not isinstance(pid, int) or pid <= 0:
        return False
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True
