#!/usr/bin/env python3
"""Jog the robot's joints one at a time on a live full-screen table.

    python3 -m qbi.calibration.jog --legs FL       # power only the FL leg
    python3 -m qbi.calibration.jog                 # every leg that answers
    python3 -m qbi.calibration.jog --margin 8      # stay 8 deg off the stops

HOLD THE ROBOT OFF THE GROUND. Quitting relaxes every servo -- it drops.

Keys (also listed at the bottom of the screen):

    up / down       pick the joint                       (also k / j)
    left / right    move it by the step, - / +           (also h / l)
    1 2 5 0         step = 1, 2, 5 or 10 deg
    g               go to an exact angle: type it, Enter (Esc cancels)
    z               go to 0 deg
    r               resume after the runstop button was released
    q               quit (asks first: the robot drops)

Each row shows the position READ from the servo, the target sent, the range
the joint may go and the measured stops.

This module also owns the angle conventions every calibration tool shares:

    logical = (raw - CALIB_OFFSET) * MOTOR_DIR + zero_shift

raw is degrees from the servo's centre step (2048); zero_shift is
params.KNEE_STRAIGHT_DEG on a knee (a bent shin that looks straight is that
far from the IK's straight; applied live, so records store the
`knee_straight_deg` their stops were measured with) and 0 elsewhere.

Limits per joint: the stops in the calibration records, each pulled in by
--margin so a joint is never pushed into a hardstop, and cut so the servo
never crosses its 0/4095 rollover (it would turn the long way round, through
the stops). No record, or a record from a different calibration than params
holds, falls back to params.SAFE_RANGE_DEG_BY_JOINT_TYPE. Arrows stop AT the
limit; a typed angle outside it is refused. Keys pressed during a move are
dropped, so a held arrow never queues moves.

Only joints that answered at startup and belong to --legs are ever written
(a position write turns torque on); the rest stay limp. Raw steps are
written directly, not through ServoDriver.command(), whose per-type clamp
can disagree with the measured stops.
"""

import argparse
import json
import sys
import time
from pathlib import Path

from qbi import params, paths

RECORDS = paths.CALIBRATION_RECORDS
STEPS_PER_DEG = 4096.0 / 360.0
CENTER = 2048
SEAM_MARGIN_DEG = 3.0
BEYOND_STOP_DEG = 3.0   # reading this far past a measured stop: calibration is off
RAMP_DEG = 1.0        # one ramp increment every RAMP_DT_S -> 50 deg/s
RAMP_DT_S = 0.02
READ_EVERY_S = 0.25   # live position refresh
OFF_WARN_DEG = 3.0    # read vs target beyond this: flagged
STEP_KEYS = {"1": 1.0, "2": 2.0, "5": 5.0, "0": 10.0}


def raw_deg(steps):
    """Servo steps -> degrees from the centre step, no calibration applied."""
    return (steps - CENTER) / STEPS_PER_DEG


def wrap180(deg):
    """Into [-180, 180)."""
    return (deg + 180.0) % 360.0 - 180.0


def zero_shift(index):
    """params.KNEE_STRAIGHT_DEG for a knee, 0 otherwise."""
    if params.JOINT_TYPES[index % 3] == "knee":
        return float(params.KNEE_STRAIGHT_DEG)
    return 0.0


def to_raw(index, logical):
    return (logical - zero_shift(index)) * params.MOTOR_DIRS[index] + params.CALIB_OFFSETS[index]


def to_steps(index, logical):
    raw = to_raw(index, logical)
    return CENTER + int(round(raw * STEPS_PER_DEG))


def to_logical(index, steps):
    return (raw_deg(steps) - params.CALIB_OFFSETS[index]) * params.MOTOR_DIRS[index] + zero_shift(index)


def load_limits(margin, records_dir=RECORDS):
    """Per joint index: dict(lo, hi, source, stops) in logical degrees.
    lo/hi is where jogging may go; stops is the measured (low, high), or
    None when there is no usable record."""
    records = {}
    for path in sorted(Path(records_dir).glob("*.json")):
        for name, r in json.loads(path.read_text())["joints"].items():
            if name in params.JOINT_NAMES and r.get("dir") is not None:
                records[name] = r
    limits = []
    for i, name in enumerate(params.JOINT_NAMES):
        r = records.get(name)
        stale = r is not None and (abs(r["offset"] - params.CALIB_OFFSETS[i]) > 0.01
                                   or r["dir"] != params.MOTOR_DIRS[i])
        if r is None or stale:
            lo, hi = params.SAFE_RANGE_DEG_BY_JOINT_TYPE[params.JOINT_TYPES[i % 3]]
            source = "safe range (record is stale)" if stale else "safe range"
            stops = None
        else:
            # follow any change to KNEE_STRAIGHT_DEG since the stops were measured
            moved = zero_shift(i) - float(r.get("knee_straight_deg", 0.0))
            stops = (min(r["end_1_deg"], r["end_2_deg"]) + moved,
                     max(r["end_1_deg"], r["end_2_deg"]) + moved)
            lo, hi = stops[0] + margin, stops[1] - margin
            source = "measured"
        # Rollover: raw = (L - zero_shift) * dir + offset must stay inside (-180, 180).
        d, off = params.MOTOR_DIRS[i], params.CALIB_OFFSETS[i]
        a = (-180.0 + SEAM_MARGIN_DEG - off) * d + zero_shift(i)
        b = (180.0 - SEAM_MARGIN_DEG - off) * d + zero_shift(i)
        seam_lo, seam_hi = min(a, b), max(a, b)
        if lo < seam_lo or hi > seam_hi:
            source += ", cut at seam"
        limits.append({"lo": max(lo, seam_lo), "hi": min(hi, seam_hi),
                       "source": source, "stops": stops})
    return limits


class JogSession:
    """Everything but the screen: which joints are live, where they were
    sent, where they read, and the moves. Driven by the curses UI and,
    with a fake driver, by the tests."""

    def __init__(self, driver, limits, legs, sleep=time.sleep):
        self.driver = driver
        self.limits = limits
        self.sleep = sleep
        self.ids = list(params.SERVO_IDS)
        states = driver.bus.read_states(self.ids)
        wanted = {params.LEG_NAMES.index(n) for n in legs}
        self.answered = [s is not None for s in states]
        self.active = [i for i, s in enumerate(states)
                       if s is not None and i // 3 in wanted]
        self.steps = [None if s is None else s.position for s in states]
        self.read = [None if s is None else self.angle(i, s.position)
                     for i, s in enumerate(states)]
        self.read_steps = list(self.steps)
        self.selected = self.active[0] if self.active else None
        self.step = 5.0
        self.message = ""

    # -- state -------------------------------------------------------------

    def status(self, i):
        if i in self.active:
            return "active"
        return "no reply" if not self.answered[i] else "not in --legs"

    def angle(self, i, steps):
        """A servo reading in joint degrees, unwrapped across the servo's
        0/4095 rollover toward the measured stops (a fully folded knee reads
        -180, not +180)."""
        raw = to_logical(i, steps)
        lim = self.limits[i]
        a, b = lim["stops"] if lim["stops"] else (lim["lo"], lim["hi"])

        def distance(v):
            return 0.0 if a <= v <= b else min(abs(v - a), abs(v - b))
        return min((raw + k * 360.0 for k in (0, -1, 1)), key=distance)

    def target(self, i):
        return None if self.steps[i] is None else self.angle(i, self.steps[i])

    def joint_state(self, i):
        """(movable, note) for a powered joint, from where it was last sent.

        Not movable past the servo's rollover point (any command turns it the
        long way round, into the stop -- only a hand can bring it back) or
        well beyond its measured stops. Resting in the margin next to a stop
        it is movable, but only toward the middle."""
        if i not in self.active:
            return False, self.status(i)
        here, lim = self.target(i), self.limits[i]
        raw = to_raw(i, here)
        edge = 180.0 - SEAM_MARGIN_DEG
        if abs(raw) > edge:
            up = lim["hi"] > here
            how = {"knee": ("unfold", "fold"), "hip_fe": ("swing it back", "swing it forward"),
                   "hip_aa": ("move it", "move it")}[params.JOINT_TYPES[i % 3]]
            return False, (f"past the servo's rollover point, the motor can't move it "
                           f"from here. Torque off (RELAX), then {how[0 if up else 1]} it "
                           f"by hand about {abs(raw) - edge + 2:.0f} deg")
        if lim["stops"]:
            s_lo, s_hi = lim["stops"]
            if not s_lo - BEYOND_STOP_DEG <= here <= s_hi + BEYOND_STOP_DEG:
                return False, (f"reads {here:.1f}, beyond its measured stops "
                               f"{s_lo:.1f} .. {s_hi:.1f} -- check the calibration")
        if here > lim["hi"] + 0.05:
            return True, "resting on its upper stop: can only move down"
        if here < lim["lo"] - 0.05:
            return True, "resting on its lower stop: can only move up"
        return True, ""

    def goal_allowed(self, i, goal, start=None):
        """A goal is fine inside the range, or -- from the pad next to a
        stop -- anywhere between where the joint is and the range (moving
        toward the middle). Not moving at all is always fine."""
        start = self.target(i) if start is None else start
        lim = self.limits[i]
        if abs(goal - start) < 0.05:
            return True
        if lim["lo"] <= goal <= lim["hi"]:
            return True
        if start > lim["hi"]:
            return lim["hi"] < goal < start
        if start < lim["lo"]:
            return start < goal < lim["lo"]
        return False

    def runstopped(self):
        return bool(self.driver.runstopped)

    def refresh(self):
        """Re-read the active joints (one sync-read)."""
        states = self.driver.bus.read_states([self.ids[i] for i in self.active])
        for i, s in zip(self.active, states):
            self.read[i] = None if s is None else self.angle(i, s.position)
            self.read_steps[i] = None if s is None else s.position

    def write(self):
        self.driver.bus.sync_write_positions(
            [self.ids[i] for i in self.active],
            [self.steps[i] for i in self.active], speed=params.SERVO_SPEED)

    # -- actions -----------------------------------------------------------

    def select(self, delta):
        if self.selected is None:
            return
        k = self.active.index(self.selected)
        self.selected = self.active[(k + delta) % len(self.active)]

    def set_step(self, deg):
        self.step = deg
        self.message = f"step is now {deg:g} deg"

    def nudge(self, sign):
        """Arrow key: move by the step, stopping AT the limit. From the pad
        next to a stop, only the step toward the middle moves."""
        i = self.selected
        lim, here = self.limits[i], self.target(i)
        want = here + sign * self.step
        if sign > 0 and here >= lim["hi"] - 0.05 or sign < 0 and here <= lim["lo"] + 0.05:
            self.message = (f"{params.JOINT_NAMES[i]} is at its "
                            f"{'upper' if sign > 0 else 'lower'} limit -- not moving")
            return False
        goal = min(max(want, lim["lo"]), lim["hi"]) if lim["lo"] <= here <= lim["hi"] else want
        if not self.goal_allowed(i, goal, here):
            goal = min(max(want, lim["lo"]), lim["hi"])
        note = "  (stopped at the limit)" if abs(goal - want) > 0.05 else ""
        return self._move(i, goal, note)

    def go_to(self, goal):
        """Typed angle: refused if outside the range."""
        i = self.selected
        lim = self.limits[i]
        if not self.goal_allowed(i, goal):
            self.message = (f"REFUSED: {goal:.1f} is outside {lim['lo']:.1f} .. "
                            f"{lim['hi']:.1f} -- nothing moved")
            return False
        return self._move(i, goal, "")

    def _move(self, i, goal, note):
        if self.runstopped():
            self.message = "RUNSTOP is on -- release the button, then press r"
            return False
        start = self.target(i)
        movable, note = self.joint_state(i)
        if not movable:
            self.message = f"{params.JOINT_NAMES[i]}: {note}"
            return False
        if not self.goal_allowed(i, goal, start):
            self.message = f"REFUSED: {goal:.1f} -- nothing moved"
            return False
        n = max(1, int(abs(goal - start) / RAMP_DEG + 0.999))
        for k in range(1, n + 1):
            self.steps[i] = to_steps(i, start + (goal - start) * k / n)
            self.write()
            self.sleep(RAMP_DT_S)
        self.message = f"{params.JOINT_NAMES[i]} -> {goal:.1f}{note}"
        return True

    def resume(self):
        """After the runstop button is released: re-energise where it lies."""
        if not self.runstopped():
            self.message = "runstop is not on"
            return False
        if not self.driver.runstop_clear:
            self.message = "the runstop button is still engaged -- release it first"
            return False
        if not self.driver.resume_after_runstop(measured_first=False):
            self.message = "resume refused by the runstop daemon"
            return False
        states = self.driver.bus.read_states([self.ids[i] for i in self.active])
        if any(s is None for s in states):
            self.driver.latch_runstop("jog resume: a servo did not answer")
            self.message = "a servo did not answer -- staying stopped"
            return False
        for i, s in zip(self.active, states):
            self.steps[i] = s.position
        self.write()
        self.message = "resumed where the joints lie"
        return True


# -- screen ----------------------------------------------------------------

HELP = [
    "[up/down] pick joint    [left/right] move -/+ step    [1] [2] [5] [0] step 1/2/5/10 deg",
    "[g] go to an angle      [z] go to 0                   [r] resume after runstop    [q] quit",
]


def draw(scr, s, curses):
    scr.erase()
    h, w = scr.getmaxyx()

    def put(y, x, text, attr=0):
        if 0 <= y < h and x < w:
            try:
                scr.addstr(y, x, text[: max(0, w - x - 1)], attr)
            except curses.error:
                pass

    legs = sorted({params.LEG_NAMES[i // 3] for i in s.active})
    head = (f" QBi jog   legs: {' '.join(legs) or '-'}   step: {s.step:g} deg   "
            "HOLD THE ROBOT -- quitting drops it ")
    put(0, 0, head, curses.A_REVERSE)
    if s.runstopped():
        put(1, 0, " RUNSTOP ON -- servos limp. Release the button, then press r. ",
            curses.A_REVERSE | curses.A_BOLD)
    put(2, 0, "    joint         now   target       can go            stops (measured)")
    for row, i in enumerate(range(len(params.JOINT_NAMES))):
        y = 3 + row
        name = params.JOINT_NAMES[i]
        if i not in s.active:
            put(y, 0, f"    {name:10s}  {s.status(i)} -- limp", curses.A_DIM)
            continue
        lim = s.limits[i]
        now = s.read[i]
        tgt = s.target(i)
        stops = ("%6.1f .. %6.1f" % lim["stops"]) if lim["stops"] else "   (none)"
        now_s = "    ?" if now is None else f"{now:6.1f}"
        flag = ""
        movable, note = s.joint_state(i)
        if note:
            flag = ("  !! " if not movable else "  ") + note
        elif now is not None and abs(now - tgt) > OFF_WARN_DEG:
            flag = "  ! off target"
        elif tgt <= lim["lo"] + 0.05 or tgt >= lim["hi"] - 0.05:
            flag = "  at limit"
        line = (f"{'>' if i == s.selected else ' '}   {name:10s} {now_s}  {tgt:6.1f}"
                f"   {lim['lo']:6.1f} .. {lim['hi']:6.1f}   {stops}{flag}")
        put(y, 0, line, curses.A_BOLD | curses.A_REVERSE if i == s.selected else 0)
    y = 3 + len(params.JOINT_NAMES) + 1
    if s.selected is not None:
        lim = s.limits[s.selected]
        put(y, 0, f"  {params.JOINT_NAMES[s.selected]}: range "
                  f"{lim['lo']:.1f} .. {lim['hi']:.1f}  ({lim['source']})")
    put(y + 1, 0, f"  {s.message}", curses.A_BOLD)
    for k, text in enumerate(HELP):
        put(y + 3 + k, 0, "  " + text)
    scr.refresh()


def ask_line(scr, s, curses, prompt):
    """Read a line on the bottom of the screen. None if Esc."""
    h, _ = scr.getmaxyx()
    buf = ""
    scr.nodelay(False)
    try:
        while True:
            s.message = prompt + buf + "_"
            draw(scr, s, curses)
            ch = scr.get_wch()
            if ch in ("\n", "\r", curses.KEY_ENTER):
                return buf
            if ch == "\x1b":
                return None
            if ch in (curses.KEY_BACKSPACE, "\x7f", "\b"):
                buf = buf[:-1]
            elif isinstance(ch, str) and (ch.isdigit() or ch in ".-+"):
                buf += ch
    finally:
        scr.nodelay(True)


def ui(scr, s, curses):
    curses.curs_set(0)
    scr.nodelay(True)
    scr.keypad(True)
    s.message = "ready -- arrows to move, g to type an angle"
    last_read = 0.0
    while True:
        now = time.monotonic()
        if now - last_read >= READ_EVERY_S:
            s.refresh()
            last_read = now
        draw(scr, s, curses)
        try:
            ch = scr.get_wch()
        except curses.error:
            time.sleep(0.03)
            continue
        moved = False
        if ch in (curses.KEY_UP, "k"):
            s.select(-1)
        elif ch in (curses.KEY_DOWN, "j"):
            s.select(+1)
        elif ch in (curses.KEY_LEFT, "h"):
            moved = s.nudge(-1)
        elif ch in (curses.KEY_RIGHT, "l"):
            moved = s.nudge(+1)
        elif isinstance(ch, str) and ch in STEP_KEYS:
            s.set_step(STEP_KEYS[ch])
        elif ch == "z":
            moved = s.go_to(0.0)
        elif ch == "g":
            lim = s.limits[s.selected]
            text = ask_line(scr, s, curses,
                            f"go to ({lim['lo']:.1f} .. {lim['hi']:.1f}), Enter / Esc: ")
            if text is None or text in ("", "-", "+", "."):
                s.message = "cancelled"
            else:
                try:
                    moved = s.go_to(float(text))
                except ValueError:
                    s.message = f"not a number: {text}"
        elif ch == "r":
            s.resume()
        elif ch == "q":
            s.message = "Quit? The servos relax and the robot DROPS.  y = quit, any other key = stay"
            draw(scr, s, curses)
            scr.nodelay(False)
            answer = scr.get_wch()
            scr.nodelay(True)
            if answer in ("y", "Y"):
                return
            s.message = "staying"
        if moved:
            curses.flushinp()        # a held arrow must not queue moves
            s.refresh()
            last_read = time.monotonic()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--legs", nargs="+", choices=params.LEG_NAMES,
                   default=list(params.LEG_NAMES),
                   help="only power and jog these legs (default: all that answer)")
    p.add_argument("--margin", type=float, default=5.0,
                   help="stay this many degrees inside each measured stop (default 5)")
    p.add_argument("--port", default=params.SERIAL_PORT)
    args = p.parse_args(argv)

    import curses
    from qbi.hardware.servo_driver import ServoDriver

    limits = load_limits(args.margin)
    with ServoDriver(port=args.port) as driver:
        session = JogSession(driver, limits, args.legs)
        if not session.active:
            print("Nothing to jog: no servo on the chosen legs answered.")
            return 1
        session.write()   # hold the jogged joints exactly where they are
        try:
            curses.wrapper(ui, session, curses)
        finally:
            print("Relaxing all servos (the robot drops).")
        silent = [params.JOINT_NAMES[i] for i in range(12) if not session.answered[i]]
        if silent:
            print("These did not answer and were left alone: " + ", ".join(silent))
    return 0


if __name__ == "__main__":
    sys.exit(main())
