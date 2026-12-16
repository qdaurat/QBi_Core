#!/usr/bin/env python3
"""Live table of every servo: position, heat, load, faults, and who's silent.

    python3 -m qbi.monitor.servo_status              # live, 5 Hz
    python3 -m qbi.monitor.servo_status --once       # one snapshot
    python3 -m qbi.monitor.servo_status --log s.csv  # live + CSV

READ-ONLY: it never writes a register, never enables torque, and does not
relax the servos on exit either, so it is safe on a standing or limp robot.
It owns the bus while it runs, so not alongside a walking program; for
telemetry during a walk use the controller's servo log (same CSV columns).

Each refresh is ONE sync-read of all 12 servos (~12 ms at 250k), shown as it
came back: a missed servo is not retried, so a flaky one shows in ok%. Per
servo: joint, bus id, reply rate, time since its last reply, position
(logical degrees), temperature, voltage, load, current and fault flags.
Under the table, the verdict the safety monitor would reach, including a
whole chain gone silent (a cable or header rather than three servos).

Reading the columns:
  - one servo's ok% falling, last reply climbing -> its connector or cable;
  - every servo on one chain silent together -> that chain's cable or header;
  - every servo flaky -> the bus itself (power, baud, turnaround timing:
    qbi.factory.bus_bringup);
  - temperature climbing with load pinned -> a stalled or overloaded joint.
"""

import argparse
import sys
import time

from qbi import params
from qbi.monitor.servo_health import ServoHealthMonitor

RED, YELLOW, DIM, RESET = "\033[31m", "\033[33m", "\033[2m", "\033[0m"


def build_parser():
    p = argparse.ArgumentParser(
        description="Read-only live servo telemetry table (one sync-read per "
                    "refresh). Never touches torque.")
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--rate", type=float, default=5.0, metavar="HZ",
                   help="refreshes per second (default 5)")
    p.add_argument("--once", action="store_true",
                   help="print one snapshot and exit")
    p.add_argument("--count", type=int, default=None, metavar="N",
                   help="stop after N refreshes")
    p.add_argument("--log", metavar="PATH", default=None,
                   help="also write every sample to this CSV "
                        "(same columns as the controller's servo log)")
    p.add_argument("--no-color", action="store_true")
    return p


class StatusTable:
    """Accumulates samples and renders the table. No I/O of its own."""

    def __init__(self, joint_names, servo_ids, to_degrees, chains=None,
                 color=True):
        self.joint_names = list(joint_names)
        self.servo_ids = list(servo_ids)
        self.to_degrees = to_degrees
        self.color = color
        self.health = ServoHealthMonitor(joint_names=self.joint_names,
                                         servo_ids=self.servo_ids,
                                         chains=chains)
        self.latest = [None] * len(self.servo_ids)
        self.answered_last = [False] * len(self.servo_ids)
        self.polls = 0

    def update(self, states, now=None):
        now = time.monotonic() if now is None else now
        self.polls += 1
        for index, state in enumerate(states):
            self.health.note(index, state, now=now)
            self.answered_last[index] = state is not None
            if state is not None:
                self.latest[index] = state

    def render(self, header="", now=None):
        now = time.monotonic() if now is None else now
        report = self.health.check(now=now)
        answering = sum(self.answered_last)
        lines = [f"{header}poll {self.polls}   {answering}/{len(self.servo_ids)} "
                 f"answered the last poll   temp limit "
                 f"{self.health.max_temp_c:.0f}C",
                 f"{'joint':<10} {'id':>3} {'ok%':>5} {'last':>6} {'pos°':>7} "
                 f"{'temp':>5} {'volt':>5} {'load':>5} {'curr':>5}  faults"]
        for i, name in enumerate(self.joint_names):
            attempts = self.health.attempts.get(i, 0)
            ok = self.health.successes.get(i, 0)
            pct = f"{100.0 * ok / attempts:.0f}" if attempts else "-"
            seen = self.health.last_seen.get(i)
            last = "never" if seen is None else f"{now - seen:.1f}s"
            state = self.latest[i]
            if state is None:
                cells = f"{'-':>7} {'-':>5} {'-':>5} {'-':>5} {'-':>5}  -"
            else:
                pos = self.to_degrees(i, state.position)
                faults = ",".join(state.faults) or "-"
                cells = (f"{pos:7.1f} {state.temperature:4d}C "
                         f"{state.voltage:4.1f}V {state.load:5d} "
                         f"{state.current:5d}  {faults}")
            row = (f"{name:<10} {self.servo_ids[i]:>3} {pct:>5} {last:>6} "
                   f"{cells}")
            lines.append(self._paint(row, i, state))
        if report.ok:
            lines.append("health: OK" + (f"   (hottest {report.hottest} "
                                         f"{report.hottest_c:.0f}C)"
                                         if report.hottest else ""))
        else:
            lines.append(self._wrap(RED, "health: " + report.reason))
        if report.hot and report.ok:
            lines.append(self._wrap(YELLOW, "warm: " + ", ".join(report.hot)))
        return "\n".join(lines)

    def _paint(self, row, index, state):
        if not self.answered_last[index]:
            return self._wrap(RED, row + "   <- no reply")
        if state is not None and state.faults:
            return self._wrap(RED, row)
        if state is not None and state.temperature >= self.health.warn_temp_c:
            return self._wrap(YELLOW, row)
        return row

    def _wrap(self, code, text):
        return f"{code}{text}{RESET}" if self.color else text


def read_once(driver):
    """One sync-read of every servo, NOT retried: what the bus really gave.
    A bus error comes back as every servo missing."""
    try:
        return driver.bus.read_states(driver.servo_ids)
    except Exception:
        return [None] * len(driver.servo_ids)


def main(argv=None):
    args = build_parser().parse_args(argv)
    from qbi.hardware.servo_driver import ServoDriver

    driver = ServoDriver(port=args.port, verbose=False)
    try:
        driver.open()
    except Exception as exc:
        print(f"Could not open the servo bus on {args.port}: {exc}")
        return 1

    color = sys.stdout.isatty() and not args.no_color
    table = StatusTable(driver.joint_names, driver.servo_ids,
                        driver.steps_to_degrees, chains=params.SERVO_CHAINS,
                        color=color)
    table.health.adopt_servo_limits(driver)

    log = None
    if args.log:
        from qbi.monitor.servo_log import ServoLog
        log = ServoLog(args.log, driver.joint_names, driver.servo_ids,
                       to_degrees=driver.steps_to_degrees)

    header = f"QBi servos  {args.port} @ {params.BAUD_RATE}   "
    period = 1.0 / max(args.rate, 0.1)
    live = not args.once and sys.stdout.isatty()
    try:
        while True:
            started = time.monotonic()
            states = read_once(driver)
            table.update(states, now=started)
            if log:
                for index, state in enumerate(states):
                    log.write(index, state, tick=table.polls, now=started)
            text = table.render(header=header)
            if live:
                print("\033[H\033[J" + text + f"\n{DIM}Ctrl+C quits{RESET}",
                      flush=True)
            else:
                print(text + "\n", flush=True)
            if args.once or (args.count and table.polls >= args.count):
                break
            time.sleep(max(0.0, period - (time.monotonic() - started)))
    except KeyboardInterrupt:
        pass
    finally:
        if log:
            log.close()
            print(f"{log.rows} rows written to {log.path}")
        # relax=False: never write to the servos, not even torque off; a
        # standing robot stays standing.
        driver.close(relax=False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
