#!/usr/bin/env python3
"""Bring up and tune the servo bus over the custom PCB's UART link.

    python3 qbi_hardware/dev_test_scripts/test_uart_bus.py            # full check
    python3 qbi_hardware/dev_test_scripts/test_uart_bus.py --gpio-only  # no servos needed
    python3 qbi_hardware/dev_test_scripts/test_uart_bus.py --sweep      # tune tx_tail_us
    python3 qbi_hardware/dev_test_scripts/test_uart_bus.py --set-return-delay

Run this FIRST after wiring the PCB, before trusting any other hardware
script. It works up the stack in the order things can break:

    environment  -> is the UART actually free, or is Linux using it?
    GPIO         -> does the direction pin exist and toggle?
    ping         -> do servos answer at all?
    reliability  -> do they answer EVERY time, or 95% of the time?
    timing       -> how much of the 20ms control budget does a tick cost?

The reliability step is the one that matters. A half-duplex bus that works
95% of the time looks fine in a quick test and produces a leg that
occasionally stops mid-gait, which is a miserable thing to debug later.

NOT part of the automated test suite -- opens a real serial port and needs a
robot on the other end.
"""

import argparse
import statistics
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from qbi_hardware.Feetech import FeetechQBi, GpioDirection  # noqa: E402
from qbi_hardware import qbi_robot_parameters as params  # noqa: E402

CONTROL_PERIOD_MS = 20.0   # one 50Hz tick


# -- environment ----------------------------------------------------------

def check_environment(port):
    """Is anything else using this port, and can we open it at all?"""
    print("\n1. Environment")
    ok = True

    device = Path(port)
    if not device.exists():
        print(f"   FAIL  {port} does not exist")
        return False

    # A serial console is the single most likely reason a fresh PCB build
    # produces garbage: a getty and the kernel both talk on the same wire.
    unit = f"serial-getty@{device.name}.service"
    try:
        active = subprocess.run(["systemctl", "is-active", unit],
                                capture_output=True, text=True).stdout.strip()
        if active == "active":
            print(f"   FAIL  {unit} is running -- a login prompt is on your "
                  f"servo bus")
            print(f"         sudo systemctl disable --now {unit}")
            ok = False
        else:
            print(f"   ok    no getty on {device.name}")
    except FileNotFoundError:
        pass

    try:
        cmdline = Path("/boot/firmware/cmdline.txt").read_text()
        if "console=serial" in cmdline:
            print("   FAIL  kernel console is on the serial port "
                  "(console=serial0 in cmdline.txt)")
            print("         remove it from /boot/firmware/cmdline.txt and reboot")
            ok = False
        else:
            print("   ok    no kernel console on serial")
    except OSError:
        pass

    try:
        import serial
        probe = serial.Serial(port, params.BAUD_RATE, timeout=0.05)
        probe.close()
        print(f"   ok    {port} opens at {params.BAUD_RATE} baud")
    except Exception as exc:
        print(f"   FAIL  cannot open {port}: {exc}")
        if "Permission" in str(exc):
            print("         you may need to be in the 'dialout' group")
        ok = False

    return ok


# -- direction pin --------------------------------------------------------

def check_gpio(gpio, chip):
    """Claim the direction pin and confirm it actually moves."""
    print("\n2. Direction pin")
    strategy = GpioDirection(gpio=gpio, chip=chip, verbose=False)

    if not strategy.available:
        print("   FAIL  lgpio not installed  ->  sudo apt install python3-lgpio")
        return False

    try:
        strategy.open()
    except RuntimeError as exc:
        print(f"   FAIL  {exc}")
        return False

    try:
        print(f"   ok    claimed GPIO{gpio} on gpiochip{chip}")
        strategy.begin_transmit()
        high = strategy.read_level()
        strategy.end_transmit()
        low = strategy.read_level()

        if high == 1 and low == 0:
            print("   ok    toggles: transmit=1, receive=0")
        else:
            print(f"   FAIL  pin did not toggle (transmit read {high}, "
                  f"receive read {low})")
            return False

        # Timing the flip matters: it happens twice per bus transaction, and
        # at 1Mbaud a whole 8-byte packet is only ~80us.
        samples = []
        for _ in range(200):
            started = time.perf_counter()
            strategy.begin_transmit()
            strategy.end_transmit()
            samples.append((time.perf_counter() - started) * 1e6)
        print(f"   ok    flip pair costs {statistics.median(samples):.1f}us "
              f"median, {max(samples):.1f}us worst")
        return True
    finally:
        strategy.close()


# -- servos ---------------------------------------------------------------

def check_ping(bus, servo_ids):
    """Which servos answer at all?"""
    print("\n3. Servo ping")
    found, missing = [], []
    for servo_id in servo_ids:
        (found if bus.ping(servo_id) is not None else missing).append(servo_id)

    if found:
        print(f"   ok    {len(found)}/{len(servo_ids)} answered: {found}")
    if missing:
        print(f"   FAIL  no answer from {missing}")
        if len(missing) == len(servo_ids):
            print("         nothing at all replied. Check: servo power, the")
            print("         direction pin wiring, and that TX/RX aren't swapped.")
    return found, missing


def check_reliability(bus, servo_ids, rounds):
    """Do they answer EVERY time? Intermittent is worse than dead."""
    print(f"\n4. Reliability ({rounds} reads per servo)")
    worst = 100.0
    for servo_id in servo_ids:
        good = sum(1 for _ in range(rounds) if bus.read_state(servo_id) is not None)
        rate = good / rounds * 100.0
        worst = min(worst, rate)
        mark = "ok  " if rate == 100.0 else "FAIL" if rate < 90.0 else "warn"
        print(f"   {mark}  servo {servo_id}: {good}/{rounds} ({rate:.0f}%)")

    stats = bus.port.stats
    if stats["echo_timeouts"]:
        print(f"   warn  {stats['echo_timeouts']} short echoes -- the bus is "
              f"not feeding our own bytes back as expected")
    return worst


def check_timing(bus, servo_ids):
    """Does a control tick's worth of traffic fit in 20ms?"""
    print("\n5. Timing against the 50Hz budget")

    reads = []
    for _ in range(50):
        started = time.perf_counter()
        bus.read_state(servo_ids[0])
        reads.append((time.perf_counter() - started) * 1000.0)

    steps = [2048] * len(servo_ids)
    writes = []
    for _ in range(50):
        started = time.perf_counter()
        bus.sync_write_positions(servo_ids, steps)
        writes.append((time.perf_counter() - started) * 1000.0)

    read_ms = statistics.median(reads)
    write_ms = statistics.median(writes)
    # A control tick is one sync-write for all 12 plus one round-robin read.
    tick_ms = read_ms + write_ms
    used = tick_ms / CONTROL_PERIOD_MS * 100.0

    print(f"   read  (1 servo):  {read_ms:5.2f} ms median, "
          f"{max(reads):5.2f} worst")
    print(f"   write ({len(servo_ids)} servos): {write_ms:5.2f} ms median, "
          f"{max(writes):5.2f} worst")
    print(f"   tick  total:      {tick_ms:5.2f} ms of {CONTROL_PERIOD_MS:.0f} ms "
          f"({used:.0f}% of budget)")

    if used < 50:
        print("   ok    comfortable headroom for 50Hz")
    elif used < 80:
        print("   warn  tight but workable -- watch for missed deadlines")
    else:
        print("   FAIL  will not hold 50Hz")
    return used


# -- tuning ---------------------------------------------------------------

def sweep_tx_tail(port, servo_ids, values, rounds):
    """Find the smallest tx_tail_us that gives a perfect read rate.

    The guard covers the gap between the kernel calling the FIFO empty and
    the last stop bit actually leaving. Too small truncates our own packet;
    too large eats into the reply window. Measure, don't guess.
    """
    print(f"\nSweeping tx_tail_us ({rounds} reads per value)")
    print(f"   {'tail_us':>8}  {'success':>8}  verdict")
    best = None

    for tail in values:
        bus = FeetechQBi(port=port, baud=params.BAUD_RATE,
                         servo_ids=servo_ids, tx_tail_us=tail)
        try:
            bus.open()
            good = total = 0
            for servo_id in servo_ids:
                for _ in range(rounds):
                    total += 1
                    good += bus.read_state(servo_id) is not None
            rate = good / total * 100.0 if total else 0.0
        except Exception as exc:
            print(f"   {tail:8.0f}  {'--':>8}  error: {exc}")
            continue
        finally:
            try:
                bus.close()
            except Exception:
                pass

        verdict = "perfect" if rate == 100.0 else "lossy"
        if rate == 100.0 and best is None:
            best = tail
            verdict = "perfect  <- smallest that works"
        print(f"   {tail:8.0f}  {rate:7.1f}%  {verdict}")

    if best is None:
        print("\n   Nothing reached 100%. Try --set-return-delay first, which")
        print("   makes the servos wait longer before answering.")
    else:
        print(f"\n   Set BUS_TX_TAIL_US = {best:.0f} in qbi_robot_parameters.py")
    return best


def set_return_delay(bus, servo_ids, value):
    """Raise Return_Delay_Time so servos wait before replying.

    This is the single most effective knob for making a software-timed
    half-duplex turnaround reliable: it widens the window between our last
    bit going out and the servo's first bit coming back.
    """
    print(f"\nSetting Return_Delay_Time = {value} (~{value * 2}us) on all servos")
    for servo_id in servo_ids:
        try:
            bus.write_reg(servo_id, "Return_Delay_Time", value)
            readback = bus.read_reg(servo_id, "Return_Delay_Time")
            mark = "ok  " if readback == value else "FAIL"
            print(f"   {mark}  servo {servo_id}: reads back {readback}")
        except Exception as exc:
            print(f"   FAIL  servo {servo_id}: {exc}")


# -- driver ---------------------------------------------------------------

def build_parser():
    p = argparse.ArgumentParser(
        description="Bring up and tune the UART servo bus.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--gpio", type=int, default=params.BUS_DIRECTION_GPIO)
    p.add_argument("--chip", type=int, default=params.BUS_DIRECTION_CHIP)
    p.add_argument("--tx-tail-us", type=float, default=params.BUS_TX_TAIL_US)
    p.add_argument("--rounds", type=int, default=20,
                   help="reads per servo for the reliability check")
    p.add_argument("--gpio-only", action="store_true",
                   help="check environment and the pin, then stop (no servos)")
    p.add_argument("--sweep", action="store_true",
                   help="sweep tx_tail_us and report the smallest that works")
    p.add_argument("--sweep-values", default="0,50,100,200,400,800",
                   help="microsecond values to try")
    p.add_argument("--set-return-delay", nargs="?", type=int,
                   const=params.BUS_RETURN_DELAY, default=None,
                   metavar="N",
                   help=f"write Return_Delay_Time to every servo "
                        f"(default {params.BUS_RETURN_DELAY})")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    servo_ids = params.SERVO_IDS

    print(f"QBi servo bus check -- {args.port} @ {params.BAUD_RATE} baud")

    if not check_environment(args.port):
        print("\nEnvironment problems above will break everything else. "
              "Fix them first.")
        return 1

    uart = "ttyAMA" in args.port or "serial" in args.port
    if uart and not check_gpio(args.gpio, args.chip):
        print("\nThe direction pin has to work before the bus can.")
        return 1
    if not uart:
        print("\n2. Direction pin\n   skipped -- USB adapter handles direction "
              "in hardware")

    if args.gpio_only:
        print("\nStopping before touching servos (--gpio-only).")
        return 0

    if args.sweep:
        values = [float(v) for v in args.sweep_values.split(",")]
        return 0 if sweep_tx_tail(args.port, servo_ids, values,
                                  args.rounds) is not None else 1

    bus = FeetechQBi(port=args.port, baud=params.BAUD_RATE,
                     servo_ids=servo_ids, tx_tail_us=args.tx_tail_us)
    try:
        bus.open()
    except Exception as exc:
        print(f"\nCould not open the bus: {exc}")
        return 1

    try:
        print(f"   using {bus.port.describe()}")

        if args.set_return_delay is not None:
            set_return_delay(bus, servo_ids, args.set_return_delay)

        found, missing = check_ping(bus, servo_ids)
        if not found:
            return 1

        worst = check_reliability(bus, found, args.rounds)
        used = check_timing(bus, found)

        print("\n" + "-" * 52)
        if missing:
            print(f"{len(missing)} servo(s) not responding: {missing}")
            return 1
        if worst < 100.0:
            print(f"Bus works but drops packets (worst {worst:.0f}%).")
            print("Try:  --set-return-delay      then  --sweep")
            return 1
        if used >= 80:
            print("Bus is reliable but too slow for 50Hz.")
            return 1
        print("Bus is healthy: all servos responding, no dropped packets, "
              "50Hz achievable.")
        return 0
    finally:
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
