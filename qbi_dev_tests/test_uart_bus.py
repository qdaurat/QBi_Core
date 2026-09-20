#!/usr/bin/env python3
"""Bring up and tune the servo bus over the custom PCB's UART link.

    python3 qbi_dev_tests/test_uart_bus.py            # full check
    python3 qbi_dev_tests/test_uart_bus.py --gpio-only  # no servos needed
    python3 qbi_dev_tests/test_uart_bus.py --echo-only  # bisect the link
    python3 qbi_dev_tests/test_uart_bus.py --scan       # find any id/baud
    python3 qbi_dev_tests/test_uart_bus.py --sweep      # tune tx_tail_us
    python3 qbi_dev_tests/test_uart_bus.py --set-return-delay

Run this FIRST after wiring the PCB, before trusting any other hardware
script. It works up the stack in the order things can break:

    environment  -> is the UART actually free, or is Linux using it?
    GPIO         -> does the direction pin exist and toggle?
    echo         -> do we hear ourselves? bisects our side vs the servos'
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

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_hardware.feetech import FeetechQBi, GpioDirection  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402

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

def check_echo(port, gpio, chip):
    """Do we hear our own transmission come back off DATA_LINE?

    The single most useful test on this bus, because it bisects the fault
    cleanly. The Pi's RX taps DATA_LINE through the divider, and the buffer
    drives DATA_LINE while we transmit -- so a correct link MUST feed our own
    bytes back at us.

        echo present -> Pi TX reaches the wire, OE polarity is right, the
                        divider works, and the baud rate is clean. Everything
                        on our side is proven; look servo-side.
        echo absent  -> the fault is on our side, before the servos are even
                        involved.

    It does NOT prove servo power: the buffer's VCC comes from a node shared
    with the Pi's own 5V rail, so a flat or disconnected battery gives a
    perfect echo and zero servo replies.
    """
    import serial
    import lgpio

    print("\n3. Loopback echo")
    pattern = bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])

    handle = lgpio.gpiochip_open(chip)
    lgpio.gpio_claim_output(handle, gpio, 0)
    ser = serial.Serial(port, params.BAUD_RATE, timeout=0.05)

    def shot(drive):
        ser.reset_input_buffer()
        if drive:
            lgpio.gpio_write(handle, gpio, 1)
        ser.write(pattern)
        ser.flush()
        if drive:
            lgpio.gpio_write(handle, gpio, 0)
        time.sleep(0.02)
        return ser.read(64)

    try:
        driven = shot(True)
        undriven = shot(False)
    finally:
        lgpio.gpio_write(handle, gpio, 0)
        lgpio.gpio_free(handle, gpio)
        lgpio.gpiochip_close(handle)
        ser.close()

    if driven.startswith(pattern):
        print(f"   ok    {len(pattern)} bytes returned intact -- TX, OE "
              f"polarity, divider and baud all good")
        if undriven:
            print("   warn  bytes also came back with the buffer DISABLED; "
                  "OE may not be gating anything")
        return True

    if driven:
        print(f"   FAIL  echo corrupt: sent {pattern.hex(' ')}")
        print(f"         got  {driven.hex(' ')}")
        print("         signal integrity or a baud mismatch on our own loopback")
    else:
        print("   FAIL  no echo -- our own bytes never came back")
        print("         TX may not reach DATA_LINE (buffer/OE wiring), RX may")
        print("         not tap it (divider), or GPIO14/15 aren't routed to")
        print("         the UART at all")
        if undriven:
            print("         NOTE: echo appeared with the buffer DISABLED -- "
                  "OE polarity looks inverted")
    return False


def scan_bus(port, gpio, chip, bauds, ids):
    """Sweep IDs and baud rates looking for anything that answers.

    For when nothing responds at the configured settings: separates "wrong
    ID / wrong baud" from "nothing is alive on this wire".

    Baud is the interesting axis on the PCB. A meter can confirm a reply is
    on the wire and still tell you nothing about whether its EDGES arrive in
    time: at 1Mbaud a bit is 1us, and a ~1k pull-up driving a 12-servo daisy
    chain of a few hundred pF takes a large fraction of that to swing. If
    replies decode at 250k but not 1M, the fault is slew rate, not level,
    and no amount of further divider tuning will fix it.

    The release below is TIMED, not tcdrain. This used to call ser.flush()
    and drop OE straight after, which is precisely what
    port_handler.write_bytes refuses to do on the half-duplex path: on the
    Pi 5's PL011 tcdrain returns ~3ms after a 60us packet, so the buffer kept
    driving the line through the entire reply window (Return_Delay is ~500us)
    and crushed every answer. That made this scan report "no response" at
    every baud even on a perfectly good bus -- it could not have found a
    servo if one had been shouting.
    """
    import serial
    import lgpio

    from qbi_hardware.feetech.port_handler import _busy_wait_us

    handle = lgpio.gpiochip_open(chip)
    lgpio.gpio_claim_output(handle, gpio, 0)

    def ping_packet(servo_id):
        head = [0xFF, 0xFF, servo_id, 0x02, 0x01]
        return bytes(head + [(~sum(head[2:])) & 0xFF])

    try:
        for baud in bauds:
            ser = serial.Serial(port, baud, timeout=0.008)
            found = []
            try:
                wire_us = 10 * 1_000_000.0 / baud     # microseconds per byte
                for servo_id in ids:
                    packet = ping_packet(servo_id)
                    ser.reset_input_buffer()
                    lgpio.gpio_write(handle, gpio, 1)
                    ser.write(packet)
                    _busy_wait_us(len(packet) * wire_us + 80.0)
                    lgpio.gpio_write(handle, gpio, 0)
                    reply = ser.read(len(packet) + 6)
                    # Anything past our own echo means somebody answered.
                    if len(reply) > len(packet):
                        found.append(servo_id)
            finally:
                ser.close()

            print(f"   {baud:>9} baud, {len(ids)} ids: "
                  f"{found if found else 'no response'}")
            if found:
                return baud, found
    finally:
        lgpio.gpio_write(handle, gpio, 0)
        lgpio.gpio_free(handle, gpio)
        lgpio.gpiochip_close(handle)
    return None, []


def check_ping(bus, servo_ids):
    """Which servos answer at all?"""
    print("\n4. Servo ping")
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
    print(f"\n5. Reliability ({rounds} reads per servo)")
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
    print("\n6. Timing against the 50Hz budget")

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
    bit going out and the servo's first bit coming back. A servo with the
    delay at ~0 starts replying microseconds after our stop bit -- while our
    buffer is still driving the line -- and the reply is crushed unheard.

    Two subtleties:
      - The register lives in EEPROM, which ships write-LOCKED. Each write
        is wrapped in unlock -> write -> relock or it lands on nothing.
      - This must work BLIND: the whole point of raising the delay is that
        reads may not be working yet. A failed read-back is reported as
        'written blind', not as failure.
    """
    print(f"\nSetting Return_Delay_Time = {value} (~{value * 2}us) on all servos")
    print("   (EEPROM register: unlocking, writing, relocking each servo)")
    for servo_id in servo_ids:
        try:
            bus.set_eeprom_lock(servo_id, False)
            bus.write_reg(servo_id, "Return_Delay_Time", value)
            bus.set_eeprom_lock(servo_id, True)
            readback = bus.read_reg(servo_id, "Return_Delay_Time")
            if readback == value:
                print(f"   ok    servo {servo_id}: reads back {readback}")
            elif readback is None:
                print(f"   sent  servo {servo_id}: written blind "
                      f"(reads not working yet -- expected during bring-up)")
            else:
                print(f"   FAIL  servo {servo_id}: reads back {readback}")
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
    p.add_argument("--echo-only", action="store_true",
                   help="stop after the loopback echo test (no servos needed)")
    p.add_argument("--scan", action="store_true",
                   help="sweep every id and several bauds looking for life")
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


def _explain_silent_bus():
    """Nothing answered, but our own loopback is fine. Say what that means.

    The echo passing rules out every fault on the Pi side, so the remaining
    causes are all electrical and downstream of the buffer output.
    """
    print("\n" + "-" * 52)
    print("The loopback echo passes but no servo answers. That rules out the")
    print("Pi, the UART, the direction pin, the buffer and the baud rate --")
    print("the fault is downstream of the buffer output. In likelihood order:")
    print()
    print("  1. SERVO POWER. Measure V_SERVO at a servo connector (J2-J5")
    print("     pin 2) to GND -- expect battery voltage, ~7.4V. If it reads")
    print("     0V, check the battery connection and the F1 fuse.")
    print("     NOTE: a good echo does NOT prove servo power. The buffer's")
    print("     5V comes from a node shared with the Pi's own 5V rail, so a")
    print("     disconnected battery looks exactly like this.")
    print()
    print("  2. RISE TIME ON DATA_LINE -- the confirmed failure on")
    print("     this board (diagnosed 2026-08, after the 4.7k/8.2k +")
    print("     2.2k rework). Levels are FINE now; edges are not.")
    print("     Measured, not assumed:")
    print("       - line idles 4.3V, 2.7V at the Pi -- comfortably over")
    print("         the RP1's 2.31V VIH. The model says 4.27V from the")
    print("         pull-up and divider ALONE, so the servos' own")
    print("         pull-ups contribute nothing (the old note claiming")
    print("         ~0.5k to 3V was wrong).")
    print("       - the Pi's baud is +0.04% -- not a clock problem.")
    print("       - test_rx_bytes gets 30 bytes of GARBAGE from a real")
    print("         id and SILENCE from a ghost, so replies arrive and")
    print("         are mis-sampled, not missing.")
    print("     Why: the servo pulls DOWN hard but releases UP, so the")
    print("     rising edge charges the bus through the pull-up.")
    print("     2.2k against ~12.9k of divider and ~300pF of bus is a")
    print("     1.9k Thevenin, and reaching VIH takes ~1070ns -- LONGER")
    print("     THAN A 1000ns BIT at 1Mbaud. An isolated high bit can")
    print("     never get there; only runs of them do, which is exactly")
    print("     the pattern in the corruption.")
    print("     Fix: pull-up 2.2k -> ~470R (or tack 560R/680R across")
    print("     the 2.2k). Rise drops to ~190ns, 19% of a bit; the")
    print("     servo then sinks ~11mA and the Pi idles at 3.07V, both")
    print("     fine. Fallback if that is not enough: run the bus at")
    print("     500kbaud, which doubles the bit against the same RC.")
    print("  3. DATA_LINE not reaching the servos at all -- a broken trace")
    print("     between the buffer output (1Y) and J2-J5 pin 3 gives a")
    print("     perfect echo and total silence too.")
    print()
    print("  4. Servo cables not seated in J2-J5.")
    print()
    print("  To split 'replies unreadable' from 'not replying at all', run")
    print("  test_servos_hear_us.py: a broadcast torque pulse needs no read")
    print("  path at all -- stiff legs prove the servos hear us, so the")
    print("  fault is purely on the receive side.")
    print()
    print("  test_rx_bytes.py dumps what the UART actually received,")
    print("  which separates 'too low' (all 0x00) from 'mis-sampled'")
    print("  (garbage) -- a meter cannot. --scan sweeps ids and bauds,")
    print("  but note the servos only speak 1Mbaud, so the lower-baud")
    print("  rows prove nothing unless you reconfigure them first.")
    print("  Or plug the USB adapter back in (--port /dev/ttyUSB0) to")
    print("  confirm the servos themselves are still alive.")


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

    echo_ok = True
    if uart:
        echo_ok = check_echo(args.port, args.gpio, args.chip)
        if not echo_ok:
            print("\nOur own side of the link is broken -- fix that before "
                  "looking at the servos.")
            return 1
    if args.echo_only:
        print("\nStopping after the echo test (--echo-only).")
        return 0

    if args.scan:
        print("\nScanning for anything alive on the bus")
        baud, found = scan_bus(args.port, args.gpio, args.chip,
                               [params.BAUD_RATE, 500_000, 250_000, 115_200,
                                57_600],
                               list(range(0, 254)))
        if found:
            print(f"\n   Found {found} at {baud} baud.")
            return 0
        print("\n   Nothing answered at any id or baud.")
        _explain_silent_bus()
        return 1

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
            _explain_silent_bus()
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
