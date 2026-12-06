#!/usr/bin/env python3
"""What does the Pi's UART actually RECEIVE when a servo replies?

    python3 qbi_dev_tests/test_rx_bytes.py

For the stage of bring-up after test_reply_on_wire has proved a reply is
physically on the wire and the Pi still decodes nothing. A multimeter reads a
DC AVERAGE; it cannot tell you what the reply's HIGH bits do, and that is the
only question left. The UART can, because what it hands back is a direct
readout of where the line sat relative to the input threshold.

Every byte received is dumped raw -- no PortHandler, so nothing swallows the
echo, and no protocol layer to turn "garbage" into "None". Then it is
classified, and the classification is the whole point:

    nothing after our echo   The line never produced a start bit. It is not
                             getting low enough to frame, or not returning
                             high enough to frame against.

    a burst of 0x00          THE SIGNATURE OF A REPLY THAT IS TOO LOW. The
                             servo is driving the line, but its HIGH bits sit
                             under the Pi's VIH, so the UART sees one long
                             low and frames it as zeros. This is the failure
                             V1's resistor rework was meant to cure, and it is
                             distinguishable from silence ONLY here.

    mixed non-zero garbage   Levels are marginal or the edges are too slow --
                             some bits cross, some do not. Suspect slew rate.

    0xFF 0xFF ...            The receive path works. The fault is above the
                             wire, in framing, timing or the protocol layer.

A GHOST id is flooded as the control. Zeros that appear for the ghost too are
not the reply -- they are the idle line or a stuck input, and would otherwise
be misread as a servo answering badly.

NOT part of the automated suite -- needs a real bus.
"""

import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import lgpio  # noqa: E402
import serial  # noqa: E402

import qbi_robot_parameters as params  # noqa: E402
from qbi_hardware.feetech.port_handler import PortHandler, _busy_wait_us  # noqa: E402

REAL_ID = 11          # fl_hip_aa -- any known-present servo
GHOST_ID = 99         # nobody

READ_START = 56       # Present_Position block

# Bytes to ask for. 15 matches ServoDriver.read_state() (addr 56..70), so
# this probe exercises the same request the robot actually makes.
#
# It was 40, which was a BUG in this tool: 56+40 = 96 and the STS3215's
# control table ends around address 80, so the servo correctly returned a
# truncated 30-byte reply and every check here -- which demanded 46 -- called
# it garbage. The observed mean reply of 30.6 bytes is exactly 6 + (80-56).
# Measure what the robot asks for, not more.
READ_LENGTH = 15

# The driver's own value, so this tool times the turnaround exactly as the
# robot does. Deliberately NOT tcdrain: on
# the Pi 5's PL011 that returns ~3ms after a 60us packet, which holds the
# buffer on through the entire reply window and crushes the answer.
RELEASE_MARGIN_US = PortHandler.TIMED_RELEASE_MARGIN_US

# How long to keep listening after releasing the bus. Return_Delay is ~500us
# and a 46-byte reply is ~460us, so 5ms is generous.
LISTEN_S = 0.005


def _burst_seconds(ser, handle, gpio, count, settle_s=0.5):
    """Wall time to push `count` bytes out and hear all of them back.

    The echo is drained by a BACKGROUND THREAD, which is not a nicety. A
    write this size blocks until the UART has drained it -- ~200ms for 20000
    bytes -- and Python cannot read during that. The kernel's RX buffer is
    only about 4096 bytes, so every byte past that is silently dropped and
    the burst can never complete. Reading concurrently is what makes a burst
    longer than the buffer measurable at all.

    Returns None if the echo does not come back whole and correct.
    """
    payload = bytes([0x55]) * count
    received = bytearray()
    stop = threading.Event()

    def drain():
        while len(received) < count and not stop.is_set():
            chunk = ser.read(count - len(received))
            if chunk:
                received.extend(chunk)

    saved_timeout = ser.timeout
    ser.timeout = 0.2            # the port is opened non-blocking; reads here
    ser.reset_input_buffer()     # must actually wait for bytes
    lgpio.gpio_write(handle, gpio, 1)
    try:
        reader = threading.Thread(target=drain, daemon=True)
        started = time.perf_counter()
        reader.start()
        ser.write(payload)
        reader.join(timeout=count * 10.0 / 1000.0 + settle_s)
        finished = time.perf_counter()
    finally:
        stop.set()
        lgpio.gpio_write(handle, gpio, 0)
        ser.timeout = saved_timeout

    if len(received) != count or any(b != 0x55 for b in received):
        return None
    return finished - started


def measure_baud(ser, handle, gpio, nominal, small=5000, large=20000):
    """The Pi's TRUE bit rate, measured through its own loopback echo.

    Worth doing before blaming anything physical, because it explains the one
    asymmetry nothing else does: our echo decodes perfectly and the servo's
    reply does not, over the same wire. TX and RX share the UART clock, so a
    clock error cancels completely in a loopback and does not cancel against
    a servo transmitting at its own true rate.

    TWO bursts, and the DIFFERENCE is what is used -- this is the method, not
    an optimisation. Timing one burst carries a fixed latency (scheduling,
    the first byte, the final read) that biases the answer low. Two sizes
    cancel it exactly:

        span(n) = n*10/baud + L   ->   baud = (n2-n1)*10 / (span2-span1)

    0x55 is the payload: alternating bits, and it can never look like a
    packet header (0xFF 0xFF), so the servos ignore it.
    """
    first = _burst_seconds(ser, handle, gpio, small)
    second = _burst_seconds(ser, handle, gpio, large)
    if first is None or second is None:
        return None
    delta = second - first
    if delta <= 0:
        return None
    return (large - small) * 10 / delta


def read_packet(servo_id, data_len=READ_LENGTH):
    body = [servo_id, 0x04, 0x02, READ_START, data_len]
    return bytes([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF])


def one_transaction(ser, handle, gpio, servo_id, baud, data_len=READ_LENGTH):
    """Send one read request, then return every raw byte that comes back."""
    packet = read_packet(servo_id, data_len)
    ser.reset_input_buffer()

    lgpio.gpio_write(handle, gpio, 1)
    ser.write(packet)
    _busy_wait_us(len(packet) * 10 * 1_000_000.0 / baud + RELEASE_MARGIN_US)
    lgpio.gpio_write(handle, gpio, 0)

    deadline = time.monotonic() + LISTEN_S
    received = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(64)
        if chunk:
            received.extend(chunk)
    return packet, bytes(received)


def classify(echo_len, received, data_len=READ_LENGTH):
    """Turn a raw byte dump into the one sentence that matters."""
    after = received[echo_len:]
    if not after:
        return "SILENT", "nothing after our echo -- no start bit was ever framed"
    if all(b == 0x00 for b in after):
        return ("ALL ZEROS",
                f"{len(after)} bytes, every one 0x00 -- the line is being held "
                f"LOW for the whole reply. That is a reply whose HIGH bits sit "
                f"under the Pi's VIH")
    if after[:2] == b"\xff\xff":
        return "VALID HEADER", "0xFF 0xFF -- the receive path works"
    zeros = sum(1 for b in after if b == 0x00)
    return ("GARBAGE",
            f"{len(after)} bytes, {zeros} of them 0x00 -- levels marginal or "
            f"edges too slow, some bits crossing and some not")


def valid_reply(after, servo_id, data_len=READ_LENGTH):
    """Is `after` a complete, correctly-checksummed reply from `servo_id`?

    The FeeTech status packet is FF FF <id> <len> <err> <data...> <cksum>,
    where len counts everything after itself and the checksum is the inverted
    sum from <id> onward. Checking the checksum and not just the header is
    what makes this a RELIABILITY measure rather than a "looks about right"
    one -- a marginal bus produces plenty of packets with a good header and a
    corrupted middle.
    """
    want = 6 + data_len
    if len(after) < want:
        return False
    if after[0] != 0xFF or after[1] != 0xFF or after[2] != servo_id:
        return False
    if after[3] != data_len + 2:
        return False
    body = after[2:2 + data_len + 3]          # id, len, err, data
    return after[5 + data_len] == (~sum(body)) & 0xFF


def grade(after, servo_id, data_len=READ_LENGTH):
    """Score one reply on a LADDER, not pass/fail.

    A valid/invalid counter cannot tell "no improvement" from "improved but
    still short of a correct packet", and during bring-up that is exactly the
    distinction that matters -- a hardware change can halve the error rate
    and still read 0%. Each rung is strictly harder than the last:

        any      something came back at all
        length   the right NUMBER of bytes (46 for a 40-byte read)
        header   0xFF 0xFF present somewhere
        id       header followed by the servo we asked
        cksum    the whole packet verifies -- the only rung that counts

    Movement anywhere on the ladder is signal.
    """
    want = 6 + data_len
    rungs = {"any": bool(after), "length": len(after) >= want,
             "header": False, "id": False, "cksum": False}
    for i in range(max(0, len(after) - 1)):
        if after[i] == 0xFF and after[i + 1] == 0xFF:
            rungs["header"] = True
            if i + 2 < len(after) and after[i + 2] == servo_id:
                rungs["id"] = True
                if valid_reply(after[i:], servo_id, data_len):
                    rungs["cksum"] = True
                    break
    return rungs


def reliability(ser, handle, gpio, servo_id, baud, rounds,
                data_len=READ_LENGTH):
    """Run `rounds` transactions and score every one on the ladder.

    THE number to take before and after a hardware change. Rise time is what
    is physically wrong, but measuring it needs an oscilloscope and it is not
    what you actually care about -- this is. It also works in the regime
    where nothing pings at all, which is exactly when test_uart_bus's own
    reliability check never gets to run.
    """
    tally = {k: 0 for k in ("any", "length", "header", "id", "cksum")}
    sizes = []
    for _ in range(rounds):
        packet, received = one_transaction(ser, handle, gpio, servo_id, baud,
                                          data_len)
        after = received[len(packet):]
        sizes.append(len(after))
        for key, hit in grade(after, servo_id, data_len).items():
            tally[key] += bool(hit)
        time.sleep(0.002)
    return tally, sizes


def show(label, packet, received, data_len=READ_LENGTH):
    echo = received[:len(packet)]
    after = received[len(packet):]
    intact = echo == packet
    print(f"  {label}")
    print(f"    echo  {echo.hex(' ') or '(none)'}"
          f"   {'intact' if intact else 'CORRUPT/SHORT -- expected ' + packet.hex(' ')}")
    print(f"    after {after.hex(' ') if after else '(nothing)'}")
    verdict, why = classify(len(packet), received, data_len)
    print(f"    -> {verdict}: {why}")
    return verdict


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--baud", type=int, default=params.BAUD_RATE)
    p.add_argument("--gpio", type=int, default=params.BUS_DIRECTION_GPIO)
    p.add_argument("--chip", type=int, default=params.BUS_DIRECTION_CHIP)
    p.add_argument("--id", type=int, default=REAL_ID, metavar="N",
                   help=f"a servo that is really there (default {REAL_ID})")
    p.add_argument("--rounds", type=int, default=4)
    p.add_argument("--length", type=int, default=READ_LENGTH, metavar="N",
                   help=f"bytes to read from address {READ_START} (default "
                        f"{READ_LENGTH}, matching ServoDriver.read_state). "
                        f"{READ_START}+N must stay inside the control table, "
                        f"which ends near address 80 -- ask for more and the "
                        f"servo truncates the reply, which is not a bus fault")
    p.add_argument("--reliability", type=int, default=0, metavar="N",
                   help="run N transactions and report the percentage that "
                        "come back with a valid header AND checksum. This is "
                        "the before/after number for a hardware change")
    p.add_argument("--measure-baud", action="store_true",
                   help="measure the Pi's true bit rate through its own echo "
                        "and stop. A clock error cancels in a loopback but "
                        "not against a servo, which is exactly the asymmetry "
                        "to rule out first")
    args = p.parse_args(argv)

    print(__doc__.split("NOT part")[0])
    print(f"port {args.port} @ {args.baud} baud, OE on GPIO{args.gpio}\n")

    handle = lgpio.gpiochip_open(args.chip)
    lgpio.gpio_claim_output(handle, args.gpio, 0)
    ser = serial.Serial(args.port, args.baud, timeout=0)

    verdicts = {}
    try:
        if args.reliability:
            tally, sizes = reliability(ser, handle, args.gpio, args.id,
                                       args.baud, args.reliability, args.length)
            n = args.reliability
            want = 6 + args.length
            print(f"  {n} transactions to servo {args.id} at {args.baud} baud")
            print(f"  reply should be {want} bytes; got a mean of "
                  f"{sum(sizes)/len(sizes):.1f} "
                  f"(min {min(sizes)}, max {max(sizes)})\n")
            labels = {"any": "got any bytes", "length": "right byte count",
                      "header": "found FF FF", "id": "header + correct id",
                      "cksum": "CHECKSUM VALID"}
            for key in ("any", "length", "header", "id", "cksum"):
                hit = tally[key]
                print(f"    {labels[key]:<22} {hit:5d}  {hit/n*100:5.1f}%")
            print()
            if tally["cksum"] == n:
                print("  Clean. Run the full test_uart_bus.")
            elif tally["cksum"]:
                print("  Intermittent -- the signature of a marginal EDGE, not")
                print("  a marginal level: survival depends on the bit pattern.")
            elif tally["header"]:
                print("  Bytes arrive and a header is forming, but nothing")
                print("  verifies. Compare these rungs against the run before")
                print("  your hardware change -- movement here is real progress")
                print("  even while CHECKSUM VALID stays at 0%.")
            elif tally["any"]:
                print("  Bytes arrive but never resemble a packet.")
            else:
                print("  Nothing at all. Check the servos still answer over")
                print("  USB (--port /dev/ttyUSB0) before touching the PHAT.")
            return 0

        if args.measure_baud:
            actual = measure_baud(ser, handle, args.gpio, args.baud)
            if actual is None:
                print("  could not measure -- the echo did not come back "
                      "intact. Fix the loopback first.")
                return 1
            error = (actual - args.baud) / args.baud * 100.0
            # A PL011 cannot be off by more than a few percent. Anything
            # wilder means the MEASUREMENT broke, not the clock, and saying
            # so is far better than confidently diagnosing a fault that is
            # not there -- which this script has already done once.
            if not 0.5 <= actual / args.baud <= 2.0:
                print(f"  measured {actual:,.0f} baud against a nominal "
                      f"{args.baud:,} -- that is not physically possible.")
                print("  The MEASUREMENT is broken, not the clock. Ignore it.")
                return 1
            print(f"  nominal {args.baud} baud")
            print(f"  actual  {actual:.0f} baud  ({error:+.2f}%)")
            print()
            if abs(error) < 1.0:
                print("  The Pi's clock is fine. A UART tolerates a few "
                      "percent, so this\n  is NOT why the replies are "
                      "corrupt -- suspect edge slew instead.")
            elif abs(error) < 3.0:
                print("  Marginal. A UART tolerates ~5% total and the servo\n"
                      "  contributes its own error, so this could be eating\n"
                      "  most of the budget.")
            else:
                print("  THIS IS THE FAULT. The servo cannot be sampled at\n"
                      "  this error, and a loopback hid it because TX and RX\n"
                      "  drift together.")
            return 0

        for round_number in range(1, args.rounds + 1):
            print(f"--- round {round_number} ---")
            for servo_id, label in ((args.id, f"ID {args.id} (real servo)"),
                                    (GHOST_ID, f"ID {GHOST_ID} (nobody)")):
                packet, received = one_transaction(
                    ser, handle, args.gpio, servo_id, args.baud, args.length)
                verdict = show(label, packet, received, args.length)
                verdicts.setdefault(label, []).append(verdict)
            print()
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        lgpio.gpio_write(handle, args.gpio, 0)
        lgpio.gpio_free(handle, args.gpio)
        lgpio.gpiochip_close(handle)
        ser.close()

    print("Summary")
    for label, seen in verdicts.items():
        print(f"  {label:24s} {', '.join(seen)}")

    real = set(verdicts.get(f"ID {args.id} (real servo)", []))
    ghost = set(verdicts.get(f"ID {GHOST_ID} (nobody)", []))
    print()
    if real == {"SILENT"} and ghost == {"SILENT"}:
        print("  Both silent. The reply is not reaching the UART at all --")
        print("  check that the reply's LOW is deep enough to frame a start")
        print(f"  bit, and that BUS_DIR really is released (GPIO"
              f"{params.BUS_DIRECTION_GPIO} low; U8 then high-Z).")
    elif real == ghost:
        print("  Real and ghost look IDENTICAL, so whatever came back is not")
        print("  a servo reply -- it is the idle line or a stuck input.")
    elif "ALL ZEROS" in real:
        print("  Zeros for the real id and not the ghost: the servo IS")
        print("  replying and the Pi is seeing it as one long LOW. The")
        print("  reply's high level is under VIH. More pull-up, or buffer")
        print("  the line into the Pi instead of dividing it.")
    elif "VALID HEADER" in real:
        print("  The wire is fine. Look above the transport: framing,")
        print("  Return_Delay, or the echo drain eating the reply.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
