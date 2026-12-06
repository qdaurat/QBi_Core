#!/usr/bin/env python3
"""Is a servo reply physically present on the bus? Your multimeter decides.

Written for V1's RX-divider fault. On QBi_PHAT V0 the bus is TP5
(SERVO_DATA); read "DATA_LINE" below as TP5 and "resistor rework" as
"the receive path (U9, R24)".

    python3 qbi_dev_tests/test_reply_on_wire.py

For the endgame of bus bring-up: every timing and config lever is set, the
Pi still hears nothing, and the question is binary --

    E1: the servos never reply at all       -> resistor rework won't help
    E2: they reply but the Pi can't read it -> resistor rework is the fix

A reply is invisible to a multimeter one packet at a time, so this makes it
LOUD: it floods READ requests for a 40-byte block, forcing ~460us of reply
per transaction if a reply exists -- about 20% of the time with the line
pulled low half of that. Averaged by a meter, that's a 0.3-0.5V drop on
DATA_LINE. The same flood aimed at a nonexistent ID gets no reply, so:

    V(flood ID 99) - V(flood ID 11)  ==  the reply's energy, on your meter

Put the RED probe on TP5 (V1: DATA_LINE, R1's line-side pad) and
BLACK on GND, then follow the prompts. Each phase holds for 15 seconds.

NOT part of the automated test suite -- floods a real bus.
"""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import lgpio  # noqa: E402
import serial  # noqa: E402

import qbi_robot_parameters as params  # noqa: E402

REAL_ID = 11          # fl_hip_aa -- any known-present servo
GHOST_ID = 99         # nobody
PHASE_SECONDS = 15
ROUNDS = 2

READ_START = 56       # Present_Position block
READ_LENGTH = 40      # forces a ~46-byte, ~460us reply if one exists

# Transaction budget, microseconds: our packet on the wire, then a quiet gap
# long enough for Return_Delay (~500us as configured) plus the full reply,
# so a reply -- if any -- fits cleanly between our transmissions.
TX_MARGIN_US = 80.0
GAP_US = 1100.0


def read_packet(servo_id):
    body = [servo_id, 0x04, 0x02, READ_START, READ_LENGTH]
    return bytes([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF])


def flood(ser, handle, servo_id, seconds):
    packet = read_packet(servo_id)
    wire_us = len(packet) * 10 * 1_000_000.0 / params.BAUD_RATE
    sent = 0
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        ser.reset_input_buffer()
        lgpio.gpio_write(handle, params.BUS_DIRECTION_GPIO, 1)
        ser.write(packet)
        t0 = time.perf_counter()
        while (time.perf_counter() - t0) * 1e6 < wire_us + TX_MARGIN_US:
            pass
        lgpio.gpio_write(handle, params.BUS_DIRECTION_GPIO, 0)
        t0 = time.perf_counter()
        while (time.perf_counter() - t0) * 1e6 < GAP_US:
            pass
        sent += 1
    return sent


def main(argv=None):
    handle = lgpio.gpiochip_open(params.BUS_DIRECTION_CHIP)
    lgpio.gpio_claim_output(handle, params.BUS_DIRECTION_GPIO, 0)
    ser = serial.Serial(params.SERIAL_PORT, params.BAUD_RATE, timeout=0)

    print(__doc__.split("NOT part")[0])
    readings = []
    try:
        input("Probes on TP5 (bus) and GND? Press Enter to start...")
        for round_number in range(1, ROUNDS + 1):
            for servo_id, label in ((REAL_ID, f"ID {REAL_ID} (real servo)"),
                                    (GHOST_ID, f"ID {GHOST_ID} (nobody)")):
                print(f"\n--- round {round_number}: flooding {label} for "
                      f"{PHASE_SECONDS}s. READ THE METER NOW. ---")
                sent = flood(ser, handle, servo_id, PHASE_SECONDS)
                value = input(f"    ({sent} requests sent) meter read [V]: ")
                readings.append((round_number, label, value.strip()))
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        lgpio.gpio_write(handle, params.BUS_DIRECTION_GPIO, 0)
        lgpio.gpio_free(handle, params.BUS_DIRECTION_GPIO)
        lgpio.gpiochip_close(handle)
        ser.close()

    if readings:
        print("\nYour readings:")
        for round_number, label, value in readings:
            print(f"  round {round_number}  {label:22s} {value} V")
        print("""
Interpretation:
  real-servo phases CLEARLY LOWER (>= ~0.15V) than nobody-phases
      -> replies EXIST on the wire. The Pi-side levels are the only
         problem left, and the resistor rework is the right fix.
  identical readings in both phases
      -> the servos are not replying at all, and no RX-side fix will
         change that. The hunt moves to why a servo that executes
         broadcast commands stays mute to addressed ones.""")
    return 0


if __name__ == "__main__":
    sys.exit(main())
