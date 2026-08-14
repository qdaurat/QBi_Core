#!/usr/bin/env python3
"""Prove whether the servos can HEAR us -- without needing to read replies.

    python3 qbi_hardware/dev_test_scripts/test_servos_hear_us.py

For when the loopback echo passes but no servo answers a ping, and the Pi's
RX level is marginal: that symptom can't distinguish "servos reply but the
Pi can't decode it" from "servos never heard the ping." This script splits
those cleanly.

It sends a BROADCAST torque-enable. Servos never reply to broadcast (that's
the protocol rule -- 12 simultaneous replies would collide), so the broken
read path is irrelevant. But every servo that HEARS the command acts on it:
its motor locks at the current position.

You be the sensor:

  - Torque OFF (before/after): a leg joint turns freely by hand.
  - Torque ON: the joint firmly resists you and springs back.

If the legs stiffen during the ON window, the servos hear and understand our
5V transmissions perfectly -- the entire TX path is proven, and the only
remaining fault is the Pi-side read threshold. If they stay limp, they never
heard us, and the problem is upstream of any receive-level question.

The robot does NOT move during this test -- torque-enable holds the current
pose. Still: keep fingers out of joint pinch points and push on the leg
segments, not between them.

NOT part of the automated test suite -- energises real servos.
"""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from qbi_hardware.Feetech import FeetechQBi, BROADCAST_ID  # noqa: E402
from qbi_hardware import qbi_robot_parameters as params  # noqa: E402

HOLD_SECONDS = 8


def main(argv=None):
    bus = FeetechQBi(port=params.SERIAL_PORT, baud=params.BAUD_RATE,
                     servo_ids=params.SERVO_IDS)
    try:
        bus.open()
    except Exception as exc:
        print(f"Could not open the bus: {exc}")
        return 1

    try:
        print(__doc__.split("You be the sensor:")[0])
        print("Step 1: torque is OFF. Gently move a knee or hip by hand --")
        print("        it should turn freely. ")
        input("        Press Enter when ready for the ON window...")

        print(f"\nStep 2: broadcasting TORQUE ON -- you have {HOLD_SECONDS}s.")
        print("        Try to move the same joint NOW. Does it resist?")
        bus.write_reg(BROADCAST_ID, "Torque_Enable", 1)
        for remaining in range(HOLD_SECONDS, 0, -1):
            print(f"        ... {remaining}", end="\r", flush=True)
            time.sleep(1)

        bus.write_reg(BROADCAST_ID, "Torque_Enable", 0)
        # Belt and braces: also address every servo individually, in case
        # broadcast itself is somehow the problem.
        for servo_id in params.SERVO_IDS:
            bus.sync_write_torque(servo_id, False)
        print("\n\nStep 3: torque commanded OFF -- the joint should be free "
              "again.")

        print("\nWhat you felt tells us everything:")
        print("  STIFF during the window -> servos hear us. TX path fully")
        print("      proven; the only fault left is the Pi-side read level.")
        print("  LIMP the whole time     -> servos never heard the command;")
        print("      the fault is in the TX direction after all.")
        return 0
    except KeyboardInterrupt:
        print("\ninterrupted -- disabling torque")
        return 1
    finally:
        try:
            bus.write_reg(BROADCAST_ID, "Torque_Enable", 0)
            for servo_id in params.SERVO_IDS:
                bus.sync_write_torque(servo_id, False)
        except Exception:
            pass
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
