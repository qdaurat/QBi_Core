#!/usr/bin/env python3
"""Hold the bus direction pin (GPIO4) at a fixed level for multimeter work.

    python3 qbi_hardware/dev_test_scripts/hold_gpio4.py high
    python3 qbi_hardware/dev_test_scripts/hold_gpio4.py low

Holds until Ctrl+C. The process must stay alive for the level to hold: the
moment the pin is released, GPIO4 reverts to its internal default pull-up,
which reads as HIGH and re-enables the buffer -- so a naive "set and exit"
script can only ever measure the high state.

What to expect on DATA_LINE:
    high -> buffer ENABLED, actively driven by the idle UART TX: ~4.85V.
    low  -> buffer high-Z, the PASSIVE network shows itself. This is the
            level a servo reply lives or dies by. ~2.3V on the original
            1k/2k divider (broken); ~4.4V after the 4.7k/8.2k + 2.2k
            pull-up rework (healthy).
"""

import sys
import time

import lgpio

from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))
from qbi_hardware import qbi_robot_parameters as params  # noqa: E402


def main(argv=None):
    args = argv if argv is not None else sys.argv[1:]
    if len(args) != 1 or args[0].lower() not in ("high", "low", "1", "0"):
        print(__doc__)
        return 2
    level = 1 if args[0].lower() in ("high", "1") else 0

    handle = lgpio.gpiochip_open(params.BUS_DIRECTION_CHIP)
    lgpio.gpio_claim_output(handle, params.BUS_DIRECTION_GPIO, level)
    print(f"GPIO{params.BUS_DIRECTION_GPIO} held {'HIGH' if level else 'LOW'} "
          f"-- buffer {'ENABLED (driving)' if level else 'high-Z (passive)'}. "
          f"Measure DATA_LINE now. Ctrl+C to release.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nreleasing (pin reverts to its default pull-up = high)")
    finally:
        lgpio.gpio_free(handle, params.BUS_DIRECTION_GPIO)
        lgpio.gpiochip_close(handle)
    return 0


if __name__ == "__main__":
    sys.exit(main())
