#!/usr/bin/env python3
"""Hold the bus direction pin (BUS_DIR) at a fixed level for multimeter work.

    python3 qbi_dev_tests/hold_bus_dir.py high
    python3 qbi_dev_tests/hold_bus_dir.py low

The pin is params.BUS_DIRECTION_GPIO: GPIO17 (J1 pin 11) on QBi_PHAT V0. It
was GPIO4 on V1, which is where this script's old name came from.

Holds until Ctrl+C. The process must stay alive for the level to hold: the
moment the pin is released, R22 (100k) pulls BUS_DIR low again and U8 lets
go of the bus.

What to expect on TP5 (SERVO_DATA), black probe on TP4:
    high -> U8 ENABLED, driven by the idle UART TX (high): ~5.1 V.
    low  -> U8 high-Z, only R25's 10k pull-up to 5 V: ~5.1 V too, but
            now a servo can pull it down. The bring-up guide's E4 (TX low
            with BUS_DIR high -> TP5 < 0.1 V) is the test that tells the
            two apart.
"""

import sys
import time

import lgpio

from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import qbi_robot_parameters as params  # noqa: E402


def main(argv=None):
    args = argv if argv is not None else sys.argv[1:]
    if len(args) != 1 or args[0].lower() not in ("high", "low", "1", "0"):
        print(__doc__)
        return 2
    level = 1 if args[0].lower() in ("high", "1") else 0

    handle = lgpio.gpiochip_open(params.BUS_DIRECTION_CHIP)
    lgpio.gpio_claim_output(handle, params.BUS_DIRECTION_GPIO, level)
    print(f"GPIO{params.BUS_DIRECTION_GPIO} held {'HIGH' if level else 'LOW'} "
          f"-- U8 {'ENABLED (driving)' if level else 'high-Z (passive)'}. "
          f"Measure TP5 now. Ctrl+C to release.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nreleasing (R22 pulls BUS_DIR low: bus released)")
    finally:
        lgpio.gpio_free(handle, params.BUS_DIRECTION_GPIO)
        lgpio.gpiochip_close(handle)
    return 0


if __name__ == "__main__":
    sys.exit(main())
