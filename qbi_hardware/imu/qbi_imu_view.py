#!/usr/bin/env python3
"""Print live IMU data at a chosen rate.

    python3 -m qbi_hardware.imu.qbi_imu_view                 # 50Hz, matching the gait loop
    python3 -m qbi_hardware.imu.qbi_imu_view --rate 10
    python3 -m qbi_hardware.imu.qbi_imu_view --format csv --out imu_log.csv
    python3 -m qbi_hardware.imu.qbi_imu_view --raw           # accel + gyro too

Ctrl+C to stop.
"""

import argparse
import csv
import signal
import sys
import time

from .bno085 import BNO085, DEFAULT_ADDRESS

CSV_FIELDS = ["timestamp", "roll", "pitch", "yaw",
              "accel_x", "accel_y", "accel_z",
              "gyro_x", "gyro_y", "gyro_z",
              "quat_i", "quat_j", "quat_k", "quat_r"]


def build_parser():
    p = argparse.ArgumentParser(
        description="Stream BNO085 IMU data at a fixed rate.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--rate", type=float, default=50.0, metavar="HZ",
                   help="output rate in Hz (default 50, matching the gait loop)")
    p.add_argument("--address", type=lambda s: int(s, 0), default=DEFAULT_ADDRESS,
                   help="I2C address (default 0x4b)")
    p.add_argument("--format", choices=("pretty", "csv"), default="pretty")
    p.add_argument("--out", metavar="FILE",
                   help="write CSV to a file instead of stdout (implies --format csv)")
    p.add_argument("--raw", action="store_true",
                   help="also show accelerometer and gyroscope")
    p.add_argument("--duration", type=float, default=None, metavar="SEC",
                   help="stop after this many seconds")
    p.add_argument("--zero-yaw", action="store_true",
                   help="treat the starting heading as yaw = 0")
    p.add_argument("--level", action="store_true",
                   help="record the CURRENT attitude as level and save it. "
                        "Run once with the robot standing flat -- roll and "
                        "pitch are the sensor's, not the robot's, until you do.")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.out:
        args.format = "csv"

    imu = BNO085(address=args.address, rate_hz=max(args.rate, 50.0))
    if not imu.available:
        print("\nNo IMU found. Check that:")
        print("  - the BNO085 is wired to the Pi's SDA/SCL pins")
        print("  - `i2cdetect -y 1` lists 4a or 4b")
        print("  - adafruit-circuitpython-bno08x is installed")
        return 1

    imu.start()
    # The sensor needs a moment before the fusion report is meaningful.
    time.sleep(0.2)

    if args.level:
        return _calibrate_level(imu)

    if args.zero_yaw:
        imu.zero_yaw()
        print("yaw zeroed at current heading")

    if not imu.calibrated:
        print("NOTE: no level reference saved. Roll/pitch are the sensor "
              "board's attitude, not the robot's.\n"
              "      Stand the robot flat and run:  "
              "python3 -m qbi_hardware.imu.qbi_imu_view --level\n")

    stop = {"now": False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("now", True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__("now", True))

    handle = open(args.out, "w", newline="") if args.out else None
    writer = None
    if args.format == "csv":
        writer = csv.DictWriter(handle or sys.stdout, fieldnames=CSV_FIELDS)
        writer.writeheader()
    else:
        print(f"\nBNO085 @ {hex(imu.address)} -- streaming at {args.rate:g}Hz. "
              "Ctrl+C to stop.\n")

    period = 1.0 / args.rate
    started = time.monotonic()
    next_tick = started
    count = 0

    try:
        while not stop["now"]:
            if args.duration is not None and time.monotonic() - started >= args.duration:
                break

            sample = imu.sample()
            if writer:
                writer.writerow({k: round(v, 6) for k, v in sample.as_dict().items()
                                 if k in CSV_FIELDS})
                if handle is None:
                    sys.stdout.flush()
            else:
                _print_pretty(sample, args.raw, count)

            count += 1
            next_tick += period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.monotonic()
    finally:
        imu.stop()
        if handle:
            handle.close()
            print(f"\nwrote {count} samples to {args.out}")
        else:
            print()
        stats = imu.stats
        print(f"IMU: {stats['samples']} reads, {stats['errors']} errors")

    return 0


def _calibrate_level(imu):
    """Capture the current attitude as the robot's level reference."""
    print("\nRecording level reference.")
    print("The robot must be standing FLAT on a level surface right now.\n")

    before = imu.read_raw()
    print(f"  raw sensor attitude: roll {before[0]:+.2f}  pitch {before[1]:+.2f}")

    offsets = imu.zero_attitude()
    if offsets is None:
        print("  failed to read the sensor")
        imu.stop()
        return 1

    payload = imu.save_mounting()
    imu.stop()

    print(f"  saved offsets:       roll {offsets[0]:+.2f}  pitch {offsets[1]:+.2f}")
    print(f"  written to {imu.CALIBRATION_PATH if hasattr(imu, 'CALIBRATION_PATH') else 'qbi_hardware/imu/imu_mounting.json'}")
    print(f"  at {payload['calibrated_at']}")
    print("\nThe robot now reads ~0 tilt when level, so fall detection works.")
    return 0


def _print_pretty(sample, show_raw, count):
    # Reprint the header every 20 rows so it stays visible while scrolling.
    if count % 20 == 0:
        header = f"{'roll':>9} {'pitch':>9} {'yaw':>9}"
        if show_raw:
            header += (f"  | {'ax':>7} {'ay':>7} {'az':>7}"
                       f"  | {'gx':>7} {'gy':>7} {'gz':>7}")
        print(header)
        print("-" * len(header))

    line = f"{sample.roll:9.2f} {sample.pitch:9.2f} {sample.yaw:9.2f}"
    if show_raw:
        ax, ay, az = sample.accel
        gx, gy, gz = sample.gyro
        line += (f"  | {ax:7.2f} {ay:7.2f} {az:7.2f}"
                 f"  | {gx:7.3f} {gy:7.3f} {gz:7.3f}")
    print(line)


if __name__ == "__main__":
    sys.exit(main())
