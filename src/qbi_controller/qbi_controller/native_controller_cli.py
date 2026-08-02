#!/usr/bin/env python3
"""Native QBi controller CLI entry point."""
import argparse
from .native_controller import NativeQBiController


def main(args=None):
    parser = argparse.ArgumentParser(description='Native QBi controller (50Hz, joystick + IMU)')
    parser.add_argument('--no-imu', action='store_true', help='Disable IMU')
    parser.add_argument('--hardware', action='store_true', help='Enable hardware servo output')
    parser.add_argument('--dry-run', action='store_true', help='Run without hardware (default)')

    args = parser.parse_args(args)

    controller = NativeQBiController(
        use_imu=not args.no_imu,
        use_hardware=args.hardware
    )

    controller.run()


if __name__ == '__main__':
    main()
