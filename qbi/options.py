"""Command-line options shared by every program that can move the robot."""

import argparse


def add_dry_run(p, what="the servos"):
    """The robot moves by default; `--dry-run` runs everything except `what`.

    Sets `args.hardware`. `--hardware` is still accepted (and does nothing
    new), so older commands and the installed service keep working.
    """
    p.add_argument("--dry-run", dest="hardware", action="store_false",
                   help=f"don't drive {what}: everything else runs "
                        f"(default: the robot moves)")
    p.add_argument("--hardware", dest="hardware", action="store_true",
                   help=argparse.SUPPRESS)
    p.set_defaults(hardware=True)
