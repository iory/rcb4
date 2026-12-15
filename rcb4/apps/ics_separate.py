#!/usr/bin/env python
"""Give ICS servos that share an ID their own IDs, all still plugged in."""

import argparse
import sys
import time

from rcb4.ics_separate import detect_baudrate
from rcb4.ics_separate import find_adapter
from rcb4.ics_separate import ICS_BAUDRATES
from rcb4.ics_separate import IcsLine
from rcb4.ics_separate import IcsSeparationError
from rcb4.ics_separate import PARK_BAUDRATE
from rcb4.ics_separate import separate_ids_by_parking
from rcb4.ics_separate import separate_ids_by_restart
from rcb4.ics_separate import WORK_BAUDRATE


def parse_args(argv=None):
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser(
        description=" ".join([
            "Give every ICS servo on a Dual USB Adapter its own ID without",
            "unplugging any. Servos that share an ID are restarted and split up",
            "by the order in which they wake up; only IDs are written, and servos that have",
            f"their own ID are left alone. With --park, servos at {WORK_BAUDRATE} bps",
            f"are separated by ID writes instead and end up at {PARK_BAUDRATE} bps.",
        ]))
    parser.add_argument(
        "--port", default=None,
        help="serial device of the adapter (default: the first Dual USB Adapter)")
    parser.add_argument(
        "--baudrate", type=int, default=None, choices=ICS_BAUDRATES,
        help="baud rate of the servos (default: the one they answer at)")
    parser.add_argument(
        "--count", type=int, default=None,
        help="number of servos on the line; the result is checked against it")
    parser.add_argument(
        "--max-rounds", type=int, default=None,
        help="restart cycles (ID writes with --park) before giving up")
    parser.add_argument(
        "--park", action="store_true",
        help=f"separate servos at {WORK_BAUDRATE} bps by moving them to {PARK_BAUDRATE} bps")
    parser.add_argument(
        "-y", "--yes", action="store_true",
        help="do not ask before writing to the servos")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if not args.yes:
        answer = input(" ".join([
            "This restarts ICS servos that share an ID and gives them new IDs.",
            "If the line gets disturbed on the way, the servo power has to be",
            "switched off and on. Continue? [y/N] ",
        ]))
        if answer.strip().lower() not in ("y", "yes"):
            print("Nothing was changed.")
            return 1
    try:
        device = args.port if args.port is not None else find_adapter()
        line = IcsLine(device, args.baudrate if args.baudrate else ICS_BAUDRATES[0])
    except (IcsSeparationError, OSError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    start = time.monotonic()
    try:
        if args.baudrate is None:
            detect_baudrate(line)
        method = separate_ids_by_restart
        if args.park:
            if line.baudrate != WORK_BAUDRATE:
                raise IcsSeparationError(
                    f"--park needs servos at {WORK_BAUDRATE} bps; these answer at {line.baudrate}")
            method = separate_ids_by_parking
        options = {"count": args.count, "report": print}
        if args.max_rounds is not None:
            options["max_rounds"] = args.max_rounds
        ids = method(line, **options)
    except IcsSeparationError as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    finally:
        line.close()
    print(" ".join([
        f"{len(ids)} servos now have their own IDs:",
        f"{', '.join(str(i) for i in ids)} ({time.monotonic() - start:.1f} s)",
    ]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
