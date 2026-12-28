#!/usr/bin/env python3
"""Check interior and endpoint height disagreement on one export. Exit 2 means review."""
import argparse
import json
from pathlib import Path
import zlib

from route_guard import inspect_height


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="directory containing details.gz and map/places.bin")
    args = parser.parse_args()
    try:
        result = inspect_height(args.run)
    except (ValueError, OSError, EOFError, zlib.error, OverflowError) as exc:
        result = dict(decision="review", reason=str(exc))
    print(json.dumps(result, allow_nan=False, sort_keys=True))
    return 0 if result["decision"] == "no_alert" else 2


if __name__ == "__main__":
    raise SystemExit(main())
