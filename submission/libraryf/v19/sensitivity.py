"""Use the unchanged v1.7 bin-origin audit on complete, uniform and PR #6 maps."""
import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from v17.wall_bins import audit


def bins(path):
    # The historical audit expects a map/global.pcd. Link inside a fresh
    # temporary directory to keep the original data files read-only.
    with TemporaryDirectory() as folder:
        root = Path(folder)
        (root / "map").mkdir()
        (root / "map/global.pcd").symlink_to(path.resolve(strict=True))
        return dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(), walls=audit(root))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mapping", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--pr6", type=Path, help="PR #6 map/global.pcd for an optional paired comparison")
    args = parser.parse_args()
    results = {key: bins(args.mapping / (key + ".pcd")) for key in ("dense", "uniform")}
    if args.pr6:
        results["pr6"] = bins(args.pr6)
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False) + "\n", encoding="utf-8")
