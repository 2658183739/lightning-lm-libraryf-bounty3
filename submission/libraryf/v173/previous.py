"""Recreate v1.72.0-rc1 build inputs with no prebuilt binaries and no changes in place."""
import argparse
from hashlib import sha256
from pathlib import Path


def copy_verified(current, checksums, output):
    if not (current / "package.xml").is_file():
        raise ValueError("The current directory must be the candidate repository root.")
    rows = {}
    for line in (checksums / "runtime.sha256").read_text().splitlines():
        expected, filename = line.split("  ./", 1)
        relative = Path(filename)
        if relative.is_absolute() or ".." in relative.parts or relative in rows:
            raise ValueError("Bad manifest entry " + filename)
        saved = checksums / (filename + ".txt")
        source = saved if saved.exists() else current / relative
        if source.is_symlink() or source.resolve() != source.absolute() or not source.is_file():
            raise ValueError("Expected a regular, non-symlink source " + str(source))
        if sha256(source.read_bytes()).hexdigest() != expected:
            raise ValueError("Input differs from v1.72.0-rc1: " + filename)
        rows[relative] = (source, expected)
    if len(rows) != 291:
        raise ValueError("Incomplete baseline manifest")
    if output.absolute() != output.resolve() or output.is_symlink():
        raise ValueError("Use a new directory without symlinks")
    output.mkdir(parents=True, exist_ok=False)
    for relative, (source, expected) in rows.items():
        dest = output / relative
        dest.parent.mkdir(parents=True, exist_ok=True)
        with dest.open("xb") as out:
            out.write(source.read_bytes())
        dest.chmod(source.stat().st_mode & 0o777)
        if sha256(dest.read_bytes()).hexdigest() != expected:
            raise ValueError("Copy verification failed for " + str(relative))
    print(len(rows), "verified files for v1.72.0-rc1 in", output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('new_directory', type=Path)
    args = parser.parse_args()
    copy_verified(Path.cwd(), Path(__file__).resolve().parent / "previous", args.new_directory)
