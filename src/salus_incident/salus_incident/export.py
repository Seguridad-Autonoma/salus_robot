"""Copy sealed incident segments without opening SQLite or touching the active bag."""
import argparse
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory


def export_closed(root, output, start_ns, end_ns):
    root, output = Path(root).resolve(), Path(output).resolve()
    if end_ns < start_ns or output.is_relative_to(root):
        raise ValueError("Expected an ordered interval and an output outside the recorder")
    ring = root / "ring"
    if not ring.is_dir() or ring.is_symlink():
        raise ValueError("Missing ring directory")
    output.mkdir(mode=0o700, parents=True)
    count = 0
    for marker in sorted(ring.glob("*/segment.json")):
        folder = marker.parent
        if folder.is_symlink() or marker.is_symlink():
            raise ValueError("Unexpected link in ring")
        # Retention can remove a segment concurrently. Fail visibly, never
        # publish a partial directory and never pin the original with links.
        span = json.loads(marker.read_text())
        if span["end_ns"] < start_ns or span["start_ns"] > end_ns:
            continue
        with TemporaryDirectory(dir=output) as tmp:
            files = [marker, folder / "metadata.yaml", *folder.glob("*.db3")]
            if len(files) < 3 or any(f.is_symlink() or not f.is_file() for f in files):
                raise ValueError("Incomplete or invalid sealed segment")
            for path in files:
                shutil.copyfile(path, Path(tmp) / path.name)
            Path(tmp).rename(output / folder.name)
        count += 1
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root")
    parser.add_argument("output")
    parser.add_argument("start_ns", type=int)
    parser.add_argument("end_ns", type=int)
    count = export_closed(**vars(parser.parse_args()))
    if not count:
        parser.error("No closed segments overlap this interval")
    print(f"Copied {count} closed segments")
