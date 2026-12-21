"""Copy the newest .gsaf that Lens Studio wrote to its temp project folders into ./gsaf/ (or --dest).

Lens Studio keeps unsaved projects under %TEMP%\\LensStudio_*\\..., which is deleted when the project
closes. This finds .gsaf files there (Assets\\ copies first, Cache\\ duplicates ignored), copies the
newest one (or all with --all), and prints frame and splat counts from the header.

usage: python grab_gsaf.py [name.gsaf] [--all] [--list]
"""
import argparse
import os
import shutil
import struct
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
TEMP = Path(os.environ.get("TEMP", Path.home() / "AppData/Local/Temp"))


def find():
    """Newest first. An Assets\\ copy is preferred; a Cache\\ copy is used only when no Assets\\ copy
    of the same name exists (some imports are only written to Cache)."""
    assets, cache = {}, {}
    for root in TEMP.glob("LensStudio_*"):
        for p in root.rglob("*.gsaf"):
            (cache if "Cache" in p.parts else assets).setdefault((root.name, p.name), p)
    hits = list(assets.values()) + [p for k, p in cache.items() if k not in assets]
    return sorted(hits, key=lambda p: p.stat().st_mtime, reverse=True)


def header(p):
    with open(p, "rb") as f:
        b = f.read(16)
    if b[:4] != b"GSAF":
        return "not a GSAF file?"
    total = struct.unpack("<I", b[12:16])[0]
    return f"total splats {total:,}"


ap = argparse.ArgumentParser()
ap.add_argument("name", nargs="?", help="output file name in the --dest folder (default: source name)")
ap.add_argument("--all", action="store_true", help="copy every .gsaf found, not just the newest")
ap.add_argument("--list", action="store_true", help="only list what's there")
ap.add_argument("--dest", default="gsaf", help="output folder (default: ./gsaf)")
args = ap.parse_args()
DEST = Path(args.dest).resolve()

hits = find()
if not hits:
    raise SystemExit(f"no .gsaf under {TEMP}\\LensStudio_* (was the import finished, or the project closed?)")
for p in hits:
    print(f"{time.strftime('%Y-%m-%d %H:%M', time.localtime(p.stat().st_mtime))}  "
          f"{p.stat().st_size / 2**20:8.1f} MB  {header(p)}  {p}")
if args.list:
    raise SystemExit
DEST.mkdir(exist_ok=True)
for i, p in enumerate(hits if args.all else hits[:1]):
    name = args.name if (args.name and not args.all) else p.name
    dst = DEST / name
    if dst.exists():
        dst = dst.with_name(f"{dst.stem}_{time.strftime('%Y%m%d-%H%M%S')}{dst.suffix}")
    shutil.copy2(p, dst)
    print(f"copied -> {dst} ({dst.stat().st_size / 2**20:.1f} MB)")
