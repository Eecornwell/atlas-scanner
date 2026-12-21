"""Verify a make_gsaf_frames.py output folder: headers parse, sizes match counts, links shared as planned."""
import json
import os
import sys
from pathlib import Path

import numpy as np

from plyio import read_header, read_ply

d = Path(sys.argv[1])
meta = json.loads((d / "frames.json").read_text())
plan, prefix = meta["frames"], meta.get("prefix", "bathroom_")
seen = {}
for f in plan:
    p = d / f"{prefix}{f['frame']:03d}.ply"
    lines, off = read_header(p)
    n = int(next(l.split()[2] for l in lines if l.startswith("element vertex")))
    props = [l.split()[2] for l in lines if l.startswith("property")]
    assert p.stat().st_size == off + n * 4 * len(props), f"{p.name}: size mismatch"
    ino = os.stat(p).st_ino
    seen.setdefault(ino, []).append(f["frame"])
    f["n"] = n
print("properties:", props)
for ino, frames in seen.items():
    print(f"  file shared by frames {frames[0]}..{frames[-1]} ({len(frames)}): {plan[frames[0]]['content']}, "
          f"{plan[frames[0]]['n']:,} splats")
# spot-check data of one dissolve frame
mid = plan[len(plan) // 2]["frame"]
data, _ = read_ply(d / f"{prefix}{mid:03d}.ply")
print(f"frame {mid} finite:", bool(np.isfinite(np.stack([data[k] for k in props], 1)).all()), "count", len(data))
print("splats per frame:", [f["n"] for f in plan])
