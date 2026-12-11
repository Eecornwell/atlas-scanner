"""Build a looping PLY frame sequence for GSAF encoding (Lens Studio), SH dropped (GSAF keeps base colour only).

Timeline per scan: <hold> identical frames (hard links, no extra disk), then <dissolve> dithered frames to the
next scan. The last scan dissolves back to the first, so the loop is seamless. Splat order is the same in every
frame (scan A's survivors in file order, then scan B's arrivals in file order), so an encoder can track splats.

usage: python make_gsaf_frames.py <out_dir> [--hold 30] [--dissolve 6] [--scans name=path ...]
"""
import argparse
import json
import os
from pathlib import Path

import numpy as np
from numpy.lib import recfunctions as rfn

from plyio import read_ply, write_ply

HERE = Path(__file__).resolve().parent
KEEP = ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity",
        "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"]

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--hold", type=int, default=30)
ap.add_argument("--dissolve", type=int, default=12, help="distinct transition frames between scans")
ap.add_argument("--repeat", type=int, default=1,
                help="show each transition frame this many times (hard links). The SuperSplat Viewer plays GSAF "
                     "files from Lens Studio at 30 fps, so e.g. --dissolve 6 --repeat 6 = a 1.2 s fade")
ap.add_argument("--mode", choices=["fade", "dither"], default="fade",
                help="fade: both scans in every transition frame, opacity ramps; dither: random splat swap")
ap.add_argument("--layers", type=float, default=4.0,
                help="assumed splat layers per pixel; a surface's coverage is 1-(1-w)^layers for per-splat weight w")
ap.add_argument("--prefix", default="frame_")
ap.add_argument("--scans", nargs="+", required=True, help="name=path.ply, in time order")
ap.add_argument("--crop-margin", type=float, default=1.0,
                help="drop splats outside the 0.5-99.5 percentile box of all scans, grown by this many metres "
                     "(GSAF quantizes positions over the bounding box, so far floaters cost precision everywhere). "
                     "Negative disables cropping")
args = ap.parse_args()

out = Path(args.out)
out.mkdir(parents=True, exist_ok=True)
scans = []
for s in args.scans:
    name, path = s.split("=", 1)
    d = read_ply(path)[0]
    s_data = rfn.repack_fields(d[KEEP])
    for k in KEEP:  # trained files carry a few inf opacity logits; encoders may reject non-finite values
        bad = ~np.isfinite(s_data[k])
        if bad.any():
            s_data[k] = np.nan_to_num(s_data[k], nan=-20.0, posinf=20.0, neginf=-20.0)
            print(f"  {name}: clamped {int(bad.sum())} non-finite {k}")
    scans.append((name, s_data))
    print(f"loaded {name}: {len(d):,} splats, {scans[-1][1].dtype.itemsize} bytes each")
    del d

if args.crop_margin >= 0:
    P = lambda D: np.stack([D["x"], D["y"], D["z"]], 1)
    lo = np.min([np.percentile(P(D), 0.5, axis=0) for _, D in scans], axis=0) - args.crop_margin
    hi = np.max([np.percentile(P(D), 99.5, axis=0) for _, D in scans], axis=0) + args.crop_margin
    for i, (name, D) in enumerate(scans):
        before_ext = P(D).max(0) - P(D).min(0)
        keep = np.all((P(D) >= lo) & (P(D) <= hi), axis=1)
        scans[i] = (name, D[keep])
        print(f"  {name}: cropped {int((~keep).sum()):,} splats; extent {np.round(before_ext, 1)} m -> "
              f"{np.round(P(D[keep]).max(0) - P(D[keep]).min(0), 1)} m")

frame = 0
plan = []
unique = {}  # key -> file written once, later frames hard-link to it


def emit(key, make):
    global frame
    dst = out / f"{args.prefix}{frame:03d}.ply"
    if dst.exists():
        dst.unlink()
    if key in unique:
        os.link(unique[key], dst)
    else:
        write_ply(dst, make())
        unique[key] = dst
    plan.append({"frame": frame, "content": key})
    frame += 1


def with_weight(D, w):
    """Copy of D with each splat's alpha multiplied by w (opacity is stored as a logit)."""
    out_d = D.copy()
    a = 1.0 / (1.0 + np.exp(-D["opacity"].astype(np.float64)))
    a = np.clip(a * w, 1e-6, 1 - 1e-6)
    out_d["opacity"] = np.log(a / (1 - a)).astype(np.float32)
    return out_d


def splat_weight(coverage):
    """Per-splat alpha multiplier that gives a surface of `layers` overlapping splats this coverage."""
    return 1.0 - (1.0 - coverage) ** (1.0 / args.layers)


def fade_frame(A, B, t):
    # Target surface coverage: incoming builds up early, outgoing thins late, so their union stays
    # near solid (0.94 at the midpoint) instead of letting the background show through.
    c_in, c_out = 1 - (1 - t) ** 2, 1 - t ** 2
    return np.concatenate([with_weight(A, splat_weight(c_out)), with_weight(B, splat_weight(c_in))])


rng = np.random.default_rng(0)
u = [rng.random(len(d)) for _, d in scans]
n = len(scans)
for i, (name, data) in enumerate(scans):
    for _ in range(args.hold):
        emit(name, lambda data=data: data)
    if n < 2:
        break
    j = (i + 1) % n
    na, A, ua = name, data, u[i]
    nb, B, ub = scans[j][0], scans[j][1], u[j]
    for k in range(1, args.dissolve + 1):
        t = k / (args.dissolve + 1)
        rev = f"{nb}->{na} {args.dissolve + 1 - k}/{args.dissolve}"
        if rev in unique:  # the opposite dissolve, played backwards: same files, no extra disk
            unique[f"{na}->{nb} {k}/{args.dissolve}"] = unique[rev]
        if args.mode == "fade":
            make = lambda t=t, A=A, B=B: fade_frame(A, B, t)
        else:
            make = lambda t=t, A=A, B=B, ua=ua, ub=ub: np.concatenate([A[ua >= t], B[ub < t]])
        for _ in range(args.repeat):
            emit(f"{na}->{nb} {k}/{args.dissolve}", make)

(out / "frames.json").write_text(json.dumps({
    "note": "PLY sequence for GSAF encoding; frames share files via hard links", "hold": args.hold,
    "dissolve": args.dissolve, "repeat": args.repeat, "prefix": args.prefix, "mode": args.mode, "layers": args.layers, "frames": plan}, indent=1))
files = {str(p): p for p in unique.values()}.values()
size = sum(p.stat().st_size for p in files)
print(f"{frame} frames, {len(files)} distinct files, {size / 2**20:.0f} MB on disk -> {out}")
