"""Align a series of room scans (splats) to a reference scan and write everything a time series needs.

One config file lists the sessions in time order; the script registers each to the reference using the
init point cloud (or the splat's own surface splats when there is none), bakes the transform into each
splat (positions, rotations, scales, SH), puts all of them in one upright frame, crops far floaters,
and writes compressed PLYs, a numbered SuperSplat sequence, check renders and a report.

    "C:\\Program Files\\Python38\\python.exe" align_series.py series.json            # everything
    ... align_series.py series.json --stage register      # only compute + check the transforms
    ... align_series.py series.json --stage bake          # reuse saved transforms, (re)write splats

See README.md for the process, config fields and how to read the report.
"""
import argparse
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

import registration as align
import bake
from plyio import read_ply, write_ply, xyz

HERE = Path(__file__).resolve().parent
SPLAT_TRANSFORM = shutil.which("splat-transform.cmd") or shutil.which("splat-transform") or "splat-transform.cmd"

DEFAULTS = {
    "scale": True,               # allow a scale change (scans' metric scale can differ by several %)
    "scale_range": [0.9, 1.1],
    "upright": True,             # output frame: up = -Y (SuperSplat/COLMAP convention), walls on X/Z, room centre at 0
    "crop_margin": 1.0,          # m beyond the scans' 0.5-99.5 % box; < 0 disables
    "compress": True,            # write .compressed.ply copies and a numbered SuperSplat sequence
    "renders": True,             # same-camera check renders of every aligned scan
    "sequence_prefix": "scan_",
    "gsaf_frames": None,         # e.g. {"hold": 6, "dissolve": 6, "out": "D:/x/frames"} to build GSAF input frames
}


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


# --------------------------------------------------------------------------- loading
def opacity(d):
    o = d["opacity"].astype(np.float64)
    return 1.0 / (1.0 + np.exp(-np.clip(o, -40, 40)))


def make_cloud(P, voxel=0.01):
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)).voxel_down_sample(voxel)
    pc, _ = pc.remove_statistical_outlier(20, 2.0)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.05, max_nn=30))
    return pc


def core_box(P, lo=0.5, hi=99.5, margin=1.0):
    a, b = np.percentile(P, lo, 0) - margin, np.percentile(P, hi, 0) + margin
    return a, b


def surface_splats(d):
    """Splat centres that sit on surfaces: opaque, small. Used when a session has no init cloud."""
    s = np.exp(np.stack([d[f"scale_{i}"] for i in range(3)], 1).astype(np.float64)).max(1)
    P = xyz(d)
    keep = (opacity(d) > 0.5) & (s < 0.05) & np.isfinite(P).all(1)
    P = P[keep]
    a, b = core_box(P)
    return P[np.all((P >= a) & (P <= b), 1)]


def _colmap_files(src):
    """Return {name: bytes} for points3D.bin / images.bin from a sparse folder or a dataset zip."""
    import zipfile
    p = Path(src)
    out = {}
    if p.is_dir():
        for n in ("points3D.bin", "images.bin"):
            f = next(iter(sorted(p.rglob(n))), None)
            if f:
                out[n] = f.read_bytes()
    else:
        z = zipfile.ZipFile(p)
        for n in ("points3D.bin", "images.bin"):
            cands = sorted(m for m in z.namelist() if m.endswith("/" + n) or m == n)
            if cands:
                out[n] = z.read(cands[0])
    return out


def colmap_points(b):
    import struct
    n = struct.unpack_from("<Q", b, 0)[0]
    off, P = 8, np.empty((n, 3))
    for i in range(n):
        P[i] = struct.unpack_from("<3d", b, off + 8)
        tl = struct.unpack_from("<Q", b, off + 43)[0]
        off += 51 + 8 * tl
    return P


def colmap_camera_up(b):
    """Mean camera 'up' (-Y of the OpenCV camera) in COLMAP world coordinates."""
    import struct
    n = struct.unpack_from("<Q", b, 0)[0]
    off, ups = 8, []
    for _ in range(n):
        qw, qx, qy, qz = struct.unpack_from("<4d", b, off + 4)
        off += 4 + 32 + 24 + 4
        off = b.index(b"\0", off) + 1
        n2d = struct.unpack_from("<Q", b, off)[0]
        off += 8 + 24 * n2d
        R = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)],
                      [2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx)],
                      [2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy)]])
        ups.append(-R[1])  # world->cam rotation: row 1 is the camera's +Y axis in world coords
    v = np.mean(ups, 0)
    return v / np.linalg.norm(v), n


# Trainers write splats either in the COLMAP frame or in nerfstudio's (x, z, -y) frame. These are
# the candidate maps from an input cloud's frame to the splat frame; the best match is chosen per scan.
_A_NS = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)  # nerfstudio applied_transform rotation


def load_session(s):
    """Returns dict with splat path, cloud (open3d, splat frame), up hint (splat frame) and provenance."""
    info = {"name": s["name"], "splat": s["splat"], "notes": []}
    log(f"[{s['name']}] reading splat {s['splat']}")
    d = read_ply(s["splat"])[0]
    info["n_splats"] = len(d)
    T = json.loads(Path(s["transforms"]).read_text()) if s.get("transforms") else None
    A = np.array(T["applied_transform"], float) if T and "applied_transform" in T else None
    cam_up = None  # (vector, frame description) in the cloud's frame

    C = None
    if s.get("colmap"):
        files = _colmap_files(s["colmap"])
        if "points3D.bin" in files:
            C = colmap_points(files["points3D.bin"])
            info["cloud_source"] = f"COLMAP points3D.bin from {s['colmap']}"
        if "images.bin" in files:
            v, n = colmap_camera_up(files["images.bin"])
            cam_up = (v, f"camera poses in COLMAP images.bin ({n} cameras)")
        if C is None:
            info["notes"].append(f"WARNING no points3D.bin in {s['colmap']}")
    elif s.get("cloud"):
        C = xyz(read_ply(s["cloud"])[0])
        info["cloud_source"] = s["cloud"]
        if T:
            cams = np.array([f["transform_matrix"] for f in T["frames"]], float)
            v = cams[:, :3, 1].mean(0)  # camera +Y (up, OpenGL convention); transforms.json shares the cloud's frame
            cam_up = (v / np.linalg.norm(v), f"camera poses in transforms.json ({len(cams)} cameras)")

    if C is not None:
        C = C[np.isfinite(C).all(1)]
        # Which frame is the cloud in relative to the splat? Pick the mapping that puts the cloud on
        # the splat's surfaces.
        cand = {"identity": (np.eye(3), np.zeros(3)),
                "colmap->nerfstudio": (_A_NS, np.zeros(3)),
                "nerfstudio->colmap": (_A_NS.T, np.zeros(3))}
        if A is not None and np.abs(A[:, 3]).max() > 0:
            R, t = A[:, :3], A[:, 3]
            cand["colmap->nerfstudio (applied_transform)"] = (R, t)
            cand["nerfstudio->colmap (applied_transform)"] = (R.T, -R.T @ t)
        S = surface_splats(d)
        rng = np.random.default_rng(0)
        tree = cKDTree(S[rng.choice(len(S), min(300000, len(S)), replace=False)])
        sub = C[rng.choice(len(C), min(50000, len(C)), replace=False)]
        dist = {k: float(np.median(tree.query(sub @ R.T + t)[0])) for k, (R, t) in cand.items()}
        best = min(dist, key=dist.get)
        info["cloud_frame"] = {"chosen": best, "median_cm": {k: round(v * 100, 2) for k, v in dist.items()}}
        if dist[best] > 0.10:
            info["notes"].append(f"WARNING cloud sits {dist[best]*100:.1f} cm (median) from the splat: wrong cloud?")
        Rm, tm = cand[best]
        C = C @ Rm.T + tm
        a, b = core_box(C, margin=1.5)
        C = C[np.all((C >= a) & (C <= b), 1)]
    else:
        C = surface_splats(d)
        Rm = None
        info["cloud_source"] = "surface splats of the splat file (no init cloud given: less accurate)"
        info["notes"].append(f"{s['name']}: no init cloud; aligned on its own surface splats (expect a few cm error)")
    del d
    info["cloud"] = make_cloud(C)

    # gravity hint, splat frame
    up = None
    if s.get("up"):
        ax = {"x": 0, "y": 1, "z": 2}[s["up"][-1].lower()]
        up = np.eye(3)[ax] * (-1 if s["up"].startswith("-") else 1)
        info["up_source"] = f"config ({s['up']})"
    elif cam_up is not None and Rm is not None:
        up = Rm @ cam_up[0]
        up /= np.linalg.norm(up)
        info["up_source"] = cam_up[1]
    info["up_hint"] = up
    log(f"[{s['name']}] {info['n_splats']:,} splats, cloud {len(info['cloud'].points):,} pts "
        f"({info.get('cloud_frame', {}).get('chosen', 'surface splats')}), up: {info.get('up_source', 'unknown')}")
    return info


def reference_up(info):
    if info["up_hint"] is not None:
        return info["up_hint"]
    # no hint: shortest room axis is vertical; sign: ceiling is the sparser end (assumption, flagged)
    P = np.asarray(info["cloud"].points)
    ext = np.percentile(P, 98, 0) - np.percentile(P, 2, 0)
    ax = int(np.argmin(ext))
    v = P[:, ax]
    lo, hi = np.percentile(v, [2, 98])
    n_lo, n_hi = (np.abs(v - lo) < 0.05).sum(), (np.abs(v - hi) < 0.05).sum()
    up = np.eye(3)[ax] * (1 if n_lo > n_hi else -1)
    info["up_source"] = "GUESSED from room shape - set \"up\" for the reference if the output is upside down"
    info["notes"].append("WARNING reference up direction was guessed; check the renders")
    return up


# --------------------------------------------------------------------------- registration
def residual_stats(src, ref, M):
    P = np.asarray(src.points) @ M[:3, :3].T + M[:3, 3]
    R, N = np.asarray(ref.points), np.asarray(ref.normals)
    _, i = cKDTree(R).query(P)
    d = np.abs(np.einsum("ij,ij->i", P - R[i], N[i]))
    return {"median_point_to_plane_cm": float(np.median(d) * 100),
            **{f"within_{c}cm": float((d < c / 100).mean()) for c in (1, 2, 5)}}


def floor_ceiling(pc, Rr, M=np.eye(4)):
    P = (np.asarray(pc.points) @ M[:3, :3].T + M[:3, 3]) @ Rr.T
    h = P[:, 1]
    return (align.plane_peak(h[h < np.percentile(h, 10)]), align.plane_peak(h[h > np.percentile(h, 90)]))


def register(src, ref, Rr, opts, initial=None, refine=True):
    """Returns (M, report). M maps the source splat frame to the reference splat frame."""
    scales = (np.arange(opts["scale_range"][0], opts["scale_range"][1] + 1e-9, 0.01) if opts["scale"] else [1.0])
    rep = {}
    if initial is not None:
        M0 = initial
        rep["coarse"] = "skipped: initial matrix from config"
    else:
        if src["up_hint"] is not None:
            ups = [src["up_hint"]]
        else:  # unknown gravity: try all six axis directions, keep the best two for ICP
            ups = [s * e for e in np.eye(3) for s in (1, -1)]
        trials = []
        for u in ups:
            try:
                Rs = align.level_and_walls(src["cloud"], u)
                M, table = align.coarse(src["cloud"], ref, Rs, Rr, scales)
                trials.append((table[0][0], M, table, u))
            except Exception as e:  # degenerate candidate (no horizontal planes found etc.)
                log(f"   up candidate {np.round(u, 2)} failed: {e}")
        trials.sort(key=lambda t: -t[0])
        if src["up_hint"] is None:
            best = None
            for score, M, table, u in trials[:2]:
                Mf, lg = align.fine(src["cloud"], ref, M, opts["scale"])
                if best is None or lg[-1]["fitness"] > best[1][-1]["fitness"]:
                    best = (M, lg, table, u, score)
            M0, _, table, u, score = best
            rep["up_search"] = [{"up": np.round(t[3], 3).tolist(), "coarse_score": round(float(t[0]), 3)} for t in trials]
        else:
            score, M0, table, u = trials[0]
        other = [r[0] for r in table if r[1] != table[0][1]]
        rep["coarse"] = {"score": round(float(table[0][0]), 3), "yaw_x90": int(table[0][1]),
                         "scale": round(float(table[0][2]), 3),
                         "next_best_other_yaw": round(float(max(other)), 3) if other else None}
    if refine:
        M, lg = align.fine(src["cloud"], ref, M0, opts["scale"])
        rep["icp"] = [{k: round(v, 4) for k, v in l.items()} for l in lg]
    else:
        M = M0
    rep["scale"] = float(np.cbrt(np.linalg.det(M[:3, :3])))
    rep["residuals"] = {k: round(v, 4) for k, v in residual_stats(src["cloud"], ref, M).items()}
    f_r, c_r = floor_ceiling(ref, Rr)
    f_s, c_s = floor_ceiling(src["cloud"], Rr, M)
    rep["floor_ceiling_diff_cm"] = [round((f_s - f_r) * 100, 2), round((c_s - c_r) * 100, 2)]
    rep["flags"] = flags(rep)
    return M, rep


def flags(rep):
    f = []
    c = rep.get("coarse")
    if isinstance(c, dict) and c["next_best_other_yaw"] is not None and c["score"] - c["next_best_other_yaw"] < 0.03:
        f.append("rotation ambiguous: another 90-degree orientation scored almost as well")
    if rep.get("icp") and rep["icp"][-1]["fitness"] < 0.2:
        f.append("low overlap after ICP (fitness < 0.2): rooms may not have matched")
    if rep["residuals"]["median_point_to_plane_cm"] > 5:
        f.append("median residual > 5 cm")
    if max(abs(x) for x in rep["floor_ceiling_diff_cm"]) > 3:
        f.append("floor or ceiling differs by more than 3 cm (fine if the floor/ceiling was rebuilt)")
    if not 0.95 < rep["scale"] < 1.05:
        f.append(f"scale {rep['scale']:.3f}: scans' metric scales differ; plausible, but check heights in the renders")
    return f


# --------------------------------------------------------------------------- output
def output_frame(ref, Rr, upright):
    """4x4 from the reference splat frame to the output frame."""
    if not upright:
        return np.eye(4)
    ex, up = Rr[0], Rr[1]
    ey = -up                               # y down: SuperSplat/PlayCanvas show it upright
    ez = np.cross(ex, ey)
    U = np.stack([ex, ey, ez])
    P = np.asarray(ref.points) @ U.T
    f, c = np.percentile(P[:, 1], 98), np.percentile(P[:, 1], 2)   # floor (largest y), ceiling
    centre = np.array([np.median(P[:, 0]), (f + c) / 2, np.median(P[:, 2])])
    O = np.eye(4)
    O[:3, :3] = U
    O[:3, 3] = -centre
    return O


def write_outputs(cfg, sessions, mats, out):
    opts = cfg["options"]
    (out / "aligned").mkdir(parents=True, exist_ok=True)
    # crop box from the aligned clouds (they trace the room geometry), shared by all scans
    box = None
    if opts["crop_margin"] >= 0:
        lo, hi = [], []
        for s, M in zip(sessions, mats):
            C = np.asarray(s["cloud"].points) @ M[:3, :3].T + M[:3, 3]
            a, b = core_box(C, margin=0)
            lo.append(a); hi.append(b)
        box = (np.min(lo, 0) - opts["crop_margin"], np.max(hi, 0) + opts["crop_margin"])
        log(f"crop box {np.round(box[0], 2)} .. {np.round(box[1], 2)} m")
    results = []
    for i, (s, M) in enumerate(zip(sessions, mats)):
        log(f"[{s['name']}] baking")
        d = read_ply(s["splat"])[0]
        d = d[np.isfinite(xyz(d)).all(1)]
        if "opacity" in d.dtype.names:  # trainers leave a few inf logits; downstream encoders reject them
            d["opacity"] = np.nan_to_num(d["opacity"], nan=-20.0, posinf=20.0, neginf=-20.0)
        o = bake.bake(d, M)
        n0 = len(o)
        if box is not None:
            P = xyz(o)
            o = o[np.all((P >= box[0]) & (P <= box[1]), 1)]
        dst = out / "aligned" / f"{s['name']}.ply"
        write_ply(dst, o)
        r = {"name": s["name"], "aligned": str(dst), "splats": len(o), "cropped": n0 - len(o)}
        del d, o
        if opts["compress"]:
            (out / "sequence").mkdir(exist_ok=True)
            c = out / "aligned" / f"{s['name']}.compressed.ply"
            subprocess.run([SPLAT_TRANSFORM, "-q", "-w", str(dst), str(c)], check=True)
            seq = out / "sequence" / f"{opts['sequence_prefix']}{i}.compressed.ply"
            shutil.copy2(c, seq)
            r["compressed"] = str(c)
            r["compressed_mb"] = round(c.stat().st_size / 2**20, 1)
        log(f"[{s['name']}] {r['splats']:,} splats written ({r['cropped']:,} cropped)")
        results.append(r)
    return results


def render_checks(cfg, results, out):
    """4 views from the room centre for every scan + a 50/50 blend of consecutive scans."""
    from PIL import Image, ImageDraw
    F = np.diag([-1.0, -1.0, 1.0])  # splat-transform's renderer shows PLY data rotated 180 deg about Z
    views = [("+x", [1, 0, 0]), ("+z", [0, 0, 1]), ("-x", [-1, 0, 0]), ("-z", [0, 0, -1])]
    up = F @ np.array([0, -1.0, 0])
    res = 320
    rd = out / "renders"
    rd.mkdir(exist_ok=True)
    ims = {}
    for r in results:
        src = r.get("compressed", r["aligned"])
        for k, (vn, v) in enumerate(views):
            w = rd / f"{r['name']}_{k}.webp"
            pos, fwd = F @ np.zeros(3), F @ np.array(v, float)
            subprocess.run([SPLAT_TRANSFORM, "-q", "-w", src, str(w),
                            "--camera-pos", ",".join(f"{x:.4f}" for x in pos),
                            "--camera-target", ",".join(f"{x:.4f}" for x in pos + fwd),
                            "--camera-up", ",".join(f"{x:.4f}" for x in up),
                            "--camera-fov", "90", "--resolution", f"{res}x{res}", "--camera-near", "0.05"], check=True)
            ims[(r["name"], k)] = Image.open(w).convert("RGB")
    names = [r["name"] for r in results]
    rows = [(n, [ims[(n, k)] for k in range(4)]) for n in names]
    for a, b in zip(names, names[1:]):
        rows.append((f"{a}+{b}", [Image.blend(ims[(a, k)], ims[(b, k)], 0.5) for k in range(4)]))
    sheet = Image.new("RGB", (res * 4, res * len(rows)))
    for j, (label, tiles) in enumerate(rows):
        for k, t in enumerate(tiles):
            sheet.paste(t, (k * res, j * res))
            dr = ImageDraw.Draw(sheet)
            dr.rectangle([k * res, j * res, k * res + 150, j * res + 16], fill=(0, 0, 0))
            dr.text((k * res + 4, j * res + 3), f"{label} {views[k][0]}", fill=(255, 255, 0))
    p = out / "check_renders.jpg"
    sheet.save(p, quality=88)
    return p


def write_report(cfg, infos, reports, mats, results, out, renders):
    L = [f"# Series alignment report", "", f"Config: `{cfg['_path']}`  ", f"Reference: **{cfg['reference']}**  ",
         f"Run: {time.strftime('%Y-%m-%d %H:%M')}", ""]
    L += ["| Session | Cloud | Up from | Scale | Median residual | ≤2 cm | Floor / ceiling Δ (cm) | Flags |",
          "|---|---|---|---|---|---|---|---|"]
    for inf, rep in zip(infos, reports):
        if rep is None:
            L.append(f"| {inf['name']} | {inf.get('cloud_frame', {}).get('chosen', 'surface splats')} | "
                     f"{inf.get('up_source', '')} | reference | | | | |")
            continue
        fl = "<br>".join(rep["flags"]) or "none"
        L.append(f"| {inf['name']} | {inf.get('cloud_frame', {}).get('chosen', 'surface splats')} | "
                 f"{inf.get('up_source', 'searched')} | {rep['scale']:.4f} | "
                 f"{rep['residuals']['median_point_to_plane_cm']:.2f} cm | {rep['residuals']['within_2cm']:.0%} | "
                 f"{rep['floor_ceiling_diff_cm'][0]:+.1f} / {rep['floor_ceiling_diff_cm'][1]:+.1f} | {fl} |")
    notes = [n for inf in infos for n in inf["notes"]]
    if notes:
        L += ["", "Notes:", ""] + [f"- {n}" for n in notes]
    if results:
        L += ["", "## Outputs", "", "| Session | Splats | Cropped | Compressed |", "|---|---|---|---|"]
        for r in results:
            L.append(f"| {r['name']} | {r['splats']:,} | {r['cropped']:,} | {r.get('compressed_mb', '-')} MB |")
    L += ["", "Overlays (blue = reference, red = aligned): `overlays/`"]
    if renders:
        L += ["", f"![check renders]({Path(renders).name})", "",
              "Rows: each scan from the room centre, then 50/50 blends of consecutive scans. In a blend, "
              "structure that didn't change (door frame, window, ceiling line) should not look doubled."]
    (out / "report.md").write_text("\n".join(L), encoding="utf-8")


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("config")
    ap.add_argument("--stage", choices=["all", "register", "bake"], default="all")
    args = ap.parse_args()
    cfg_path = Path(args.config).resolve()
    cfg = json.loads(cfg_path.read_text())
    cfg["_path"] = str(cfg_path)
    cfg["options"] = {**DEFAULTS, **cfg.get("options", {})}
    opts = cfg["options"]
    base = cfg_path.parent
    for s in cfg["sessions"]:
        for k in ("splat", "cloud", "transforms", "colmap", "initial"):
            if s.get(k):
                s[k] = str((base / s[k]).resolve())
    out = (base / cfg["output"]).resolve()
    (out / "transforms").mkdir(parents=True, exist_ok=True)
    (out / "overlays").mkdir(exist_ok=True)
    names = [s["name"] for s in cfg["sessions"]]
    ref_i = names.index(cfg["reference"])

    infos = [load_session(s) for s in cfg["sessions"]]
    ref = infos[ref_i]
    Rr = align.level_and_walls(ref["cloud"], reference_up(ref))
    O = output_frame(ref["cloud"], Rr, opts["upright"])

    reports, mats = [], []
    for s, inf in zip(cfg["sessions"], infos):
        tf_path = out / "transforms" / f"{s['name']}.json"
        if inf is ref:
            M, rep = np.eye(4), None
        elif args.stage == "bake" and tf_path.exists():
            saved = json.loads(tf_path.read_text())
            M, rep = np.array(saved["to_reference"]), saved.get("report")
            log(f"[{s['name']}] using saved transform {tf_path}")
        else:
            log(f"[{s['name']}] registering to {ref['name']}")
            init = np.array(json.loads(Path(s["initial"]).read_text())["matrix"]) if s.get("initial") else None
            M, rep = register(inf, ref["cloud"], Rr, opts, init, s.get("refine", True))
            log(f"[{s['name']}] scale {rep['scale']:.4f}, residual {rep['residuals']['median_point_to_plane_cm']:.2f} cm, "
                f"floor/ceiling {rep['floor_ceiling_diff_cm']} cm, flags: {rep['flags'] or 'none'}")
            align.overlay(inf["cloud"], ref["cloud"], M, Rr, out / "overlays" / f"{s['name']}.png", s["name"])
        full = O @ M
        tf_path.write_text(json.dumps({
            "session": s["name"], "source_file": s["splat"], "reference": ref["name"],
            "matrix": full.tolist(),
            "matrix_note": "source splat file -> output frame; apply with bake.py <in.ply> <this.json> <out.ply>",
            "to_reference": M.tolist(), "output_frame": O.tolist(),
            "scale": float(np.cbrt(np.linalg.det(full[:3, :3]))),
            "cloud_source": inf["cloud_source"], "cloud_frame": inf.get("cloud_frame"),
            "up_source": inf.get("up_source"), "report": rep}, indent=2))
        reports.append(rep)
        mats.append(full)

    results, renders = [], None
    if args.stage in ("all", "bake"):
        results = write_outputs(cfg, infos, mats, out)
        if opts["renders"]:
            log("rendering check views")
            renders = render_checks(cfg, results, out)
        if opts.get("gsaf_frames"):
            g = opts["gsaf_frames"]
            scans = [f"{r['name']}={r['aligned']}" for r in results]
            cmd = [sys.executable, str(HERE / "make_gsaf_frames.py"), g["out"], "--hold", str(g.get("hold", 6)),
                   "--dissolve", str(g.get("dissolve", 6)), "--crop-margin", "-1", "--scans", *scans]
            log("building GSAF input frames: " + " ".join(cmd))
            subprocess.run(cmd, check=True)
    write_report(cfg, infos, reports, mats, results, out, renders)
    log(f"done: {out / 'report.md'}")


if __name__ == "__main__":
    main()
