"""Independent quality checks, used by the rig and verify stages.

x5_vs_iphone: the check that found the bent model on bathroom 'after' (2026-11-29). Points are
  triangulated from the iPhone observations alone, with the final iPhone poses and camera. They are then
  projected into the raw X5 fisheye keypoints of the mapper model (aligned/0, nothing filtered), with the
  lens poses the zip uses (lens a = the frame pose, lens b = factory rig x lens a) and the factory Mei
  model. The X5 observations play no part in placing the points, so a bent model or a wrong rig shows up
  here even when the rig BA reports sub-pixel errors (the BA drops the observations that disagree).
  Errors are in fisheye pixels, about 1.25 per view pixel near the lens axis.
depth_vs_sfm: the zip's depth maps against the SfM points each view observes, as the share of
  observations with |depth / z - 1| > 10%. A high share on the iPhone views means the LiDAR mesh and the
  photos disagree: objects moved between the iPhone and X5 passes, mirrors, glass.
"""
import collections
import json
import os
import random

import numpy as np

import colmap_io as cio
import x5lens


def iphone_cameras(cams, ims):
    """image name -> (R, t, (fx, fy, cx, cy)) for the iPhone photos of a model."""
    out = {}
    for im in ims:
        if im['name'].startswith('face_'):
            c = cams[im['cam']]
            p = np.asarray(c['p'], float)
            K = (p[0], p[1], p[2], p[3]) if c['model'] == 'PINHOLE' else (p[0], p[0], p[1], p[2])
            out[im['name']] = (cio.qvec_to_R(im['q']), np.asarray(im['t'], float), K)
    return out


def iphone_only_points(pose, ims0, pts0, min_angle_deg=4.0, max_err_px=1.5):
    """Triangulate each point of the mapper model from its iPhone observations alone (>= 2 photos, posed by
    `pose`). A point is kept if its rays span >= min_angle_deg and every observation reprojects within
    max_err_px. -> {point id: xyz}"""
    img0 = {im['id']: im for im in ims0}
    use = {im['id']: pose[im['name']] for im in ims0 if im['name'] in pose}
    cos_max = np.cos(np.radians(min_angle_deg))
    out = {}
    for pid, p in pts0.items():
        tr = [(int(i), int(j)) for i, j in p['track'] if int(i) in use]
        if len({i for i, _ in tr}) < 2:
            continue
        A, b, centres, obs = np.zeros((3, 3)), np.zeros(3), [], []
        for i, j in tr:
            R, t, (fx, fy, cx, cy) = use[i]
            x, y = float(img0[i]['pts']['x'][j]), float(img0[i]['pts']['y'][j])
            d = R.T @ np.array([(x - cx) / fx, (y - cy) / fy, 1.0])
            d /= np.linalg.norm(d)
            c = -R.T @ t
            M = np.eye(3) - np.outer(d, d)
            A += M
            b += M @ c
            centres.append(c)
            obs.append((R, t, fx, fy, cx, cy, x, y))
        if np.linalg.cond(A) > 1e8:
            continue
        X = np.linalg.solve(A, b)
        v = np.array([X - c for c in centres])
        v /= np.linalg.norm(v, axis=1, keepdims=True)
        if (v @ v.T).min() > cos_max:          # the widest pair of rays is narrower than min_angle_deg
            continue
        ok = True
        for R, t, fx, fy, cx, cy, x, y in obs:
            Pc = R @ X + t
            if Pc[2] <= 0 or np.hypot(fx * Pc[0] / Pc[2] + cx - x, fy * Pc[1] / Pc[2] + cy - y) > max_err_px:
                ok = False
                break
        if ok:
            out[pid] = X
    return out


def x5_vs_iphone(work, min_obs=15):
    """-> dict(points=n, a=dict(frames, p50, p75, p90), b=...): per X5 frame, the median error (fisheye px)
    of its keypoints against the iPhone-only points; frames with fewer than min_obs such points are skipped."""
    fac = json.load(open(os.path.join(work, 'lens_factory.json')))
    P = json.load(open(os.path.join(work, 'poses_ba.json')))
    _, ims0, pts0 = cio.read_model(os.path.join(work, 'aligned', '0'))
    cams_n, ims_n, _ = cio.read_model(os.path.join(work, 'ba', 'final'))
    clean = iphone_only_points(iphone_cameras(cams_n, ims_n), ims0, pts0)
    R_b_a, t_b_a = np.array(P['x5']['R_b_a']), np.array(P['x5']['t_b_a'])
    per = {'a': [], 'b': []}
    for im in ims0:
        g, fn = im['name'].split('/')
        if g not in ('x5_lens0', 'x5_lens1') or fn not in P['x5']['frames']:
            continue
        L = 'a' if g == 'x5_lens0' else 'b'
        fr = P['x5']['frames'][fn]
        Ra, ta = cio.qvec_to_R(np.array(fr['q_a'])), np.array(fr['t_a'])
        R, t = (Ra, ta) if L == 'a' else (R_b_a @ Ra, R_b_a @ ta + t_b_a)
        ok = np.array([int(i) in clean for i in im['pts']['id']], bool)
        if ok.sum() < min_obs:
            continue
        X = np.array([clean[int(i)] for i in im['pts']['id'][ok]])
        u, v, _ = x5lens.mei_project(X @ R.T + t, fac[L])
        e = np.hypot(u - (im['pts']['x'][ok] - 0.5), v - (im['pts']['y'][ok] - 0.5))[u >= 0]
        if len(e) >= min_obs:
            per[L].append(float(np.median(e)))
    out = dict(points=len(clean))
    for L, vals in per.items():
        v = np.array(vals)
        out[L] = dict(frames=len(v), p50=round(float(np.median(v)), 2), p75=round(float(np.percentile(v, 75)), 2),
                      p90=round(float(np.percentile(v, 90)), 2)) if len(v) else dict(frames=0)
    return out


def depth_vs_sfm(zf, model_dir, n_other=300, seed=0):
    """Every iPhone view and n_other sampled other views of a training zip (zipfile.ZipFile), with its model
    extracted to model_dir -> {group: dict(observations, median_pct, over_10pct)}; groups iphone,
    x5_lens0, x5_lens1 (and any other group prefix)."""
    import cv2
    cams, ims, pts = cio.read_model(model_dir)
    sfm = {pid for pid, p in pts.items() if p['err'] > 0 and len(p['track']) >= 2}   # LiDAR points have err 0
    names = set(zf.namelist())
    iph = [im for im in ims if im['name'].startswith('face_')]
    other = [im for im in ims if not im['name'].startswith('face_')]
    rel = collections.defaultdict(list)
    for im in iph + random.Random(seed).sample(other, min(n_other, len(other))):
        g, fn = im['name'].split('/')
        stem = os.path.splitext(fn)[0]
        dn = next((n for n in (f'depth/{g}/{stem}.png', f'depth/{g}_{stem}.png') if n in names), None)
        if dn is None:
            continue
        ok = np.array([int(i) in sfm for i in im['pts']['id']], bool)
        if not ok.any():
            continue
        dep = cv2.imdecode(np.frombuffer(zf.read(dn), np.uint8), cv2.IMREAD_UNCHANGED).astype(np.float64) / 1000.0
        X = np.array([pts[int(i)]['xyz'] for i in im['pts']['id'][ok]])
        z = (X @ cio.qvec_to_R(im['q']).T + im['t'])[:, 2]
        c = cams[im['cam']]
        u = np.clip((im['pts']['x'][ok] * dep.shape[1] / c['w']).astype(int), 0, dep.shape[1] - 1)
        v = np.clip((im['pts']['y'][ok] * dep.shape[0] / c['h']).astype(int), 0, dep.shape[0] - 1)
        d = dep[v, u]
        has = (d > 0) & (z > 0)
        rel['iphone' if g.startswith('face_') else g[:8]].append(d[has] / z[has] - 1)
    out = {}
    for grp, parts in sorted(rel.items()):
        r = np.abs(np.concatenate(parts))
        if len(r):
            out[grp] = dict(observations=int(len(r)), median_pct=round(100 * float(np.median(r)), 2),
                            over_10pct=round(100 * float(np.mean(r > 0.10)), 1))
    return out
