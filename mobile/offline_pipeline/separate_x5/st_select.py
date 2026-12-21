#!/usr/bin/env python3
"""Stage select (open3d): which frames go into the zip -> selection.json.

iPhone: every registered photo except motion-blurred ones (sharpness < 0.6 x the median of its +-4
capture neighbours). X5 (video): a lens frame with sharpness (frames.csv) < blur_rel (0.5) x the median of
its +-5 neighbours is motion-blurred; its views keep blur_weight (0.25) of their coverage gain, so they are used
only where no sharp view sees the surface (plain walls score low on sharpness without being blurred, so the test
is relative and nothing is dropped outright). X5 candidates: per frame x lens x view of x5lens.view_set(view_tilt), rendered
upright (world-down at the image bottom); each lens ray trained by the view with the nearest axis
(+overlap_deg); inside the lens field and the fisheye mask; trained area >= 5%. Greedy LiDAR-surface
coverage until the frame budget (ram_gb at ~29 B/px of 1440x1920) or the gain falls below 0.5% of the
first view's. Gate: at least one X5 view selected.
"""
import collections
import csv
import json
import os

import cv2
import numpy as np
import open3d as o3d

import colmap_io as cio
import common
import x5lens
from coverage import BYTES_PER_PX, CANVAS_H, CANVAS_W, SEL_H, SEL_STEP, SEL_W, coverage, direction_bins

STAGE = 'select'
GROUP = {'a': 'x5_lens0', 'b': 'x5_lens1'}


def sharpness(path):
    g = cv2.resize(cv2.imread(path, cv2.IMREAD_GRAYSCALE), (720, 960), interpolation=cv2.INTER_AREA).astype(np.float32)
    return float(np.percentile(np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)), 99))


def main():
    cfg = common.work_arg()
    I = common.inputs(cfg)
    fac = json.load(open(common.path(cfg, 'lens_factory.json')))
    P = json.load(open(common.path(cfg, 'poses_ba.json')))
    f, tilt, ov = float(cfg['view_f']), float(cfg['view_tilt']), float(cfg['overlap_deg'])
    max_frames = int(float(cfg['ram_gb']) * 2 ** 30 / (CANVAS_W * CANVAS_H * BYTES_PER_PX))
    _, ims, _ = cio.read_model(common.path(cfg, 'ba', 'final', '.'))
    mesh = o3d.io.read_triangle_mesh(common.path(cfg, 'mesh_final.ply'))
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    bins = direction_bins()
    iph_ims = sorted((im for im in ims if im['name'].startswith('face_iphone/')), key=lambda i: i['name'])
    down = np.mean([cio.qvec_to_R(im['q']).T @ np.array([0.0, 1.0, 0.0]) for im in iph_ims], 0)
    down /= np.linalg.norm(down)
    names = [im['name'] for im in iph_ims]
    s = np.array([sharpness(os.path.join(I['iphone_images'], os.path.basename(n))) for n in names])
    blurry = {}
    for i, n in enumerate(names):
        rel = s[i] / np.median(np.r_[s[max(0, i - 4):i], s[i + 1:i + 5]])
        if rel < 0.6:
            blurry[n] = round(float(rel), 3)
    print(f'budget {cfg["ram_gb"]} GB -> {max_frames} frames; world down {np.round(down, 3)}; motion-blurred iPhone '
          f'dropped {len(blurry)}: {sorted(blurry)}', flush=True)
    cams, _, _ = cio.read_model(common.path(cfg, 'ba', 'final', '.'))
    keep = []
    full = np.ones((SEL_H, SEL_W), bool)
    for im in iph_ims:
        if im['name'] in blurry:
            continue
        c = coverage(scene, bins, cio.qvec_to_R(im['q']), im['t'], np.array(cams[im['cam']]['p'][:4], float), full, 1.0)
        if c is None:
            c = dict(vox=np.zeros(0, np.int64), res=np.zeros(0), dbin=np.zeros(0, int))
        c['name'] = im['name']
        keep.append(c)

    views, axes = x5lens.view_set(tilt), x5lens.view_axes(tilt)
    K5 = np.array([f, f, CANVAS_W / 2, CANVAS_H / 2])
    rays_lo = x5lens.view_rays(f, step=SEL_STEP)
    R_b_a, t_b_a = np.array(P['x5']['R_b_a']), np.array(P['x5']['t_b_a'])
    size = I['x5_size']
    # X5 motion blur (video): a lens frame much softer than its capture neighbours is dropped
    # Relative to neighbours only (they see the same surface): plain walls have low sharpness but are not blurred.
    # Blurred frames are not dropped, only down-weighted, so they still fill surfaces no sharp view covers.
    blur_rel, blur_wt, blur_x5 = float(cfg.get('blur_rel', 0.5)), float(cfg.get('blur_weight', 0.25)), {}
    fp = common.path(cfg, 'frames.csv')
    rows = list(csv.DictReader(open(fp))) if os.path.isfile(fp) else []
    for k, lens in ((0, 'a'), (1, 'b')):
        sv = np.array([float(r.get(f'sharp_lens{k}') or 'nan') for r in rows])
        for i, r in enumerate(rows):
            nb = np.r_[sv[max(0, i - 5):i], sv[i + 1:i + 6]]
            nb = nb[np.isfinite(nb)]
            if np.isfinite(sv[i]) and len(nb) and sv[i] < blur_rel * np.median(nb):
                blur_x5[(r['name'], lens)] = round(float(sv[i] / np.median(nb)), 3)
    print(f'motion-blurred X5 lens frames down-weighted x{blur_wt} (sharpness < {blur_rel} x median of +-5 '
          f'neighbours): {len(blur_x5)} of {2 * len(rows)}', flush=True)
    reasons, cand = collections.Counter(), []
    for fn, fr in sorted(P['x5']['frames'].items()):
        Ra, ta = cio.qvec_to_R(np.array(fr['q_a'])), np.array(fr['t_a'])
        for lens, (Rl, tl) in (('a', (Ra, ta)), ('b', (R_b_a @ Ra, R_b_a @ ta + t_b_a))):
            m = np.squeeze(cv2.imread(os.path.join(cfg['work'], 'masks', GROUP[lens], os.path.splitext(fn)[0] + '.png'),
                                      cv2.IMREAD_GRAYSCALE))
            m4 = cv2.resize(m, (size // 4, size // 4), interpolation=cv2.INTER_AREA)
            for key in views:
                Rv = x5lens.upright_rotation(Rl, axes[key], down, views[key])
                rl = rays_lo @ Rv.T
                u, v, _ = x5lens.mei_project(rl, fac[lens])
                mv = cv2.remap(m4, ((u + 0.5) / 4 - 0.5).astype(np.float32), ((v + 0.5) / 4 - 0.5).astype(np.float32),
                               cv2.INTER_LINEAR, borderValue=0) > 200
                valid = (u >= 0) & (v >= 0) & mv & x5lens.cell_mask(rl, axes, key, ov)
                if valid.mean() < 0.05:
                    reasons['trained area < 5%'] += 1
                    continue
                c = coverage(scene, bins, Rv.T @ Rl, Rv.T @ tl, K5, valid, 0.5)
                if c is None:
                    reasons['no LiDAR surface'] += 1
                    continue
                c.update(name=f'{GROUP[lens]}_{key}/{fn}', frame=fn, lens=lens, view=key, valid=float(valid.mean()),
                         R_v=Rv.tolist(), wt=blur_wt if (fn, lens) in blur_x5 else 1.0)
                cand.append(c)
    print(f'X5 candidates {len(cand)}; screened out {dict(reasons)}', flush=True)
    common.gate(len(cand) > 0, STAGE, 'no usable X5 view')

    allv = np.unique(np.concatenate([c['vox'] for c in keep + cand]))
    for c in keep + cand:
        c['vi'] = np.searchsorted(allv, c['vox'])
    res_ref = np.median(np.concatenate([c['res'] for c in keep if len(c['res'])]))
    need = np.full(len(allv), 8.0)
    used = np.zeros((len(allv), len(bins)), bool)
    weight = lambda c: (c.get('wt', 1.0) * np.minimum(c['res'] / res_ref, 1.0)
                        * np.where(used[c['vi'], c['dbin']], 0.25, 1.0))

    def take(c):
        need[c['vi']] = np.maximum(need[c['vi']] - weight(c), 0)
        used[c['vi'], c['dbin']] = True
    cover0 = np.zeros(len(allv), bool)
    for c in keep:
        take(c)
        cover0[c['vi']] = True
    gain = lambda c: float(np.minimum(weight(c), need[c['vi']]).sum())
    selected, gains, pool = [], [], set(range(len(cand)))
    cache = {i: gain(cand[i]) for i in pool}
    while pool and len(selected) < max_frames - len(keep):
        while True:
            i = max(pool, key=lambda k: cache[k])
            g = gain(cand[i])
            if g >= cache[i] - 1e-9:
                break
            cache[i] = g
        if gains and g < 0.005 * gains[0]:
            break
        take(cand[i])
        selected.append(i)
        gains.append(g)
        pool.remove(i)
        cache.pop(i)
    cover = cover0.copy()
    for i in selected:
        cover[cand[i]['vi']] = True
    total = len(keep) + len(selected)
    print(f'selected {len(selected)} of {len(cand)} X5 views; LiDAR surface seen: iPhone {100 * cover0.mean():.1f}% -> '
          f'with X5 {100 * cover.mean():.1f}%; {total} frames -> dn-splatter cache ~'
          f'{total * CANVAS_W * CANVAS_H * BYTES_PER_PX / 2 ** 30:.0f} GB', flush=True)
    json.dump(dict(params=dict(f=f, tilt=tilt, overlap_deg=ov, w=CANVAS_W, h=CANVAS_H, down_w=down.tolist()),
                   others=[c['name'] for c in keep], blurry_iphone=blurry,
                   blurry_x5={f'{GROUP[l]}/{n}': v for (n, l), v in sorted(blur_x5.items())},
                   x5=[dict(name=cand[i]['name'], frame=cand[i]['frame'], lens=cand[i]['lens'], view=cand[i]['view'],
                            gain=g, valid=cand[i]['valid'], R_v=cand[i]['R_v']) for i, g in zip(selected, gains)]),
              open(common.path(cfg, 'selection.json'), 'w'), indent=1)
    common.report(cfg, STAGE, dict(iphone=len(keep), x5_views=len(selected), iphone_blurry=len(blurry),
                                   x5_blurry_lens_frames=len(blur_x5),
                                   coverage_iphone_pct=round(100 * cover0.mean(), 1),
                                   coverage_all_pct=round(100 * cover.mean(), 1)))


if __name__ == '__main__':
    main()
