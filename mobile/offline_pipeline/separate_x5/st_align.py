#!/usr/bin/env python3
"""Stage align: similarity-align the COLMAP model to the ARKit iPhone camera centres (metres).

Robust Umeyama on the iPhone centres (refit without centres > outlier_m off). iPhone images still
> outlier_m off are dropped with their observations; points left with < 2 are dropped.
Writes <work>/aligned/0. Gates: registered iPhone share >= min_iphone_registered, registered X5 lens
images >= min_x5_registered, median iPhone-ARKit centre offset <= max_arkit_offset_m.
"""
import collections
import json

import numpy as np

import colmap_io as cio
import common

STAGE = 'align'


def umeyama(a, b):
    ma, mb = a.mean(0), b.mean(0)
    A, B = a - ma, b - mb
    U, S, Vt = np.linalg.svd(B.T @ A)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ D @ Vt
    return (S * np.diag(D)).sum() / (A ** 2).sum(), R, mb - (S * np.diag(D)).sum() / (A ** 2).sum() * R @ ma


def main():
    cfg = common.work_arg()
    I = common.inputs(cfg)
    rep = json.load(open(common.path(cfg, 'stages', 'colmap.json')))
    cams, ims, pts = cio.read_model(rep['model'])
    _, ark, _ = cio.read_model(I['arkit_model'])
    ref = {im['name']: cio.centre(im) for im in ark}
    out_m = float(cfg.get('outlier_m', 0.15))
    ip = [im for im in ims if im['name'] in ref]
    common.gate(len(ip) >= 10, STAGE, f'only {len(ip)} iPhone images registered')
    a = np.array([cio.centre(im) for im in ip])
    b = np.array([ref[im['name']] for im in ip])
    keep = np.ones(len(a), bool)
    for _ in range(10):
        s, R, t = umeyama(a[keep], b[keep])
        err = np.linalg.norm(s * a @ R.T + t - b, axis=1)
        new = err < out_m
        if (new == keep).all():
            break
        keep = new
    bad = {im['id'] for im, e in zip(ip, err) if e >= out_m}
    print(f'similarity: scale {s:.5f}, inliers {keep.sum()}/{len(keep)}; iPhone vs ARKit median {100 * np.median(err[keep]):.1f} cm, '
          f'p90 {100 * np.percentile(err[keep], 90):.1f} cm; dropped {len(bad)}', flush=True)
    out_ims = []
    for im in ims:
        if im['id'] in bad:
            continue
        Rn = cio.qvec_to_R(im['q']) @ R.T
        im['q'], im['t'] = cio.R_to_qvec(Rn), s * im['t'] - Rn @ t
        out_ims.append(im)
    by_id = {im['id']: im for im in out_ims}
    out_pts = {}
    for pid, p in pts.items():
        tr = np.array([r for r in p['track'] if int(r[0]) in by_id], '<u4').reshape(-1, 2)
        if len(tr) >= 2:
            p['track'], p['xyz'] = tr, s * R @ p['xyz'] + t
            out_pts[pid] = p
        else:
            for iid, idx in tr:
                by_id[int(iid)]['pts']['id'][int(idx)] = cio.NO_POINT
    for im in out_ims:   # observations of dropped points
        ok = im['pts']['id'] != cio.NO_POINT
        gone = ok & ~np.isin(im['pts']['id'], np.array(list(out_pts), np.uint64))
        im['pts']['id'][gone] = cio.NO_POINT
    cio.verify(cams, out_ims, out_pts)
    dst = common.path(cfg, 'aligned', '0', '.')
    cio.write_model(dst, cams, out_ims, out_pts)
    reg = collections.Counter(im['name'].split('/')[0] for im in out_ims)
    n_iph = len(ref)
    n_x5 = 2 * len(I['x5_frames'])
    f_iph, f_x5 = reg['face_iphone'] / n_iph, (reg['x5_lens0'] + reg['x5_lens1']) / n_x5
    off = float(np.median(err[keep]))
    print(f'registered: iPhone {reg["face_iphone"]}/{n_iph}, X5 lens 0 {reg["x5_lens0"]}, lens 1 {reg["x5_lens1"]} '
          f'of {len(I["x5_frames"])} frames', flush=True)
    common.gate(f_iph >= float(cfg['min_iphone_registered']), STAGE, f'only {100 * f_iph:.0f}% of the iPhone photos registered')
    common.gate(f_x5 >= float(cfg['min_x5_registered']), STAGE,
                f'only {100 * f_x5:.0f}% of the X5 lens images registered; more matching (matching=exhaustive or a '
                f'larger x5_window) may help')
    common.gate(off <= float(cfg['max_arkit_offset_m']), STAGE,
                f'iPhone centres are {100 * off:.1f} cm from ARKit (median): the model is probably broken')
    common.report(cfg, STAGE, dict(scale=round(float(s), 5), arkit_offset_cm=round(100 * off, 2),
                                   iphone_registered=f'{reg["face_iphone"]}/{n_iph}',
                                   x5_registered=f'{reg["x5_lens0"] + reg["x5_lens1"]}/{n_x5}', points=len(out_pts)))


if __name__ == '__main__':
    main()
