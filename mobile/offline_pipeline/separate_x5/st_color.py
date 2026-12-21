#!/usr/bin/env python3
"""Stage color (open3d): fit the X5 -> iPhone colour model -> color_model.json (applied in package).

X5 samples come from the views stage; iPhone samples are taken here from the photos. Fitted on half the
points, scored on the other half (8-bit sRGB, mean over channels of the median absolute error), then
refitted on all. Gate: the model does not make the held-out error worse.
"""
import glob
import json
import os

import cv2
import numpy as np
import open3d as o3d

import colmap_io as cio
import colorfit
import common

STAGE = 'color'


def main():
    cfg = common.work_arg()
    I = common.inputs(cfg)
    S = json.load(open(common.path(cfg, 'selection.json')))
    cams, ims, _ = cio.read_model(common.path(cfg, 'ba', 'final', '.'))
    by = {im['name']: im for im in ims}
    mesh = o3d.io.read_triangle_mesh(common.path(cfg, 'mesh_final.ply'))
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    X, N = colorfit.mesh_points(mesh)
    rows = dict(pid=[], c=[], th=[], grp=[], img=[])

    def add(pid, c, th, grp, key):
        rows['pid'].append(pid)
        rows['c'].append(c)
        rows['th'].append(th)
        rows['grp'].append(np.array([grp] * len(pid), object))
        rows['img'].append(np.array([key] * len(pid), object))

    for n in S['others']:
        im = by[n]
        img = cv2.imread(os.path.join(I['iphone_images'], os.path.basename(n)))
        m = np.squeeze(cv2.imread(os.path.join(cfg['work'], 'masks', 'face_iphone',
                                               os.path.splitext(os.path.basename(n))[0] + '.png'), cv2.IMREAD_GRAYSCALE)) > 127
        pid, c, th = colorfit.sample(scene, X, N, cio.qvec_to_R(im['q']), im['t'], np.asarray(cams[im['cam']]['p'][:4], float),
                                     img, m)
        add(pid, c, th, 'iphone', n)
    for v in S['x5']:
        g, fn = v['name'].split('/')
        z = np.load(common.path(cfg, 'samples_views', g, os.path.splitext(fn)[0] + '.npz'))
        grp = 'x5_' + v['lens']
        add(z['pid'], z['c'], z['th'], grp, fn + '|' + grp)
    D = {k: np.concatenate(v) for k, v in rows.items()}
    groups = ['x5_a', 'x5_b']
    print('samples: ' + ', '.join(f'{g} {int((D["grp"] == g).sum())}' for g in ['iphone'] + groups), flush=True)
    pu = np.unique(D['pid'])
    train = (np.random.RandomState(0).rand(len(pu)) < 0.5)[np.searchsorted(pu, D['pid'])]
    best = {}
    for full_M in (False, True):
        m, gains = colorfit.fit(D, train, groups, full_M)
        sc = colorfit.score(D, ~train, m, gains)
        for g, (e0, e1, n) in sc.items():
            off = np.abs(m[g]['M'] - np.diag(np.diag(m[g]['M']))).max()
            print(f'  {g} {"3x3" if full_M else "diag"}: held-out error {e0:.1f} -> {e1:.1f} (n={n}, cross terms {off:.2f})')
            if full_M and off > 0.25:
                continue
            if g not in best or e1 < best[g][1] - (1.0 if full_M else 0):
                best[g] = (full_M, e1, e0)
    allp = np.ones(len(D['c']), bool)
    out, gains_all = {}, {}
    for g in groups:
        m, gn = colorfit.fit(D, allp, [g], best[g][0])
        out[g] = dict(M=m[g]['M'].tolist(), V=m[g]['V'].tolist(), type='3x3' if best[g][0] else 'diag',
                      heldout_8bit_before=best[g][2], heldout_8bit_after=best[g][1])
        gains_all.update({k: val for k, val in gn.items() if k.endswith('|' + g)})
        common.gate(best[g][1] <= best[g][2] + 0.5, STAGE, f'{g}: colour model makes the held-out error worse '
                    f'({best[g][2]:.1f} -> {best[g][1]:.1f})')
    json.dump(dict(groups=out, gain=gains_all, knee=0.85,
                   note='pred_lin = gain[img] * M @ c_lin / V(theta); soft knee above 0.85 sRGB; iPhone unchanged'),
              open(common.path(cfg, 'color_model.json'), 'w'), indent=1)
    gx = np.array(list(gains_all.values()))
    common.report(cfg, STAGE, dict(**{f'{g}_before': round(out[g]['heldout_8bit_before'], 1) for g in groups},
                                   **{f'{g}_after': round(out[g]['heldout_8bit_after'], 1) for g in groups},
                                   exposure_p10=round(float(np.percentile(gx, 10)), 3),
                                   exposure_p90=round(float(np.percentile(gx, 90)), 3)))


if __name__ == '__main__':
    main()
