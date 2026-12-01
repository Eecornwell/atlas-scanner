#!/usr/bin/env python3
"""Stage views (open3d + YOLO): render every selected X5 view in memory, write its training mask and
colour samples (no view images on disk; package renders them again).

mask = base mask (lens field, fisheye mask, exclusive cell) AND NOT person, where person is
yolo11x-seg class 0 on the upright view (plus a 180-degree pass: the operator often sits at the view
edge upside down relative to the scene), dilated 20 px. The fisheye person masks miss people squeezed
at the lens edge; on upright views they are found.
Writes masks_views/<g>/<stem>.png, samples_views/<g>/<stem>.npz, check_views.jpg (views with the most
person area). Resumable per view; masks_views/.inputs records what the outputs were made from, and the
stage clears both folders when that changed (selection, poses, masks, X5 frames, mesh, weights, code).
"""
import collections
import json
import os
import time

import cv2
import numpy as np
import open3d as o3d
from ultralytics import YOLO

import colorfit
import common
import views as V

STAGE = 'views'


def main():
    cfg = common.work_arg()
    fac = json.load(open(common.path(cfg, 'lens_factory.json')))
    S = json.load(open(common.path(cfg, 'selection.json')))
    P = json.load(open(common.path(cfg, 'poses_ba.json')))
    f, tilt, ov = S['params']['f'], S['params']['tilt'], S['params']['overlap_deg']
    weights = common.yolo_weights(cfg)
    # Resume is per view file, so outputs made from other inputs would be kept silently: start over when the
    # selection, poses, lens model, fisheye masks, X5 frames (raw or denoised), mesh, weights or code changed.
    src = [common.x5_dir(cfg, V.GROUP[L]) for L in ('a', 'b')]
    made_from = [os.path.join(os.path.dirname(src[0]), 'tdn.inputs'), os.path.join(cfg['work'], 'images', 'frames.inputs')]
    fp = common.fingerprint(cfg, files=['selection.json', 'poses_ba.json', 'lens_factory.json', 'mesh_final.ply',
                                        os.path.join('stages', 'masks.json')],
                            code=('st_views.py', 'views.py', 'colorfit.py', 'x5lens.py'),
                            extra=(*src, *(open(m).read().strip() if os.path.isfile(m) else '' for m in made_from),
                                   common.file_sig(weights)))
    marker = os.path.join(cfg['work'], 'masks_views', '.inputs')
    if not common.cache_ok(marker, fp):
        print('view masks and colour samples are missing or were made from other inputs: rendering every view', flush=True)
        common.cache_reset(marker, fp, dirs=[os.path.join(cfg['work'], d) for d in ('masks_views', 'samples_views')])
    model = YOLO(weights)
    kern = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (41, 41))
    mesh = o3d.io.read_triangle_mesh(common.path(cfg, 'mesh_final.ply'))
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    X, N = colorfit.mesh_points(mesh)
    K = np.array([f, f, V.W / 2, V.H / 2])
    by_frame = collections.defaultdict(list)
    for v in S['x5']:
        by_frame[v['frame']].append(v)
    rows, t0, n = [], time.time(), 0
    for fn, vs in sorted(by_frame.items()):
        stem = os.path.splitext(fn)[0]
        todo = [v for v in vs if not (os.path.isfile(common.path(cfg, 'masks_views', v['name'].split('/')[0], stem + '.png'))
                                      and os.path.isfile(common.path(cfg, 'samples_views', v['name'].split('/')[0], stem + '.npz')))]
        n += len(vs) - len(todo)
        if not todo:
            continue
        imgs = {L: cv2.imread(os.path.join(common.x5_dir(cfg, V.GROUP[L]), fn)) for L in ('a', 'b')}
        fm = {L: np.squeeze(cv2.imread(os.path.join(cfg['work'], 'masks', V.GROUP[L], stem + '.png'), cv2.IMREAD_GRAYSCALE))
              for L in ('a', 'b')}
        for v in todo:
            g = v['name'].split('/')[0]
            R_v = np.array(v['R_v'])
            img, rays, u1, v1, inside = V.render(imgs, fac, v['lens'], R_v, f)
            base = V.base_mask(fm[v['lens']], u1, v1, inside, rays, tilt, v['view'], ov)
            person = np.zeros(img.shape[:2], np.uint8)
            for rot in (None, cv2.ROTATE_180):
                x = img if rot is None else cv2.rotate(img, rot)
                r = model.predict(x, imgsz=1280, classes=[0], conf=0.2, retina_masks=True, verbose=False)[0]
                if r.masks is not None:
                    m = (r.masks.data.cpu().numpy() > 0.5).any(0).astype(np.uint8)
                    person |= m if rot is None else cv2.rotate(m, cv2.ROTATE_180)
            person = cv2.dilate(person, kern) > 0
            mask = base & ~person
            cv2.imwrite(common.path(cfg, 'masks_views', g, stem + '.png'), np.where(mask, 255, 0).astype(np.uint8))
            R, t = V.view_pose(P, v)
            pid, col, th = colorfit.sample(scene, X, N, R, t, K, img, mask, R_v)
            np.savez(common.path(cfg, 'samples_views', g, stem + '.npz'), pid=pid, c=col, th=th)
            vis = np.where(mask[..., None], img, (img * 0.3).astype(np.uint8))
            vis[person] = (0.4 * vis[person] + np.array([0, 0, 150])).astype(np.uint8)   # removed people in red
            rows.append((float((base & person).mean()), v['name'], float(mask.mean()),
                         cv2.resize(vis, (240, 320), interpolation=cv2.INTER_AREA)))
            rows.sort(key=lambda r: -r[0])
            rows = rows[:8]
            n += 1
        if n % 50 < len(vs):
            print(f'  {n}/{len(S["x5"])} views ({time.time() - t0:.0f} s)', flush=True)
    if rows:
        tiles = [r[3].copy() for r in rows]
        for tl, r in zip(tiles, rows):
            cv2.putText(tl, f'{r[1][:22]} -{100 * r[0]:.1f}%', (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        cv2.imwrite(common.path(cfg, 'check_views.jpg'), np.hstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 88])
    areas = [float((cv2.imread(common.path(cfg, 'masks_views', v['name'].split('/')[0],
                                           os.path.splitext(v['frame'])[0] + '.png'), cv2.IMREAD_GRAYSCALE) > 0).mean())
             for v in S['x5']]
    common.report(cfg, STAGE, dict(views=len(S['x5']), trained_area_median=round(float(np.median(areas)), 3),
                                   most_person_removed_pct=round(100 * rows[0][0], 2) if rows else 0))


if __name__ == '__main__':
    main()
