#!/usr/bin/env python3
"""Stage lidar (open3d): LiDAR calibration against the refined model, TSDF mesh, signed mesh check.

1. lidar_cal.json: ratio = LiDAR depth (m) / model depth at iPhone observations of feature points that
   an X5 view also sees, on flat LiDAR pixels; depth curve r(d) and a per-photo factor (clipped +-4%).
2. mesh_final.ply: TSDF of every iPhone depth map with the refined poses, depth / (r(d) s_i),
   person-masked, depth edges dropped.
3. mesh_bad_tris.npy: triangles where nearby SfM points sit off the mesh on one consistent side by
   more than 2 cm. Gates: LiDAR/model scale within 15% of 1 (the model is in ARKit metres); fewer
   than 25% of the triangles flagged.
"""
import json
import os

import cv2
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

import colmap_io as cio
import common

STAGE = 'lidar'
EDGE_REL = 0.03
EDGES = np.array([0.3, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.3, 2.6, 3.0, 3.5, 4.5])
MIN_BIN, MIN_IMG, CLIP = 300, 60, 0.04
VOXEL, SDF_TRUNC, DEPTH_TRUNC_M, MIN_COMPONENT_TRIS = 0.01, 0.04, 5.0, 2000
MIN_TRACK, MAX_ERR, R_LOCAL, MIN_PTS, TOL, FAR, SIGN_AGREE, R_MARK = 4, 1.2, 0.04, 5, 0.02, 0.25, 0.75, 0.03


def load_depth(depths, stem):
    p = os.path.join(depths, f'{stem}_depth_smoothed.bin')
    if not os.path.isfile(p):
        return None
    d = np.fromfile(p, '<f4').reshape(192, 256)
    return np.nan_to_num(np.ascontiguousarray(np.rot90(d, -1)).astype(np.float64), nan=0.0, posinf=0.0, neginf=0.0)


def calibrate(cfg, depths, cams, ims, pts):
    other = np.array([im['id'] for im in ims if not im['name'].startswith('face_iphone/')], np.uint32)
    feat = {int(pid) for pid, p in pts.items() if np.isin(p['track'][:, 0], other).any()}
    smp = []
    for im in ims:
        if not im['name'].startswith('face_iphone/'):
            continue
        name = os.path.basename(im['name'])
        d = load_depth(depths, os.path.splitext(name)[0])
        if d is None:
            continue
        ok = im['pts']['id'] != cio.NO_POINT
        ok[ok] = [int(p) in feat for p in im['pts']['id'][ok]]
        if ok.sum() < 5:
            continue
        h, w = d.shape
        c = cams[im['cam']]
        X = np.array([pts[int(p)]['xyz'] for p in im['pts']['id'][ok]])
        z = (X @ cio.qvec_to_R(im['q']).T + im['t'])[:, 2]
        u = np.round(im['pts']['x'][ok] * w / c['w'] - 0.5).astype(int)
        v = np.round(im['pts']['y'][ok] * h / c['h'] - 0.5).astype(int)
        inb = (u >= 1) & (v >= 1) & (u < w - 1) & (v < h - 1) & (z > 0.1)
        u, v, z = u[inb], v[inb], z[inb]
        patch = np.stack([d[v + dy, u + dx] for dy in (-1, 0, 1) for dx in (-1, 0, 1)], 1)
        dl = d[v, u]
        flat = (patch.max(1) - patch.min(1) < EDGE_REL * dl) & (dl > 0.15)
        smp.append((name, dl[flat], z[flat]))
    d = np.concatenate([s[1] for s in smp])
    z = np.concatenate([s[2] for s in smp])
    common.gate(len(d) >= 2000, STAGE, f'only {len(d)} LiDAR samples on feature points the X5 also sees')
    r = d / z
    centres, meds = [], []
    for lo, hi in zip(EDGES[:-1], EDGES[1:]):
        s = (d >= lo) & (d < hi)
        if s.sum() >= MIN_BIN:
            centres.append(float(np.median(d[s])))
            meds.append(float(np.median(r[s])))
    curve = lambda x: np.interp(x, centres, meds)
    per = {}
    for name, dl, zz in smp:
        q = dl / zz / curve(dl)
        per[name] = float(np.clip(np.median(q), 1 - CLIP, 1 + CLIP)) if len(q) >= MIN_IMG else 1.0
    s_all = np.concatenate([np.full(len(s[1]), per[s[0]]) for s in smp])
    e0, e2 = np.abs(r / np.median(r) - 1), np.abs(r / (curve(d) * s_all) - 1)
    print('LiDAR/model by depth: ' + ', '.join(f'{c:.2f}:{m:.4f}' for c, m in zip(centres, meds)))
    print(f'|ratio - 1| median: one scale {100 * np.median(e0):.2f}% -> calibrated {100 * np.median(e2):.2f}% (n={len(r)})',
          flush=True)
    cal = dict(curve_depth_m=centres, curve_ratio=meds, per_image=per)
    json.dump(cal, open(common.path(cfg, 'lidar_cal.json'), 'w'), indent=1)
    return cal, float(np.median(r)), float(np.median(e2))


def build_mesh(cfg, I, cams, ims, cal):
    vol = o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length=VOXEL, sdf_trunc=SDF_TRUNC, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    used, scale = 0, float(np.median(cal['curve_ratio']))
    for im in sorted(ims, key=lambda i: i['name']):
        if not im['name'].startswith('face_iphone/'):
            continue
        n = os.path.basename(im['name'])
        stem = os.path.splitext(n)[0]
        d = load_depth(I['depths'], stem)
        if d is None:
            continue
        d = d.astype(np.float32)
        rng = cv2.dilate(d, np.ones((3, 3))) - cv2.erode(d, np.ones((3, 3)))
        d[(rng > EDGE_REL * d) | (d < 0.15)] = 0
        m = np.squeeze(cv2.imread(os.path.join(cfg['work'], 'masks', 'face_iphone', stem + '.png'), cv2.IMREAD_GRAYSCALE))
        m = cv2.resize((m > 127).astype(np.float32), (d.shape[1], d.shape[0]), interpolation=cv2.INTER_AREA)
        d[cv2.erode(m, np.ones((3, 3), np.uint8)) < 0.999] = 0
        r = np.interp(d, cal['curve_depth_m'], cal['curve_ratio']).astype(np.float32)
        d = (d / (r * cal['per_image'].get(n, 1.0))).astype(np.float32)
        c = cams[im['cam']]
        fx, fy, cx, cy = c['p'][:4]
        dh, dw = d.shape
        s = dw / c['w']
        rgb = cv2.cvtColor(cv2.resize(cv2.imread(os.path.join(I['iphone_images'], n)), (dw, dh), interpolation=cv2.INTER_AREA),
                           cv2.COLOR_BGR2RGB)
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.ascontiguousarray(rgb)), o3d.geometry.Image(d), depth_scale=1.0,
            depth_trunc=DEPTH_TRUNC_M / scale, convert_rgb_to_intensity=False)
        intr = o3d.camera.PinholeCameraIntrinsic(dw, dh, fx * s, fy * s, cx * s - 0.5, cy * s - 0.5)
        ext = np.eye(4)
        ext[:3, :3], ext[:3, 3] = cio.qvec_to_R(im['q']), im['t']
        vol.integrate(rgbd, intr, ext)
        used += 1
    mesh = vol.extract_triangle_mesh()
    tc, cn, _ = mesh.cluster_connected_triangles()
    tc, cn = np.asarray(tc), np.asarray(cn)
    mesh.remove_triangles_by_mask(cn[tc] < MIN_COMPONENT_TRIS)
    mesh.remove_unreferenced_vertices()
    mesh.compute_triangle_normals()
    o3d.io.write_triangle_mesh(common.path(cfg, 'mesh_final.ply'), mesh)
    print(f'TSDF: {used} LiDAR maps -> {len(mesh.triangles)} triangles', flush=True)
    return mesh


def mesh_check(cfg, ims, pts, mesh):
    centre = {im['id']: cio.centre(im) for im in ims}
    sel = [p for p in pts.values() if len(p['track']) >= MIN_TRACK and p['err'] <= MAX_ERR]
    X = np.array([p['xyz'] for p in sel])
    C = np.array([np.mean([centre[int(i)] for i in p['track'][:, 0]], 0) for p in sel])
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    ans = scene.compute_closest_points(o3d.core.Tensor(X.astype(np.float32)))
    cp = ans['points'].numpy().astype(np.float64)
    n = np.asarray(mesh.triangle_normals)[ans['primitive_ids'].numpy()]
    n *= np.sign(((C - cp) * n).sum(1))[:, None]
    s = ((X - cp) * n).sum(1)
    med, agree = np.full(len(X), np.nan), np.zeros(len(X))
    for i, nb in enumerate(cKDTree(X).query_ball_point(X, R_LOCAL)):
        if len(nb) >= MIN_PTS:
            med[i] = np.median(s[nb])
            agree[i] = np.mean(np.sign(s[nb]) == np.sign(med[i]))
    ev = np.isfinite(med) & (np.abs(np.nan_to_num(med)) < FAR)
    bad = ev & (np.abs(np.nan_to_num(med)) > TOL) & (agree >= SIGN_AGREE)
    T = np.asarray(mesh.triangles)
    flag = np.zeros(len(T), bool)
    for idx in cKDTree(np.asarray(mesh.vertices)[T].mean(1)).query_ball_point(cp[bad], R_MARK):
        flag[idx] = True
    np.save(common.path(cfg, 'mesh_bad_tris.npy'), flag)
    near = np.linalg.norm(X - cp, axis=1) < FAR
    print(f'SfM points {len(X)}: signed offset to the mesh median {100 * np.median(s[near]):+.2f} cm; '
          f'bad triangles {100 * flag.mean():.1f}%', flush=True)
    return float(flag.mean())


def main():
    cfg = common.work_arg()
    I = common.inputs(cfg)
    cams, ims, pts = cio.read_model(common.path(cfg, 'ba', 'final', '.'))
    cal, scale, err = calibrate(cfg, I['depths'], cams, ims, pts)
    common.gate(0.85 < scale < 1.15, STAGE, f'LiDAR/model depth ratio {scale:.3f}: the model is not in metres')
    mesh = build_mesh(cfg, I, cams, ims, cal)
    bad = mesh_check(cfg, ims, pts, mesh)
    common.gate(bad < 0.25, STAGE, f'{100 * bad:.0f}% of the mesh disagrees with the SfM points')
    common.report(cfg, STAGE, dict(lidar_scale=round(scale, 4), calibrated_err_pct=round(100 * err, 2),
                                   triangles=len(mesh.triangles), bad_tris_pct=round(100 * bad, 1)))


if __name__ == '__main__':
    main()
