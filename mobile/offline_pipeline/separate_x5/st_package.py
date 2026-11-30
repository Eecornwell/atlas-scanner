#!/usr/bin/env python3
"""Stage package (open3d): the training zip, written straight to out_zip (no view images on disk).

Frames on one 1440x1920 PINHOLE canvas, JPEG quality jpeg_quality:
  iPhone photos as recorded (the colour reference), person masks.
  X5 views rendered again from the fisheye frames (views.render), colour model applied (gains,
  per-frame exposure, vignetting, soft highlight knee); masks from the views stage.
masks/<g>/<stem>.png plus a copy named like the image; masked pixels keep real content.
depth/<g>/<stem>.png: LiDAR-mesh ray cast, uint16 mm (x1000 model metres), 720x960, 0 outside the mask
  and where the first hit is a triangle the signed SfM check flagged.
sparse/0 (binary): refined poses; SfM points with their observations moved to the output frames (X5
  keypoints to the upright view whose cell holds the ray); LiDAR points on a 2 cm grid.
Gate: every image has its mask and depth; the zip tests clean.
"""
import collections
import json
import os
import time
import zipfile

import cv2
import numpy as np
import open3d as o3d

import color_apply as CA
import colmap_io as cio
import common
import views as V
import x5lens

STAGE = 'package'
W, H = V.W, V.H
DEPTH_W, DEPTH_H = 720, 960
MIN_COS, HOLE_REL = 0.15, 1.15


def raycast(scene, R, t, K, w, h, bad=None):
    fx, fy, cx, cy = K
    j, i = np.meshgrid((np.arange(w) + 0.5) * W / w, (np.arange(h) + 0.5) * H / h)
    d = np.stack([(j - cx) / fx, (i - cy) / fy, np.ones_like(j)], -1).reshape(-1, 3) @ R
    o = -R.T @ t
    ans = scene.cast_rays(o3d.core.Tensor(np.hstack([np.broadcast_to(o, d.shape), d]).astype(np.float32)))
    z = ans['t_hit'].numpy()
    n = ans['primitive_normals'].numpy()
    cosang = np.abs((n * d).sum(1)) / np.linalg.norm(d, axis=1)
    hit = np.isfinite(z)
    if bad is not None:
        hit &= ~bad[np.where(hit, ans['primitive_ids'].numpy(), 0)]
    z[~hit | (cosang < MIN_COS)] = 0
    z = z.reshape(h, w).astype(np.float32)
    near = cv2.erode(np.where(z > 0, z, 1e6).astype(np.float32), np.ones((9, 9), np.uint8))
    z[z > HOLE_REL * near] = 0
    return z


def lidar_points(mesh, scene, out, bad_tris, masks_final, voxel=0.02):
    T = np.asarray(mesh.triangles)
    vbad = np.zeros(len(mesh.vertices), bool)
    vbad[T[bad_tris].ravel()] = True
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(mesh.vertices)[~vbad]))
    pc.colors = o3d.utility.Vector3dVector(np.asarray(mesh.vertex_colors)[~vbad])
    pc = pc.voxel_down_sample(voxel)
    X = np.asarray(pc.points)
    rgb = (np.asarray(pc.colors) * 255).round().astype(np.uint8)
    best, who, uv = np.zeros(len(X)), np.full(len(X), -1), np.zeros((len(X), 2))
    for k, o in enumerate(out):
        fx, fy, cx, cy = o['K']
        Pc = X @ o['R'].T + o['t']
        z = Pc[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u, v = fx * Pc[:, 0] / z + cx, fy * Pc[:, 1] / z + cy
        ii = np.flatnonzero((z > 0.1) & (u >= 0) & (v >= 0) & (u < W) & (v < H))
        if not len(ii):
            continue
        zd = raycast(scene, o['R'], o['t'], o['K'], 180, 240)
        zz = zd[(v[ii] * 240 / H).astype(int), (u[ii] * 180 / W).astype(int)]
        inm = masks_final[o['name']][(v[ii] / 4).astype(int), (u[ii] / 4).astype(int)] > 0
        ii = ii[(zz > 0) & (np.abs(z[ii] - zz) < 0.03 * zz + 0.01) & inm]
        score = fx / z[ii] * (2.0 if o['kind'] == 'iphone' else 1.0)
        upd = score > best[ii]
        ii = ii[upd]
        best[ii], who[ii] = score[upd], k
        uv[ii] = np.stack([u[ii], v[ii]], 1)
    keep = who >= 0
    return X[keep], rgb[keep], who[keep], uv[keep]


def main():
    cfg = common.work_arg()
    I = common.inputs(cfg)
    fac = json.load(open(common.path(cfg, 'lens_factory.json')))
    S = json.load(open(common.path(cfg, 'selection.json')))
    P = json.load(open(common.path(cfg, 'poses_ba.json')))
    CA.set_model(common.path(cfg, 'color_model.json'))
    f = S['params']['f']
    axes = x5lens.view_axes(S['params']['tilt'])
    views2, f2 = x5lens.view_set(P['ba']['tilt']), P['ba']['f']
    cams, ims, pts = cio.read_model(common.path(cfg, 'ba', 'final', '.'))
    by = {im['name']: im for im in ims}
    mesh = o3d.io.read_triangle_mesh(common.path(cfg, 'mesh_final.ply'))
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    bad_tris = np.load(common.path(cfg, 'mesh_bad_tris.npy'))
    iph_cam = cams[by[S['others'][0]]['cam']]
    out_cams = {1: dict(model='PINHOLE', w=W, h=H, p=np.asarray(iph_cam['p'], float)[:4]),
                2: dict(model='PINHOLE', w=W, h=H, p=np.array([f, f, W / 2, H / 2]))}
    out = []
    for n in S['others']:
        im = by[n]
        out.append(dict(name=n, kind='iphone', R=cio.qvec_to_R(im['q']), t=im['t'], cam=1))
    for v in S['x5']:
        R, t = V.view_pose(P, v)
        out.append(dict(name=v['name'], kind='x5', R=R, t=t, cam=2, frame=v['frame'], lens=v['lens'], view=v['view'],
                        R_v=np.array(v['R_v'])))
    out.sort(key=lambda o: o['name'])
    for k, o in enumerate(out):
        o['id'], o['K'] = k + 1, out_cams[o['cam']]['p']
    view_of = {(o['frame'], o['lens'], o['view']): k for k, o in enumerate(out) if o['kind'] == 'x5'}
    order = sorted(range(len(out)), key=lambda k: (out[k]['kind'] != 'iphone', out[k].get('frame', ''), out[k]['name']))

    tmp = cfg['out_zip'] + '.part'
    os.makedirs(os.path.dirname(tmp), exist_ok=True)
    zf = zipfile.ZipFile(tmp, 'w', zipfile.ZIP_STORED, allowZip64=True)
    q = int(cfg['jpeg_quality'])
    cover, trained, clip = collections.defaultdict(list), collections.defaultdict(list), collections.defaultdict(list)
    masks_final, small, imgs, cur, t0 = {}, {}, None, None, time.time()
    for n, k in enumerate(order):
        o = out[k]
        g, fn = o['name'].split('/')
        stem = os.path.splitext(fn)[0]
        if o['kind'] == 'iphone':
            img = cv2.imread(os.path.join(I['iphone_images'], fn))
            mask = np.squeeze(cv2.imread(os.path.join(cfg['work'], 'masks', g, stem + '.png'), cv2.IMREAD_GRAYSCALE))
            grp = 'iphone'
        else:
            if cur != o['frame']:
                imgs = {L: cv2.imread(os.path.join(common.x5_dir(cfg, V.GROUP[L]), o['frame'])) for L in ('a', 'b')}
                cur = o['frame']
            raw = V.render(imgs, fac, o['lens'], o['R_v'], f)[0]
            img = CA.apply(raw, 'x5_' + o['lens'], fn + '|x5_' + o['lens'], CA.x5_theta(o['R_v'], f, W, H))
            mask = np.squeeze(cv2.imread(common.path(cfg, 'masks_views', g, stem + '.png'), cv2.IMREAD_GRAYSCALE))
            grp = 'x5 lens ' + o['lens']
        common.gate(img is not None and mask is not None and img.shape[:2] == (H, W) and mask.shape == (H, W), STAGE,
                    f'{o["name"]}: image or mask missing or the wrong size')
        mask = np.where(mask > 127, 255, 0).astype(np.uint8)
        trained[grp].append(float((mask > 0).mean()))
        clip[grp].append(float((img.max(2)[mask > 0] >= 255).mean()) if (mask > 0).any() else 0.0)
        masks_final[o['name']] = cv2.resize(mask, (W // 4, H // 4), interpolation=cv2.INTER_NEAREST)
        small[o['name']] = cv2.resize(img, (W // 4, H // 4), interpolation=cv2.INTER_AREA)
        dep = raycast(scene, o['R'], o['t'], o['K'], DEPTH_W, DEPTH_H, bad_tris)
        m_lo = cv2.resize((mask > 127).astype(np.float32), (DEPTH_W, DEPTH_H), interpolation=cv2.INTER_AREA) > 0.999
        dep[~m_lo | (dep < 0.1)] = 0
        cover[grp].append((dep > 0).sum() / max(m_lo.sum(), 1))
        mb = cv2.imencode('.png', mask)[1].tobytes()
        zf.writestr(f'images/{g}/{fn}', cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, q])[1].tobytes())
        zf.writestr(f'masks/{g}/{stem}.png', mb)
        zf.writestr(f'masks/{g}/{fn}', mb)
        zf.writestr(f'depth/{g}/{stem}.png', cv2.imencode('.png', np.clip(dep * 1000, 0, 65535).astype(np.uint16))[1].tobytes())
        if (n + 1) % 100 == 0:
            print(f'  {n + 1}/{len(out)} frames ({time.time() - t0:.0f} s)', flush=True)
    for grp in sorted(cover):
        print(f'{grp}: {len(cover[grp])} frames; trained area median {100 * np.median(trained[grp]):.0f}%; depth on trained '
              f'pixels median {100 * np.median(cover[grp]):.0f}% (p10 {100 * np.percentile(cover[grp], 10):.0f}%); trained '
              f'pixels at 255 p90 {100 * np.percentile(clip[grp], 90):.2f}%', flush=True)

    img_by_old = {im['id']: im for im in ims}
    out_by_name = {o['name']: k for k, o in enumerate(out)}
    obs = collections.defaultdict(list)
    kept, moved, lost = {}, 0, 0
    for pid, p in pts.items():
        targets = []
        for iid, idx in p['track']:
            old = img_by_old[int(iid)]
            g, fn = old['name'].split('/')
            x, y = float(old['pts']['x'][idx]), float(old['pts']['y'][idx])
            if g == 'face_iphone':
                if old['name'] in out_by_name:
                    targets.append((out_by_name[old['name']], x, y))
                continue
            lens = 'a' if g.startswith('x5_lens0') else 'b'
            r = views2[g.rsplit('_', 1)[1]] @ np.array([(x - W / 2) / f2, (y - H / 2) / f2, 1.0])
            r /= np.linalg.norm(r)
            key = max(axes, key=lambda kk: r @ axes[kk])
            k = view_of.get((fn, lens, key))
            if k is None:
                lost += 1
                continue
            d = out[k]['R_v'].T @ r
            if d[2] <= 0.05:
                lost += 1
                continue
            targets.append((k, f * d[0] / d[2] + W / 2, f * d[1] / d[2] + H / 2))
            moved += 1
        good, seen = [], set()
        for k, x, y in targets:
            if k in seen or not (0 <= x < W and 0 <= y < H):
                continue
            if masks_final[out[k]['name']][min(int(y / 4), H // 4 - 1), min(int(x / 4), W // 4 - 1)] == 0:
                continue
            seen.add(k)
            good.append((k, x, y))
        if len(good) >= 2:
            cols = [small[out[k]['name']][min(int(y / 4), H // 4 - 1), min(int(x / 4), W // 4 - 1)] for k, x, y in good]
            kept[pid] = dict(p, rgb=np.median(np.array(cols, float), 0)[::-1].round().astype(np.uint8))
            for k, x, y in good:
                obs[k].append((x, y, pid))
    print(f'X5 observations moved to the output views: {moved}; in views not in the zip: {lost}', flush=True)
    Xl, rgbl, who, uvl = lidar_points(mesh, scene, out, bad_tris, masks_final)
    nxt = max(kept) + 1
    for k in range(len(Xl)):
        obs[int(who[k])].append((float(uvl[k][0]), float(uvl[k][1]), nxt + k))
    out_ims, track = [], collections.defaultdict(list)
    for k, o in enumerate(out):
        lst = obs.get(k, [])
        p2 = np.zeros(len(lst), cio.PT2D)
        if lst:
            p2['x'], p2['y'], p2['id'] = zip(*lst)
        out_ims.append(dict(id=o['id'], q=cio.R_to_qvec(o['R']), t=o['t'], cam=o['cam'], name=o['name'], pts=p2))
        for j, (_, _, pid) in enumerate(lst):
            track[pid].append((o['id'], j))
    out_pts = {pid: dict(xyz=p['xyz'], rgb=p['rgb'], err=p['err'], track=np.array(track[pid], '<u4'))
               for pid, p in kept.items()}
    for k in range(len(Xl)):
        out_pts[nxt + k] = dict(xyz=Xl[k], rgb=rgbl[k], err=0.0, track=np.array(track[nxt + k], '<u4'))
    cio.verify(out_cams, out_ims, out_pts)
    md = common.path(cfg, 'package_model', '.')
    cio.write_model(md, out_cams, out_ims, out_pts)
    for fn in ('cameras.bin', 'images.bin', 'points3D.bin'):
        zf.write(os.path.join(md, fn), f'sparse/0/{fn}')
    zf.close()
    with zipfile.ZipFile(tmp) as z:
        common.gate(z.testzip() is None, STAGE, 'zip CRC test failed')
        nm = z.namelist()
        n_img = sum(x.startswith('images/') for x in nm)
        n_dep = sum(x.startswith('depth/') for x in nm)
        common.gate(n_img == n_dep == len(out_ims), STAGE, f'{n_img} images, {n_dep} depth maps, {len(out_ims)} model images')
    if os.path.exists(cfg['out_zip']):
        os.remove(cfg['out_zip'])
    os.rename(tmp, cfg['out_zip'])
    common.report(cfg, STAGE, dict(zip=cfg['out_zip'], mb=round(os.path.getsize(cfg['out_zip']) / 2 ** 20),
                                   frames=len(out_ims), sfm_points=len(kept), lidar_points=len(Xl)))


if __name__ == '__main__':
    main()
