#!/usr/bin/env python3
"""Stage rig: X5 frame poses with the factory rig, then a rig bundle adjustment (pycolmap >= 4.2).

1. Per X5 frame: one rig pose (lens a) fitted on both lenses' observations of the aligned model with
   the factory Mei model and the factory lens b-from-a (translation in metres: the model is in ARKit
   metres). Seeded from lens a's mapper pose (or lens b's). Frames with neither lens registered are left out.
2. BA: each X5 keypoint is unprojected with the factory model and moved to the pinhole view
   (x5lens.view_set(50 deg), f 800) whose axis is nearest the ray. X5 rig: frame = lens a, sensors =
   lens x view, fixed. Constant: X5 intrinsics (factory). Free: iPhone poses, one isotropic iPhone focal
   (SIMPLE_PINHOLE, principal point fixed), X5 frames, points. Gauge: two frames; afterwards the model is
   moved back onto the ARKit centres by a similarity. Cauchy loss (a loose first pass, then 1 px);
   observations > 2 px or < 1.5 deg dropped; repeated.
   Why the iPhone is refined here: the mapper refines fx and fy of every camera separately. A stretch of
   the model along the world vertical is then almost free (every camera's image y axis is near the
   vertical, so each fy absorbs it). On bathroom 'after' it drifted to fy/fx 1.0115 and bent the model;
   with that camera and those poses held constant, the factory X5 model could not fit (lens b 20 px).
Writes <work>/ba/final (iPhone camera written as PINHOLE fx = fy) and poses_ba.json.
3. Independent check (quality.x5_vs_iphone): the raw X5 keypoints against points triangulated from the iPhone
   alone. The BA drops observations that disagree, so its own errors can look fine on a bent model.
   Bathroom 'after': lens a 1.9, lens b 2.5 fisheye px (median per frame); the bent model had lens b at 6.8.
Gates: X5 and iPhone median reprojection <= max_ba_error_px; iPhone focal within 5% of ARKit; iPhone centres
within max_arkit_offset_m; independent check <= max_x5_check_px for each lens with >= 20 frames to check.
"""
import collections
import json
import os
import shutil
import time

import numpy as np
import pycolmap
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import colmap_io as cio
import common
import quality
import x5lens
from st_align import umeyama

STAGE = 'rig'
F, TILT = 800.0, 50.0
W, H = x5lens.VIEW_W, x5lens.VIEW_H
LENS_OF = {'x5_lens0': 'a', 'x5_lens1': 'b'}


def obs(im, pts):
    ok = im['pts']['id'] != cio.NO_POINT
    X = np.array([pts[int(p)]['xyz'] for p in im['pts']['id'][ok]]).reshape(-1, 3)
    uv = np.stack([im['pts']['x'][ok], im['pts']['y'][ok]], 1) - 0.5
    return X, uv


def lens_residual(R, t, X, uv, L):
    u, v, _ = x5lens.mei_project(X @ R.T + t, L)
    e = np.stack([u - uv[:, 0], v - uv[:, 1]], 1)
    e[u < 0] = 50.0
    return e.ravel()


def fit_frame(parts, seed, fac, R_b_a, t_b_a):
    def res(x):
        R = Rotation.from_rotvec(x[:3]).as_matrix()
        out = []
        for L, (X, uv) in parts.items():
            RL, tL = (R, x[3:]) if L == 'a' else (R_b_a @ R, R_b_a @ x[3:] + t_b_a)
            out.append(lens_residual(RL, tL, X, uv, fac[L]))
        return np.concatenate(out)
    r = least_squares(res, np.r_[Rotation.from_matrix(seed[0]).as_rotvec(), seed[1]], loss='cauchy', f_scale=1.0,
                      x_scale='jac', max_nfev=300)
    return Rotation.from_rotvec(r.x[:3]).as_matrix(), r.x[3:], np.hypot(*r.fun.reshape(-1, 2).T)


def mei_unproject(u, v, L, iters=12):
    xd, yd = (u - L['cx']) / L['fx'], (v - L['cy']) / L['fy']
    c = L['d']
    mx, my = xd.copy(), yd.copy()
    for _ in range(iters):
        r2 = mx * mx + my * my
        Rr = 1 + r2 * (c[0] + r2 * (c[1] + r2 * (c[2] + r2 * (c[3] + r2 * c[4]))))
        ta, tb = c[5] + c[7] * r2, c[6] + c[8] * r2
        dx = (r2 + 2 * mx * mx) * ta + 2 * mx * my * tb + c[9] * r2 + c[11] * r2 * r2
        dy = (r2 + 2 * my * my) * tb + 2 * mx * my * ta + c[10] * r2 + c[12] * r2 * r2
        mx, my = (xd - dx) / Rr, (yd - dy) / Rr
    r2 = mx * mx + my * my
    xi = L['xi']
    f = (xi + np.sqrt(np.maximum(1 + (1 - xi * xi) * r2, 0))) / (1 + r2)
    d = np.stack([f * mx, f * my, f - xi], -1)
    return d / np.linalg.norm(d, axis=-1, keepdims=True)


def rigid(R, t):
    return pycolmap.Rigid3d(pycolmap.Rotation3d(np.asarray(R, float)), np.asarray(t, float))


def Rt(r):
    m = r.matrix()
    return m[:, :3].copy(), m[:, 3].copy()


def main():
    t_start = time.time()
    cfg = common.work_arg()
    I = common.inputs(cfg)
    fac = json.load(open(common.path(cfg, 'lens_factory.json')))
    cams0, ims0, pts0 = cio.read_model(common.path(cfg, 'aligned', '0', '.'))
    ark_cams, ark_ims, _ = cio.read_model(I['arkit_model'])
    ark_f = float(next(iter(ark_cams.values()))['p'][0])
    R_b_a = np.array(fac['R_b_a'])
    t_b_a = -R_b_a @ np.array(fac['C_b_in_a_m'])

    # 1. rig poses
    x5 = collections.defaultdict(dict)
    for im in ims0:
        g, fn = im['name'].split('/')
        if g in LENS_OF:
            x5[fn][LENS_OF[g]] = im
    frames, errs, single = {}, [], 0
    for fn, d in sorted(x5.items()):
        parts = {L: obs(im, pts0) for L, im in d.items() if obs(im, pts0)[0].shape[0] >= 15}
        if not parts:
            continue
        if 'a' in d:
            seed = (cio.qvec_to_R(d['a']['q']), d['a']['t'])
        else:
            Rb, tb = cio.qvec_to_R(d['b']['q']), d['b']['t']
            seed = (R_b_a.T @ Rb, R_b_a.T @ (tb - t_b_a))
            single += 1
        # the mapper's fisheye poses are close; refine each lens seed with the factory model first
        R, t, e = fit_frame(parts, seed, fac, R_b_a, t_b_a)
        frames[fn] = (R, t)
        errs.append(np.median(e))
    print(f'rig poses: {len(frames)} X5 frames ({single} seeded from lens b); median error per frame '
          f'p50 {np.median(errs):.2f} p90 {np.percentile(errs, 90):.2f} px (factory model, before BA)', flush=True)

    # 2. BA
    views = x5lens.view_set(TILT)
    keys = list(views)
    axes = np.stack([views[k][:, 2] for k in keys])
    rec = pycolmap.Reconstruction()
    iph_cids = [c for c in cams0 if cams0[c]['model'] != 'OPENCV_FISHEYE']
    for c_id in iph_cids:
        c = cams0[c_id]
        p = np.asarray(c['p'], float)
        fx, fy, cx, cy = (p[0], p[1], p[2], p[3]) if c['model'] == 'PINHOLE' else (p[0], p[0], p[1], p[2])
        print(f'iPhone camera from the mapper: fx {fx:.1f} fy {fy:.1f} (fy/fx {fy / fx:.4f}); ARKit export f {ark_f:.1f}',
              flush=True)
        rec.add_camera(pycolmap.Camera(camera_id=c_id, model='SIMPLE_PINHOLE', width=c['w'], height=c['h'],
                                       params=[float(np.sqrt(fx * fy)), cx, cy]))
    sens = [(l, k) for l in ('a', 'b') for k in keys]
    cid = {s: 100 + i for i, s in enumerate(sens)}
    for s in sens:
        rec.add_camera(pycolmap.Camera(camera_id=cid[s], model='PINHOLE', width=W, height=H, params=[F, F, W / 2, H / 2]))
    sensor = lambda c: pycolmap.sensor_t(pycolmap.SensorType.CAMERA, c)
    sfr = {(l, k): ((views[k].T, np.zeros(3)) if l == 'a' else (views[k].T @ R_b_a, views[k].T @ t_b_a)) for l, k in sens}
    for c in cams0:
        if cams0[c]['model'] != 'OPENCV_FISHEYE':
            rg = pycolmap.Rig(rig_id=c)
            rg.add_ref_sensor(sensor(c))
            rec.add_rig(rg)
    rig_x = pycolmap.Rig(rig_id=99)
    rig_x.add_ref_sensor(sensor(cid[('a', 'c')]))
    for s in sens:
        if s != ('a', 'c'):
            rig_x.add_sensor(sensor(cid[s]), rigid(*sfr[s]))
    rec.add_rig(rig_x)
    id_map, nxt, fid, iph_fids = {}, 1, 1, []
    for im in sorted(ims0, key=lambda i: i['name']):
        if im['name'].split('/')[0] in LENS_OF:
            continue
        kp = np.stack([im['pts']['x'], im['pts']['y']], 1)
        n = pycolmap.Image(name=im['name'], keypoints=kp, camera_id=im['cam'], image_id=nxt)
        fr = pycolmap.Frame(frame_id=fid, rig_id=im['cam'])
        fr.rig_from_world = rigid(cio.qvec_to_R(im['q']), im['t'])
        n.frame_id = fid
        fr.add_data_id(n.data_id)
        rec.add_frame(fr)
        rec.add_image(n)
        rec.register_frame(fid)
        iph_fids.append(fid)
        for j in range(len(kp)):
            id_map[(im['id'], j)] = (nxt, j)
        nxt, fid = nxt + 1, fid + 1
    x5_frame = {}
    for fn, (R, t) in sorted(frames.items()):
        fr = pycolmap.Frame(frame_id=fid, rig_id=99)
        fr.rig_from_world = rigid(R, t)
        buckets = collections.defaultdict(list)
        for L, im in x5[fn].items():
            d = mei_unproject(im['pts']['x'] - 0.5, im['pts']['y'] - 0.5, fac[L])
            k = np.argmax(d @ axes.T, 1)
            for j in range(len(d)):
                q = views[keys[k[j]]].T @ d[j]
                if q[2] > 0.05:
                    buckets[(L, keys[k[j]])].append((F * q[0] / q[2] + W / 2, F * q[1] / q[2] + H / 2, im['id'], j))
        news = []
        for s, ob in sorted(buckets.items()):
            n = pycolmap.Image(name=f'x5_lens{0 if s[0] == "a" else 1}_{s[1]}/{fn}',
                               keypoints=np.array([(x, y) for x, y, _, _ in ob], float), camera_id=cid[s], image_id=nxt)
            n.frame_id = fid
            for jj, (_, _, oid, oj) in enumerate(ob):
                id_map[(oid, oj)] = (nxt, jj)
            news.append(n)
            nxt += 1
        for n in news:
            fr.add_data_id(n.data_id)
        rec.add_frame(fr)
        for n in news:
            rec.add_image(n)
        rec.register_frame(fid)
        x5_frame[fn] = fid
        fid += 1
    for pid, p in pts0.items():
        els = [pycolmap.TrackElement(*id_map[(int(i), int(j))]) for i, j in p['track'] if (int(i), int(j)) in id_map]
        if len(els) >= 2:
            rec.add_point3D(p['xyz'], pycolmap.Track(els), np.asarray(p['rgb'], np.uint8))

    def errors():
        out = collections.defaultdict(list)
        for iid in rec.reg_image_ids():
            im = rec.images[iid]
            cam = rec.cameras[im.camera_id]
            g = 'iphone' if im.name.startswith('face_') else im.name[:8]
            for p2 in im.points2D:
                if p2.has_point3D():
                    pr = cam.img_from_cam(im.cam_from_world() * rec.points3D[p2.point3D_id].xyz)
                    if pr is not None:
                        out[g].append(np.linalg.norm(pr - p2.xy))
        return {g: (float(np.median(v)), float(np.percentile(v, 90)), len(v)) for g, v in out.items()}

    e0 = errors()
    print('before BA: ' + '; '.join(f'{g} {m:.2f}/{p:.2f} px' for g, (m, p, _) in sorted(e0.items())), flush=True)
    before = {fn: Rt(rec.frames[f].rig_from_world) for fn, f in x5_frame.items()}

    def ba(label, loss_scale=1.0):
        o = pycolmap.BundleAdjustmentOptions()
        o.refine_focal_length = True              # the iPhone's only; the X5 view cameras are held below
        o.refine_principal_point = o.refine_extra_params = False
        o.refine_sensor_from_rig = False
        o.refine_rig_from_world = True
        o.print_summary = False
        o.ceres.loss_function_type = pycolmap.LossFunctionType.CAUCHY
        o.ceres.loss_function_scale = loss_scale
        o.ceres.solver_options.max_num_iterations = 100
        c = pycolmap.BundleAdjustmentConfig()
        for iid in rec.reg_image_ids():
            c.add_image(iid)
        for s_ in sens:
            c.set_constant_cam_intrinsics(cid[s_])
        c.fix_gauge(pycolmap.BundleAdjustmentGauge.TWO_CAMS_FROM_WORLD)
        s = time.time()
        pycolmap.create_default_bundle_adjuster(o, c, rec).solve()
        f_now = ', '.join(f'{rec.cameras[c_].params[0]:.1f}' for c_ in iph_cids)
        print(f'  BA {label}: {time.time() - s:.0f} s; iPhone focal {f_now}', flush=True)

    ba('0 (loose, Cauchy 4 px)', 4.0)
    for it in range(4):
        ba(str(it + 1))
        nf = pycolmap.ObservationManager(rec).filter_all_points3D(2.0, 1.5)
        print(f'  filtered {nf} observations', flush=True)
        if nf < 0.002 * rec.compute_num_observations():
            break
    ba('final')
    e1 = errors()
    print('after BA: ' + '; '.join(f'{g} {m:.2f}/{p:.2f} px' for g, (m, p, _) in sorted(e1.items())), flush=True)
    dr = [np.degrees(pycolmap.Rotation3d(Rt(rec.frames[f].rig_from_world)[0] @ before[fn][0].T).angle())
          for fn, f in x5_frame.items()]

    # back onto the ARKit centres (metres), as the align stage did: robust similarity on the iPhone centres
    ref = {im['name']: cio.centre(im) for im in ark_ims}
    a_c, b_c = [], []
    for f in iph_fids:
        for d_ in rec.frames[f].data_ids:
            im = rec.images[d_.id]
            if im.name in ref:
                a_c.append(im.projection_center())
                b_c.append(ref[im.name])
    a_c, b_c = np.array(a_c), np.array(b_c)
    keep = np.ones(len(a_c), bool)
    for _ in range(5):
        s_al, R_al, t_al = umeyama(a_c[keep], b_c[keep])
        off = np.linalg.norm(s_al * a_c @ R_al.T + t_al - b_c, axis=1)
        keep = off < float(cfg.get('outlier_m', 0.15))
    rec.transform(pycolmap.Sim3d(float(s_al), pycolmap.Rotation3d(R_al), t_al))
    off_m = float(np.median(off[keep]))
    f_iph = float(rec.cameras[iph_cids[0]].params[0])
    print(f'similarity back to ARKit: scale {s_al:.5f}, rotation {np.degrees(pycolmap.Rotation3d(R_al).angle()):.3f} deg; '
          f'iPhone vs ARKit median {100 * off_m:.1f} cm, p90 {100 * np.percentile(off[keep], 90):.1f} cm', flush=True)
    print(f'iPhone focal {f_iph:.1f} px (one focal, fx = fy): {100 * (f_iph / ark_f - 1):+.2f}% from the ARKit export',
          flush=True)
    out = common.path(cfg, 'ba', 'final', '.')
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(out)
    rec.write_binary(out)
    # downstream stages read the iPhone camera as PINHOLE (fx, fy, cx, cy)
    cams_out = cio.read_cameras(os.path.join(out, 'cameras.bin'))
    for c_ in iph_cids:
        f_, cx_, cy_ = cams_out[c_]['p'][:3]
        cams_out[c_] = dict(model='PINHOLE', w=cams_out[c_]['w'], h=cams_out[c_]['h'], p=np.array([f_, f_, cx_, cy_]))
    cio.write_cameras(os.path.join(out, 'cameras.bin'), cams_out)
    P = dict(scale_m_per_unit=1.0, lens_of={'x5_lens0': 'a', 'x5_lens1': 'b'},
             x5=dict(R_b_a=R_b_a.tolist(), t_b_a=t_b_a.tolist(),
                     frames={fn: dict(q_a=cio.R_to_qvec(Rt(rec.frames[f].rig_from_world)[0]).tolist(),
                                      t_a=Rt(rec.frames[f].rig_from_world)[1].tolist()) for fn, f in x5_frame.items()}),
             ba=dict(f=F, tilt=TILT, errors={g: dict(median=m, p90=p, n=n) for g, (m, p, n) in e1.items()}))
    json.dump(P, open(common.path(cfg, 'poses_ba.json'), 'w'), indent=1)
    chk = quality.x5_vs_iphone(cfg['work'])
    print('independent check, raw X5 keypoints vs points triangulated from the iPhone alone (fisheye px, median per '
          'frame): ' + '; '.join(f'lens {L} p50 {chk[L]["p50"]} p90 {chk[L]["p90"]} ({chk[L]["frames"]} frames)'
                                 if chk[L]['frames'] else f'lens {L}: no frame to check' for L in ('a', 'b'))
          + f'; {chk["points"]} iPhone-only points', flush=True)
    x5e = max(e1.get('x5_lens0', (9,))[0], e1.get('x5_lens1', (9,))[0])
    ie = e1.get('iphone', (9,))[0]
    common.gate(x5e <= float(cfg['max_ba_error_px']), STAGE, f'X5 median reprojection {x5e:.2f} px after the rig BA')
    common.gate(ie <= float(cfg['max_ba_error_px']), STAGE, f'iPhone median reprojection {ie:.2f} px after the rig BA')
    common.gate(abs(f_iph / ark_f - 1) < 0.05, STAGE,
                f'iPhone focal {f_iph:.1f} px is {100 * (f_iph / ark_f - 1):+.1f}% from ARKit\'s {ark_f:.1f}')
    common.gate(off_m <= float(cfg['max_arkit_offset_m']), STAGE,
                f'iPhone centres are {100 * off_m:.1f} cm from ARKit (median) after the rig BA')
    lim = float(cfg.get('max_x5_check_px', 5.0))
    for L in ('a', 'b'):
        if chk[L]['frames'] >= 20:
            common.gate(chk[L]['p50'] <= lim, STAGE,
                        f'X5 lens {L} keypoints are {chk[L]["p50"]} fisheye px (median per frame) from the points '
                        f'triangulated from the iPhone alone (limit max_x5_check_px {lim}; about 2 on a good run): the '
                        f'model is bent or the lens rig does not fit. See README, Troubleshooting')
    common.report(cfg, STAGE, dict(x5_frames=len(x5_frame), points=rec.num_points3D(),
                                   x5_err_px=round(x5e, 3), iphone_err_px=round(ie, 3),
                                   iphone_focal=round(f_iph, 2), iphone_focal_vs_arkit_pct=round(100 * (f_iph / ark_f - 1), 2),
                                   arkit_offset_cm=round(100 * off_m, 2),
                                   x5_check_a_px=chk['a'].get('p50'), x5_check_b_px=chk['b'].get('p50'),
                                   x5_check_frames_a=chk['a']['frames'], x5_check_frames_b=chk['b']['frames'],
                                   rotation_change_deg_median=round(float(np.median(dr)), 3),
                                   seconds=round(time.time() - t_start)))


if __name__ == '__main__':
    main()
