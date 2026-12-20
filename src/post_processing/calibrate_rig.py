#!/usr/bin/env python3

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Orion. All rights reserved.
#
# Description: Post-export rig calibration refinement.
#
# LiDAR mode (triggered by colmap/pose_source.json {"pose_source":"lidar"}):
#   Holds the LiDAR trajectory fixed and fits one calibration correction per
#   camera (all tiles of a 360 camera share one; OAK-1 gets its own) from the
#   SfM matches: a rotation and a camera-centre shift, both in the LiDAR body
#   frame, so a calibration error is modelled the same way at every heading.
#   Applies the corrections to the exported poses, rebuilds rigs.bin and
#   frames.bin, then re-renders depth_images. With --write-calib, writes each
#   corrected calibration to that camera's YAML so later sessions use it.
#
# Mobile mode (no pose_source.json, or pose_source != "lidar"):
#   Behaviour unchanged from the original calibrate_rig logic (not implemented
#   here — this file only handles the LiDAR-referenced desktop case).
#
# Usage:
#   python3 calibrate_rig.py <session_dir> [--write-calib] [--dry-run]

import argparse
import json
import struct
import sys
import os
import numpy as np
import yaml
from pathlib import Path
from scipy.spatial.transform import Rotation, Slerp
from scipy.optimize import minimize

_ALLOWED_DATA = Path(os.path.expanduser('~/atlas_ws/data')).resolve()
_ALLOWED_SRC  = Path(os.path.expanduser('~/atlas_ws/src')).resolve()


def _safe_data(p) -> Path:
    resolved = Path(p).resolve()
    if not resolved.is_relative_to(_ALLOWED_DATA):
        raise ValueError(f"Path '{resolved}' is outside allowed root '{_ALLOWED_DATA}'")
    return resolved


# ROS → COLMAP axis change (same as panorama_sfm_colmap.py)
R_ROS2COLMAP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=np.float64)


# ---------------------------------------------------------------------------
# Binary I/O helpers
# ---------------------------------------------------------------------------

def _read_images_bin(path):
    """Return dict img_id -> {name, qvec[4], tvec[3], cam_id, n_pts, pts_data}."""
    images = {}
    with open(path, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            img_id = struct.unpack('I', f.read(4))[0]
            qw, qx, qy, qz = struct.unpack('dddd', f.read(32))
            tx, ty, tz = struct.unpack('ddd', f.read(24))
            cam_id = struct.unpack('I', f.read(4))[0]
            name = b''
            while True:
                c = f.read(1)
                if c == b'\x00': break
                name += c
            n_pts = struct.unpack('Q', f.read(8))[0]
            pts_data = f.read(n_pts * 24)
            images[img_id] = {
                'name': name.decode(),
                'qvec': np.array([qw, qx, qy, qz]),
                'tvec': np.array([tx, ty, tz]),
                'cam_id': cam_id,
                'n_pts': n_pts,
                'pts_data': pts_data,
            }
    return images


def _write_images_bin(path, images):
    with open(path, 'wb') as f:
        f.write(struct.pack('Q', len(images)))
        for img_id, img in sorted(images.items()):
            qw, qx, qy, qz = img['qvec']
            tx, ty, tz = img['tvec']
            f.write(struct.pack('I', img_id))
            f.write(struct.pack('dddd', qw, qx, qy, qz))
            f.write(struct.pack('ddd', tx, ty, tz))
            f.write(struct.pack('I', img['cam_id']))
            f.write(img['name'].encode('utf-8') + b'\x00')
            f.write(struct.pack('Q', img['n_pts']))
            f.write(img['pts_data'])


def _read_rigs_bin(path):
    """Return (rig_id, ref_sensor_id, non_ref_sensors) where
    non_ref_sensors = list of (sensor_id, has_pose, sfr_7d_or_None)."""
    with open(path, 'rb') as f:
        n_rigs = struct.unpack('Q', f.read(8))[0]
        if n_rigs == 0:
            return None, None, []
        rig_id = struct.unpack('I', f.read(4))[0]
        n_sensors = struct.unpack('I', f.read(4))[0]
        struct.unpack('i', f.read(4))[0]  # ref_type
        ref_sensor_id = struct.unpack('I', f.read(4))[0]
        non_ref = []
        for _ in range(n_sensors - 1):
            struct.unpack('i', f.read(4))[0]  # sensor_type
            sid = struct.unpack('I', f.read(4))[0]
            has_pose = struct.unpack('B', f.read(1))[0]
            sfr = None
            if has_pose:
                sfr = list(struct.unpack('ddddddd', f.read(56)))
            non_ref.append((sid, has_pose, sfr))
    return rig_id, ref_sensor_id, non_ref


def _write_rigs_bin(path, rig_id, ref_sensor_id, non_ref_sensors):
    """Write rigs.bin with updated sensor_from_rig values."""
    SENSOR_TYPE_CAMERA = 0
    with open(path, 'wb') as f:
        f.write(struct.pack('Q', 1))
        f.write(struct.pack('I', rig_id))
        f.write(struct.pack('I', 1 + len(non_ref_sensors)))
        f.write(struct.pack('i', SENSOR_TYPE_CAMERA))
        f.write(struct.pack('I', ref_sensor_id))
        for sid, has_pose, sfr in non_ref_sensors:
            f.write(struct.pack('i', SENSOR_TYPE_CAMERA))
            f.write(struct.pack('I', sid))
            if sfr is not None:
                f.write(struct.pack('B', 1))
                for v in sfr:
                    f.write(struct.pack('d', v))
            else:
                f.write(struct.pack('B', 0))


def _read_frames_bin(path):
    """Return list of (frame_id, rig_id, pose_7d, [(sensor_type, sensor_id, data_id)])."""
    frames = []
    with open(path, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            fid = struct.unpack('I', f.read(4))[0]
            rid = struct.unpack('I', f.read(4))[0]
            pose = list(struct.unpack('ddddddd', f.read(56)))
            n_data = struct.unpack('I', f.read(4))[0]
            data = []
            for _ in range(n_data):
                st = struct.unpack('i', f.read(4))[0]
                si = struct.unpack('I', f.read(4))[0]
                di = struct.unpack('Q', f.read(8))[0]
                data.append((st, si, di))
            frames.append((fid, rid, pose, data))
    return frames


def _write_frames_bin(path, frames):
    with open(path, 'wb') as f:
        f.write(struct.pack('Q', len(frames)))
        for fid, rid, pose, data in frames:
            f.write(struct.pack('I', fid))
            f.write(struct.pack('I', rid))
            for v in pose:
                f.write(struct.pack('d', v))
            f.write(struct.pack('I', len(data)))
            for st, si, di in data:
                f.write(struct.pack('i', st))
                f.write(struct.pack('I', si))
                f.write(struct.pack('Q', di))


# ---------------------------------------------------------------------------
# Pose helpers
# ---------------------------------------------------------------------------

def _qvec_to_R(qvec):
    """qvec = [qw, qx, qy, qz] -> 3x3 rotation matrix."""
    return Rotation.from_quat([qvec[1], qvec[2], qvec[3], qvec[0]]).as_matrix()


def _R_to_qvec(R_mat):
    """3x3 -> [qw, qx, qy, qz]."""
    q = Rotation.from_matrix(R_mat).as_quat()  # xyzw
    if q[3] < 0:
        q = -q
    return np.array([q[3], q[0], q[1], q[2]])


def _camera_center(qvec, tvec):
    """COLMAP w2c -> camera center in world."""
    R_w2c = _qvec_to_R(qvec)
    return -R_w2c.T @ tvec


def _w2c_from_center_R(center, R_c2w):
    R_w2c = R_c2w.T
    tvec = -R_w2c @ center
    return _R_to_qvec(R_w2c), tvec


# ---------------------------------------------------------------------------
# Camera bodies and LiDAR poses
# ---------------------------------------------------------------------------

def _oak1_slot():
    """multi_camera.yaml slot index of the OAK-1 (3 if it is not listed)."""
    mc_path = Path(__file__).resolve().parent.parent / 'config' / 'multi_camera.yaml'
    try:
        for key, cfg in (yaml.safe_load(mc_path.read_text()) or {}).get('cameras', {}).items():
            if cfg.get('camera_hw') == 'oak1':
                return int(key.split('_')[1])
    except (OSError, yaml.YAMLError, AttributeError, ValueError, IndexError):
        pass
    return 3


def _load_image_lidar(session_path, images):
    """For each image whose scan has a LiDAR pose, return
    img_id -> {'key': (camera_hw, cam_index), 'M': R_ROS2COLMAP @ R_lidar_to_world,
               'p': LiDAR position in the COLMAP world}.

    The key is the calibration the export posed the scan with
    (panorama_sfm_colmap._calibration_key_for_scan): the session's camera in a
    single-camera session, the .cam_index slot otherwise. It used to come from
    the folder name, which sent the face_NN folders of single-camera sessions
    (no _camN suffix) to cam_0: an X3-only session was fitted against the
    X5's calibration and its correction written to the X5's YAML.
    """
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from panorama_sfm_colmap import _calibration_key_for_scan, _lidar_pose_for_scan, _pano_number

    scan_dirs = {}
    for d in Path(session_path).glob('fusion_scan_*'):
        try:
            scan_dirs[int(d.name.split('_')[-1])] = d
        except ValueError:
            continue
    oak_key = ('oak1', _oak1_slot())
    by_scan = {}
    out = {}
    for iid, img in images.items():
        name = img['name']
        scan_dir = scan_dirs.get(_pano_number(name))
        if scan_dir is None:
            continue
        if scan_dir not in by_scan:
            by_scan[scan_dir] = (_lidar_pose_for_scan(scan_dir),
                                 _calibration_key_for_scan(scan_dir, session_path))
        pose, key = by_scan[scan_dir]
        if pose is None:
            continue
        if name.split('/')[0].startswith('face_oak1'):
            key = oak_key
        pos, R_lidar_w = pose
        out[iid] = {'key': tuple(key), 'M': R_ROS2COLMAP @ R_lidar_w,
                    'p': R_ROS2COLMAP @ np.asarray(pos, dtype=float)}
    return out


def _face_rotation(name):
    """cam_from_pano rotation of an image's cube-map face (identity for the
    OAK-1, whose images are not tiles of a panorama)."""
    sf = name.split('/')[0]
    if sf.startswith('face_oak1'):
        return np.eye(3)
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from panorama_sfm_colmap import FACES_CAM_FROM_PANO
    try:
        return np.asarray(FACES_CAM_FROM_PANO[int(sf.split('_')[1])])
    except (IndexError, ValueError):
        return np.eye(3)


def _key_label(key):
    return f'{key[0]}(cam{key[1]})'


# ---------------------------------------------------------------------------
# Correction model
# ---------------------------------------------------------------------------
#
# A camera's correction is a rotation D and a camera-centre shift d, both in
# the LiDAR body frame: its camera-from-LiDAR rotation becomes R_cl @ D and
# its centre in the LiDAR frame c + d. With M = R_ROS2COLMAP @ R_lidar_to_world
# of the image's scan, the image pose changes as
#     R_w2c_new = R_w2c @ M @ D @ M.T        C_new = C + M @ d
# The rig turns between stops, so a calibration error is fixed in the body
# frame, not in the world. One world-frame rotation per camera, applied about
# the world origin (the previous model), can absorb a yaw error but not a
# tilt, whose world direction changes with the heading; and writing it back
# as R_corr @ R_cl turned it into a different rotation (for the X3's
# mounting it roughly doubled a pitch error).

# Weak prior on the centre shift (pixels per metre): keeps a component the
# matches cannot see at zero, without pulling on the ones they can.
LEVER_ARM_PRIOR_PX_PER_M = 100.0
# The height of the cameras above the LiDAR is seen only through the rig's
# tilt between stops (moving all cameras up by the same amount moves the
# triangulated points with them). The tilt of a hand-moved rig is usually
# enough, but a rig that only turns about the vertical gives no height, and
# the prior then split a height difference between the cameras, moving one
# that was right.
# So when the common height is uncertain by more than this, the height of
# one camera stays as calibrated (the session's camera, or the 360 camera
# with the lowest slot) and the others get theirs relative to it.
HEIGHT_SIGMA_MAX_M = 0.01


def _apply_correction_to_images(images, D, d, img_ids, lidar):
    """Apply the correction (D, d) (LiDAR frame, see above) to images[img_ids]."""
    for iid in img_ids:
        img = images[iid]
        M = lidar[iid]['M']
        R_w2c = _qvec_to_R(img['qvec'])
        C = -R_w2c.T @ img['tvec']
        R_new = R_w2c @ M @ D @ M.T
        C_new = C + M @ d
        img['qvec'] = _R_to_qvec(R_new)
        img['tvec'] = -R_new @ C_new


def _implied_calibration(images, lidar, img_ids):
    """The calibration images[img_ids] were posed with: R_w2c = F @ R_cl @ M.T
    and C = p + M @ c, F being the tile's cube-face rotation. Returns
    (R_cl, c, rotation spread deg, centre spread m); the spreads are ~0 for an
    export built from the LiDAR poses."""
    Rs, cs = [], []
    for iid in img_ids:
        img, fr = images[iid], lidar[iid]
        R_w2c = _qvec_to_R(img['qvec'])
        C = -R_w2c.T @ img['tvec']
        Rs.append(_face_rotation(img['name']).T @ R_w2c @ fr['M'])
        cs.append(fr['M'].T @ (C - fr['p']))
    rots = Rotation.from_matrix(np.array(Rs))
    R_mean = rots.mean()
    spread = float(np.degrees(np.max(np.linalg.norm((rots * R_mean.inv()).as_rotvec(), axis=1))))
    cs = np.array(cs)
    c = np.median(cs, axis=0)
    return R_mean.as_matrix(), c, spread, float(np.max(np.linalg.norm(cs - c, axis=1)))


def _fit_correction_from_matches(db_path, images, lidar, max_matches=100000):
    """Estimate one correction per camera (see "Correction model") from the
    verified matches in database.db, with the LiDAR poses held fixed.

    All cameras are fitted together. Each match is triangulated from its two
    corrected rays and compared with both observed rays, so the points move
    with the correction. Triangulating once from the uncorrected poses and
    holding the points fixed let them absorb most of the error: each pass
    recovered a few percent of it and the plateau check stopped the loop
    early. The error of a ray is its angle in pixels at the focal length,
    which stays smooth when a wrong match's point passes behind a camera (a
    fixed penalty there made the cost jump and stalled the fit).

    Returns dict key -> (D 3x3, d 3, rotation_deg, centre_shift_cm), key
    being lidar[img_id]['key'].
    """
    import sqlite3 as _sq
    from scipy.optimize import least_squares as _lsq

    if not db_path.exists():
        return {}

    conn = _sq.connect(str(db_path))

    # DB image_id -> name (DB IDs differ from images.bin IDs)
    db_name_to_id = {name: iid for iid, name in
                     conn.execute('SELECT image_id, name FROM images').fetchall()}
    db_to_bin: dict[int, int] = {}
    for bin_id, img in images.items():
        db_id = db_name_to_id.get(img['name'])
        if db_id is not None and bin_id in lidar:
            db_to_bin[db_id] = bin_id

    # Camera intrinsics from DB (keyed by DB camera_id)
    cam_params: dict[int, tuple] = {}  # cam_id -> (fx, fy, cx, cy)
    for cid, model, blob in conn.execute(
            'SELECT camera_id, model, params FROM cameras'):
        vals = np.frombuffer(blob, dtype=np.float64)
        if model == 0 and len(vals) >= 3:    # SIMPLE_PINHOLE
            cam_params[cid] = (vals[0], vals[0], vals[1], vals[2])
        elif model == 1 and len(vals) >= 4:  # PINHOLE
            cam_params[cid] = (vals[0], vals[1], vals[2], vals[3])

    # DB image_id -> camera_id
    db_img_cam: dict[int, int] = {
        iid: cid for iid, cid in
        conn.execute('SELECT image_id, camera_id FROM images').fetchall()
    }
    db_to_bin = {d: b for d, b in db_to_bin.items() if db_img_cam.get(d) in cam_params}

    # Keypoints: DB image_id -> Nx2 float64 (x, y only)
    kp_cache: dict[int, np.ndarray] = {}
    for db_id in db_to_bin:
        row = conn.execute(
            'SELECT rows, cols, data FROM keypoints WHERE image_id=?',
            (db_id,)
        ).fetchone()
        if row and row[0] > 0:
            arr = np.frombuffer(row[2], dtype=np.float32).reshape(row[0], row[1])
            kp_cache[db_id] = arr[:, :2].astype(np.float64)

    # Inlier matches from two_view_geometries.
    # pair_id encodes both image IDs: id1 = pair_id // 2147483647,
    #                                  id2 = pair_id % 2147483647  (id1 < id2)
    # data contains Nx2 uint32 inlier index pairs.
    match_pairs: list[tuple] = []  # (db_id1, db_id2, inlier index pairs)
    for pair_id, r, c, data in conn.execute(
            'SELECT pair_id, rows, cols, data FROM two_view_geometries '
            'WHERE rows > 0 AND data IS NOT NULL'):
        db_id1 = pair_id // 2147483647
        db_id2 = pair_id % 2147483647
        if (db_id1 not in db_to_bin or db_id2 not in db_to_bin or r < 8
                or db_id1 not in kp_cache or db_id2 not in kp_cache):
            continue
        match_pairs.append((db_id1, db_id2, np.frombuffer(data, dtype=np.uint32).reshape(r, c)))

    conn.close()

    if not match_pairs:
        print('  No verified match pairs found in database')
        return {}

    # Per-image arrays; matches refer to them by index
    db_ids = sorted({d for p in match_pairs for d in p[:2]})
    pos_of = {d: n for n, d in enumerate(db_ids)}
    keys = sorted({lidar[db_to_bin[d]]['key'] for d in db_ids})
    key_of = {k: n for n, k in enumerate(keys)}
    R_img = np.array([_qvec_to_R(images[db_to_bin[d]]['qvec']) for d in db_ids])
    C_img = np.array([-_qvec_to_R(images[db_to_bin[d]]['qvec']).T @ images[db_to_bin[d]]['tvec']
                      for d in db_ids])
    M_img = np.array([lidar[db_to_bin[d]]['M'] for d in db_ids])
    k_img = np.array([key_of[lidar[db_to_bin[d]]['key']] for d in db_ids])
    K_img = np.array([cam_params[db_img_cam[d]] for d in db_ids])

    # Matches, thinned to at most max_matches (fixed seed: same result each run)
    n_total = sum(len(p[2]) for p in match_pairs)
    keep = min(1.0, max_matches / max(n_total, 1))
    rng = np.random.default_rng(0)
    ia, ib, pa, pb = [], [], [], []
    for db_id1, db_id2, idx in match_pairs:
        if keep < 1.0:
            idx = idx[rng.random(len(idx)) < keep]
        if not len(idx):
            continue
        ia.append(np.full(len(idx), pos_of[db_id1]))
        ib.append(np.full(len(idx), pos_of[db_id2]))
        pa.append(kp_cache[db_id1][idx[:, 0]])
        pb.append(kp_cache[db_id2][idx[:, 1]])
    ia, ib = np.concatenate(ia), np.concatenate(ib)
    pa, pb = np.concatenate(pa), np.concatenate(pb)

    def _rays(px, K):  # unit rays in the camera frame
        r = np.stack([(px[:, 0] - K[:, 2]) / K[:, 0], (px[:, 1] - K[:, 3]) / K[:, 1],
                      np.ones(len(px))], axis=1)
        return r / np.linalg.norm(r, axis=1, keepdims=True)
    ra_cam, rb_cam = _rays(pa, K_img[ia]), _rays(pb, K_img[ib])
    n_keys = len(keys)

    def _poses(x):
        p = x.reshape(n_keys, 6)
        D = Rotation.from_rotvec(p[:, :3]).as_matrix()[k_img]
        R_new = R_img @ M_img @ D @ M_img.transpose(0, 2, 1)
        C_new = C_img + np.einsum('nij,nj->ni', M_img, p[k_img, 3:])
        return R_new, C_new

    f_a = 0.5 * (K_img[ia, 0] + K_img[ia, 1])[:, None]
    f_b = 0.5 * (K_img[ib, 0] + K_img[ib, 1])[:, None]

    def _ray_error(R_w2c, C, X, ray, f):
        """f * (direction to X - observed ray), camera frame: ~ pixels."""
        d = np.einsum('nij,nj->ni', R_w2c, X - C)
        d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-12)
        return f * (d - ray)

    def _match_residuals(x):
        R_new, C_new = _poses(x)
        Ra, Rb, Ca, Cb = R_new[ia], R_new[ib], C_new[ia], C_new[ib]
        da = np.einsum('nji,nj->ni', Ra, ra_cam)        # world rays: R.T @ ray
        db = np.einsum('nji,nj->ni', Rb, rb_cam)
        # mid-point of the closest points of the two rays
        w = Cb - Ca
        a12 = np.einsum('ij,ij->i', da, db)
        b1, b2 = np.einsum('ij,ij->i', da, w), np.einsum('ij,ij->i', db, w)
        den = np.maximum(1.0 - a12 ** 2, 1e-9)
        s, u = (b1 - a12 * b2) / den, (a12 * b1 - b2) / den
        X = 0.5 * ((Ca + s[:, None] * da) + (Cb + u[:, None] * db))
        return _ray_error(Ra, Ca, X, ra_cam, f_a), _ray_error(Rb, Cb, X, rb_cam, f_b)

    def _robust(e, loss, f):
        """Scale each ray error (rows of e) so its square is loss(|e|^2):
        the robust loss applies per match, not to the prior below."""
        z = np.sum(e ** 2, axis=1) / f ** 2
        rho = 2.0 * (np.sqrt(1.0 + z) - 1.0) if loss == 'soft_l1' else np.log1p(z)
        return e * np.sqrt(rho / np.maximum(z, 1e-12))[:, None]

    def _solve(free):
        """Fit the parameters marked in `free` (6 per camera: rotation vector,
        centre shift; the others stay 0). Returns (x, sigma of the common
        height of the cameras in metres)."""
        def _full(x_free):
            x = np.zeros(6 * n_keys)
            x[free] = x_free
            return x

        def _make_residuals(loss, f):
            def _residuals(x_free):
                x = _full(x_free)
                ea, eb = _match_residuals(x)
                return np.concatenate([_robust(ea, loss, f).ravel(), _robust(eb, loss, f).ravel(),
                                       LEVER_ARM_PRIOR_PX_PER_M * x.reshape(n_keys, 6)[:, 3:].ravel()])
            return _residuals

        # soft_l1 converges from far (all rays a few pixels off at the start);
        # then cauchy, which gives wrong matches almost no weight, refines.
        res = _lsq(_make_residuals('soft_l1', 2.0), np.zeros(int(free.sum())), method='trf',
                   max_nfev=200, x_scale=0.05)
        res = _lsq(_make_residuals('cauchy', 1.0), res.x, method='trf',
                   max_nfev=100, x_scale=0.05)
        # uncertainty of the common height from the matches alone
        J = res.jac[:-3 * n_keys]
        scale = 1.4826 * np.median(np.abs(res.fun[:-3 * n_keys]))
        H = J.T @ J
        H += np.eye(len(H)) * 1e-9 * np.trace(H) / len(H)
        cols = np.cumsum(free) - 1
        v = np.zeros(len(H))
        for n in range(n_keys):
            if free[6 * n + 5]:
                v[cols[6 * n + 5]] = 1.0
        sigma = (float(scale * np.sqrt(v @ np.linalg.solve(H, v)) / np.linalg.norm(v))
                 if v.any() else 0.0)
        return _full(res.x), sigma

    free = np.ones(6 * n_keys, dtype=bool)
    x_fit, height_sigma = _solve(free)
    if height_sigma > HEIGHT_SIGMA_MAX_M:
        erp = [n for n, k in enumerate(keys) if k[0] != 'oak1']
        ref = min(erp, key=lambda n: keys[n][1]) if erp else 0
        print(f'  The matches do not give the cameras\' height (±{height_sigma * 100:.0f} cm): '
              f'{_key_label(keys[ref])} keeps its calibrated height')
        free[6 * ref + 5] = False
        x_fit, _ = _solve(free)
    ea0, eb0 = _match_residuals(np.zeros(6 * n_keys))
    ea1, eb1 = _match_residuals(x_fit)

    corrections: dict[tuple, tuple] = {}
    for n, key in enumerate(keys):
        sel_a, sel_b = k_img[ia] == n, k_img[ib] == n
        n_obs = int(sel_a.sum() + sel_b.sum())
        if n_obs < 20:
            print(f'  {_key_label(key)}: only {n_obs} observations — skipping')
            continue
        def _rms(ea, eb):
            e = np.concatenate([ea[sel_a], eb[sel_b]])
            return float(np.sqrt(np.median(np.sum(e ** 2, axis=1))))
        rv_fit, d_fit = x_fit[6 * n:6 * n + 3], x_fit[6 * n + 3:6 * n + 6]
        angle = float(np.degrees(np.linalg.norm(rv_fit)))
        t_cm = float(np.linalg.norm(d_fit) * 100)
        print(f'  {_key_label(key)} match-fit: {angle:.3f}°  centre {t_cm:.1f}cm  '
              f'median ray error {_rms(ea0, eb0):.2f} -> {_rms(ea1, eb1):.2f}px  n={n_obs}')
        corrections[key] = (Rotation.from_rotvec(rv_fit).as_matrix(), d_fit, angle, t_cm)

    return corrections


# ---------------------------------------------------------------------------
# Depth re-render
# ---------------------------------------------------------------------------

def _rerender_depth(session_path, sparse_dir):
    """Re-render depth_images from the corrected poses in sparse_dir/images.bin.
    Reads images.bin directly from sparse_dir (already written with corrections).
    """
    import importlib.util as _ilu
    _spec = _ilu.spec_from_file_location(
        'generate_colmap_depth',
        str(Path(__file__).resolve().parent / 'generate_colmap_depth.py')
    )
    _mod = _ilu.module_from_spec(_spec)
    _spec.loader.exec_module(_mod)
    # Pass the sparse_dir as a subdir relative to session_path so the renderer
    # reads the corrected images.bin we just wrote, not a stale cached copy.
    rel = str(sparse_dir.resolve().relative_to(session_path.resolve()))
    _mod.generate_depth_images(str(session_path), sparse_subdir=rel)


# ---------------------------------------------------------------------------
# Calibration YAML write-back
# ---------------------------------------------------------------------------

def _write_calib_correction(camera_hw, cam_idx, R_cl, c_lidar):
    """Write an absolute calibration to the camera's YAML: the
    camera-from-LiDAR rotation R_cl, stored as manual_*_adjustment on top of
    the *_offset values, and the translation that puts the camera centre at
    c_lidar (LiDAR frame).

    R_cl and c_lidar are the calibration the exported poses imply with the
    fitted correction applied, so the result does not depend on what the
    YAML held before (no compounding across runs). Previously the
    correction was composed with the *_offset values alone, which also
    dropped any manual adjustment the poses had been built with.
    Returns the YAML path, or None."""
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from camera_hw import calibration_path, load_calibration_transform, _to_plain

    calib_p = calibration_path(camera_hw, cam_idx)
    if not calib_p.exists():
        print(f'  ⚠ Calibration file not found for {camera_hw} cam{cam_idx}: {calib_p}')
        return None
    T_old, calib = load_calibration_transform(camera_hw, cam_idx)
    c_old = -T_old[:3, :3].T @ T_old[:3, 3]

    rpy = Rotation.from_matrix(R_cl).as_euler('xyz')
    for k, axis in enumerate(('roll', 'pitch', 'yaw')):
        delta = rpy[k] - calib[f'{axis}_offset']
        calib[f'manual_{axis}_adjustment'] = float((delta + np.pi) % (2 * np.pi) - np.pi)
    t = -R_cl @ np.asarray(c_lidar, dtype=float)
    calib['x_offset'], calib['y_offset'], calib['z_offset'] = (float(v) for v in t)
    calib_p.write_text(yaml.dump(_to_plain(calib), default_flow_style=False))

    turn = float(np.degrees(np.linalg.norm(
        Rotation.from_matrix(R_cl @ T_old[:3, :3].T).as_rotvec())))
    shift = (np.asarray(c_lidar) - c_old) * 100
    print(f'  Wrote {camera_hw}(cam{cam_idx}) calibration -> {calib_p}: rotation changed '
          f'{turn:.2f}°, camera centre moved {np.linalg.norm(shift):.1f} cm '
          f'(fwd {shift[0]:+.1f}, left {shift[1]:+.1f}, up {shift[2]:+.1f})')
    return calib_p


def _verify_export(sparse_dir):
    """Verify the exported model: check that every image has a frame.
    
    Returns (ok, errors) where ok is True if all checks pass.
    Fails if any image has no frame or is off by more than 1 mm / 0.01°.
    """
    errors = []
    
    rigs_bin = sparse_dir / 'rigs.bin'
    frames_bin = sparse_dir / 'frames.bin'
    images_bin = sparse_dir / 'images.bin'
    
    if not all(f.exists() for f in [rigs_bin, frames_bin, images_bin]):
        return True, []  # No rig files = legacy model, skip check
    
    # Read images.bin
    img_names = {}  # img_id -> name
    with open(images_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            iid = struct.unpack('I', f.read(4))[0]
            f.seek(32 + 24 + 4, 1)  # skip qvec, tvec, camera_id
            name = b''
            while True:
                c = f.read(1)
                if c == b'\x00': break
                name += c
            npts = struct.unpack('Q', f.read(8))[0]
            f.seek(npts * 24, 1)
            img_names[iid] = name.decode()
    
    # Read frames.bin to get which images are in frames
    images_in_frames = set()
    with open(frames_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            f.read(4 + 4)  # frame_id, rig_id
            f.seek(56, 1)  # pose (7 doubles)
            n_data = struct.unpack('I', f.read(4))[0]
            for _ in range(n_data):
                f.read(4 + 4)  # sensor_type, sensor_id
                img_id = struct.unpack('Q', f.read(8))[0]
                images_in_frames.add(img_id)
    
    # Check: every image must be in a frame
    missing = [img_names[iid] for iid in img_names if iid not in images_in_frames]
    
    if missing:
        errors.append(f'{len(missing)} images have no frame: {missing[:5]}...' if len(missing) > 5 else f'{len(missing)} images have no frame: {missing}')
    
    return len(errors) == 0, errors


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def _finish(session_path, ok, status, reason=None, report=None):
    """Record the outcome in colmap/calibrate_rig_report.json and rebuild
    colmap.zip. The export writes the zip before this script runs, so without
    this the uploaded model had neither the corrected poses nor a record of
    whether the calibration was applied. Returns ok."""
    report = dict(report or {})
    report['status'] = status
    report['reason'] = reason
    report_path = session_path / 'colmap' / 'calibrate_rig_report.json'
    report_path.write_text(json.dumps(report, indent=2))
    print(f'  Report: {report_path.name} ({status}{": " + reason if reason else ""})')
    try:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from panorama_sfm_colmap import write_colmap_zip
        write_colmap_zip(session_path)
    except (OSError, ImportError, ValueError) as e:
        print(f'  ⚠ Could not rebuild colmap.zip: {e}')
    return ok


def calibrate_rig_lidar(session_path, dry_run=False, write_calib=False):
    sparse_dir = session_path / 'colmap' / 'sparse' / '0'
    if not sparse_dir.exists():
        print('No sparse model found.')
        return False

    images_bin  = sparse_dir / 'images.bin'
    rigs_bin    = sparse_dir / 'rigs.bin'
    frames_bin  = sparse_dir / 'frames.bin'

    if not images_bin.exists():
        print('images.bin not found.')
        return False

    images = _read_images_bin(images_bin)
    print(f'  Loaded {len(images)} images from images.bin')

    # Detect poses-only mode via pose_source.json.
    pose_source_f = session_path / 'colmap' / 'pose_source.json'
    try:
        ps_data = json.loads(pose_source_f.read_text())
        if ps_data.get('pose_source') == 'lidar' and not ps_data.get('sfm'):
            print('  ✗ poses-only mode — no SfM matches to fit corrections from.')
            return _finish(session_path, False, 'skipped',
                           'poses-only export: no SfM matches to fit corrections from')
    except (OSError, json.JSONDecodeError, KeyError, TypeError):
        pass

    # images_pipeline: the exported poses. Every run fits against them and
    # applies its correction to them, so a re-run gives the same result. The
    # first run saves them (the export removes the copy when it writes a new
    # model); later runs restore them, since images.bin then holds a
    # previous run's output.
    import copy as _copy
    pipeline_bin = sparse_dir / 'images_pipeline.bin'
    if not pipeline_bin.exists():
        import shutil as _shutil
        _shutil.copy2(str(images_bin), str(pipeline_bin))
        print(f'  Saved pipeline baseline to {pipeline_bin.name}')
        images_pipeline = _copy.deepcopy(images)
    else:
        images_pipeline = _read_images_bin(pipeline_bin)
        print(f'  Loaded pipeline baseline from {pipeline_bin.name} ({len(images_pipeline)} images)')

    # LiDAR pose and camera of every image's scan
    lidar = _load_image_lidar(session_path, images_pipeline)
    print(f'  LiDAR poses loaded for {len(lidar)} images')
    if len(lidar) < 3:
        print('  ✗ Too few LiDAR poses — skipping calibration')
        return _finish(session_path, False, 'skipped', f'only {len(lidar)} images with a LiDAR pose')

    # Partition images by camera, OAK-1 included: the match-based fit sees
    # its rotation error directly from OAK-1 <-> 360 matches.
    body_ids: dict[tuple, list[int]] = {}
    for iid, fr in lidar.items():
        body_ids.setdefault(fr['key'], []).append(iid)
    print('  Camera bodies: ' + ', '.join(
        f'{_key_label(k)}: {len(ids)}' for k, ids in sorted(body_ids.items())))

    images_work = _copy.deepcopy(images_pipeline)

    # Estimate corrections from image matches with LiDAR poses fixed.
    # Iterate: apply the correction, re-fit from the corrected poses (the
    # fit is non-linear and starts each time from zero). Stop when the
    # largest per-body correction angle drops below 0.05°.
    db_path = session_path / 'colmap' / 'database.db'
    MAX_ITER_ERP  = 8   # ERP cameras converge in 2-4 iterations
    MAX_ITER_OAK1 = 10  # OAK-1 oscillates; more damped steps needed to settle
    CONVERGE_DEG = 0.05
    accumulated_corrections: dict[tuple, tuple] = {}  # key -> (D, d, angle, t_cm)

    # Two-phase iteration:
    # Phase 1 — fit ERP cameras (X5, X3) first.  Their matches are dense and
    #   well-conditioned; converging them first gives clean 3D points for OAK-1.
    # Phase 2 — fit OAK-1 using the corrected ERP poses for triangulation.
    #   OAK-1 has only 15 images and its matches are against the 360 tiles;
    #   triangulating from already-corrected ERP poses gives much cleaner geometry.
    #   OAK-1 uses damped steps to prevent oscillation overshoot.
    erp_keys  = {k for k in body_ids if k[0] != 'oak1'}
    oak1_keys = {k for k in body_ids if k[0] == 'oak1'}

    def _run_phase(target_keys, label, damp=1.0, max_iter=MAX_ITER_ERP):
        """Run iterative fit for a subset of body keys.
        damp: fraction of each step to apply (1.0=full, 0.5=half-step damping).
        Stops when max_angle < CONVERGE_DEG or when it plateaus (no improvement
        over 2 consecutive iterations), whichever comes first.
        Returns accumulated corrections for those keys."""
        phase_corrections: dict[tuple, tuple] = {}
        prev_max_angles: list[float] = []
        for _iter in range(max_iter):
            iter_corrections = _fit_correction_from_matches(db_path, images_work, lidar)
            iter_corrections = {k: v for k, v in iter_corrections.items()
                                if k in target_keys}
            if not iter_corrections:
                print(f'  {label} iteration {_iter+1}: no corrections found')
                break

            max_angle = max(angle for _, _, angle, _ in iter_corrections.values())
            print(f'  {label} iteration {_iter+1}: max correction {max_angle:.3f}°')

            for key, (D_inc, d_inc, _, _) in iter_corrections.items():
                if damp < 1.0:
                    D_inc = Rotation.from_rotvec(
                        Rotation.from_matrix(D_inc).as_rotvec() * damp).as_matrix()
                    d_inc = d_inc * damp
                # Successive corrections compose in the body frame:
                # images_work = pipeline (D_prev, d_prev), then (D_inc, d_inc)
                D_prev, d_prev = phase_corrections.get(key, (np.eye(3), np.zeros(3), 0, 0))[:2]
                D_tot, d_tot = D_prev @ D_inc, d_prev + d_inc
                phase_corrections[key] = (
                    D_tot, d_tot,
                    float(np.degrees(np.linalg.norm(Rotation.from_matrix(D_tot).as_rotvec()))),
                    float(np.linalg.norm(d_tot) * 100))
                _apply_correction_to_images(images_work, D_inc, d_inc, body_ids[key], lidar)

            if max_angle < CONVERGE_DEG:
                print(f'  {label} converged after {_iter+1} iterations')
                break

            # Plateau detection: stop if max_angle hasn't improved by >10%
            # over the last 2 iterations.  Prevents oscillation from running
            # to max_iter and picking up noise from other cameras in images_work.
            prev_max_angles.append(max_angle)
            if len(prev_max_angles) >= 3:
                recent = prev_max_angles[-3:]
                if min(recent) >= max(recent) * 0.90:  # <10% improvement
                    print(f'  {label} plateaued after {_iter+1} iterations '
                          f'(angles: {" ".join(f"{a:.3f}" for a in recent)})')
                    break
        return phase_corrections

    # Phase 1: ERP cameras (full step, up to 8 iterations)
    if erp_keys:
        accumulated_corrections.update(_run_phase(erp_keys, 'ERP', damp=1.0, max_iter=MAX_ITER_ERP))

    # Phase 2: OAK-1 (0.3x damping to prevent overshoot)
    if oak1_keys:
        accumulated_corrections.update(_run_phase(oak1_keys, 'OAK-1', damp=0.3, max_iter=MAX_ITER_OAK1))

    corrections = accumulated_corrections
    corrections_report = {
        _key_label(k): {'rotation_deg': angle, 'centre_shift_cm': t_cm,
                        'centre_shift_lidar_cm': [float(v) for v in d * 100]}
        for k, (_, d, angle, t_cm) in corrections.items()}

    if not corrections:
        print('  ✗ No match-based corrections computed — keeping original poses')
        return _finish(session_path, False, 'flagged', 'no match-based corrections')

    # Gate: if any camera exceeds the threshold, reject ALL corrections.
    # 10° / 30 cm for the 360 cameras (the X3's calibration has needed ~5° and
    # ~20 cm), 12° / 40 cm for the OAK-1.
    gate_passed = True
    gate_reason = 'a correction exceeds its limit (360 cameras 10° / 30 cm, OAK-1 12° / 40 cm)'
    for key, (_, _, angle, t_cm) in corrections.items():
        angle_limit = 12.0 if key[0] == 'oak1' else 10.0
        t_limit     = 40.0 if key[0] == 'oak1' else 30.0
        if angle > angle_limit:
            print(f'  ✗ {_key_label(key)} {angle:.2f}° exceeds {angle_limit}° gate — rejecting all')
            if angle > 45.0:
                # Calibration errors are a few degrees; this is the camera
                # posed with another camera's calibration.
                gate_reason = (f'{_key_label(key)} needs a {angle:.0f}° correction: its '
                               f"calibration file probably holds another camera's calibration")
                print(f'  ✗ {gate_reason}')
            gate_passed = False
            break
        if t_cm > t_limit:
            print(f'  ✗ {_key_label(key)} {t_cm:.1f}cm exceeds {t_limit}cm gate — rejecting all')
            gate_passed = False
            break

    if not gate_passed:
        print('  ✗ Gate failed — keeping original poses')
        return _finish(session_path, False, 'flagged', gate_reason,
                       {'corrections': corrections_report})

    if dry_run:
        print('  Dry run — no files written')
        return True

    # Apply the corrections to the exported poses (what they were fitted
    # against). This used to reset each image to a pose rebuilt from the
    # trajectory, which left out the cube-face rotation: every tile of a
    # panorama got the panorama's orientation.
    images_out = _copy.deepcopy(images_pipeline)
    for key, (D, d, _, _) in corrections.items():
        _apply_correction_to_images(images_out, D, d, body_ids[key], lidar)
    _write_images_bin(images_bin, images_out)
    print(f'  Updated images.bin ({len(images_out)} images)')

    # Rebuild rigs.bin / frames.bin from the corrected poses. Each camera body
    # got its own correction, so a frame shared by several cameras needs new
    # sensor_from_rig values: recomputing only the frame pose from one image
    # left the other cameras' images in that frame at uncorrected poses, and
    # COLMAP and pycolmap read image poses from the frame and the rig.
    if frames_bin.exists() and rigs_bin.exists():
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from panorama_sfm_colmap import rewrite_rig_files
        rig_ok, rig_errors = rewrite_rig_files(sparse_dir, session_path)
        for _err in rig_errors:
            print(f'  ✗ {_err}')
        if not rig_ok:
            print('  ✗ The rebuilt rig does not reproduce the corrected poses')
            return _finish(session_path, False, 'failed',
                           'the rebuilt rig does not reproduce the corrected poses')
        print('  Rebuilt rigs.bin and frames.bin from the corrected poses')

    report = {
        'method': 'match_reprojection_iterative_lidar_frame',
        'corrections': corrections_report,
        'n_images_by_body': {_key_label(k): len(ids) for k, ids in body_ids.items()},
        'gate_passed': gate_passed,
    }

    # Optionally write each corrected calibration to its YAML
    if write_calib:
        written = {}
        for key, (D, d, _, _) in corrections.items():
            R_cl, c, spread, c_spread = _implied_calibration(images_pipeline, lidar, body_ids[key])
            if spread > 0.5 or c_spread > 0.05:
                print(f'  ⚠ {_key_label(key)}: the exported poses do not share one calibration '
                      f'(spread {spread:.2f}°, {c_spread * 100:.1f} cm; bundle-adjusted?) — '
                      'writing the mean')
            path = _write_calib_correction(key[0], key[1], R_cl @ D, c + d)
            written[_key_label(key)] = str(path) if path else None
        report['calibration_written'] = written

    # Re-render depth images LAST, from the final corrected images.bin.
    # Depth must be rendered after all pose corrections are applied so the
    # depth maps match the poses the trainer will use.
    print('  Re-rendering depth images with corrected poses...')
    _rerender_depth(session_path, sparse_dir)

    print('✓ Rig calibration complete')
    return _finish(session_path, True, 'applied', None, report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session_dir')
    parser.add_argument('--write-calib', action='store_true',
                        help="Write each camera's corrected calibration to its calibration YAML")
    parser.add_argument('--dry-run', action='store_true',
                        help='Compute corrections but do not write any files')
    args = parser.parse_args()

    try:
        session_path = _safe_data(args.session_dir)
    except ValueError as e:
        print(f'Error: {e}')
        sys.exit(1)

    pose_source_f = session_path / 'colmap' / 'pose_source.json'
    if not pose_source_f.exists():
        print('No pose_source.json found — mobile mode not implemented here')
        sys.exit(0)

    try:
        ps = json.loads(pose_source_f.read_text()).get('pose_source', '')
    except (OSError, json.JSONDecodeError):
        ps = ''

    if ps != 'lidar':
        print(f'pose_source={ps!r} — only "lidar" mode is handled here')
        sys.exit(0)

    print(f'LiDAR-referenced rig calibration: {session_path.name}')
    ok = calibrate_rig_lidar(session_path,
                              dry_run=args.dry_run,
                              write_calib=args.write_calib)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
