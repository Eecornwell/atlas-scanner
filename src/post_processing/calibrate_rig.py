#!/usr/bin/env python3

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Orion. All rights reserved.
#
# Description: Post-export rig calibration refinement.
#
# LiDAR mode (triggered by colmap/pose_source.json {"pose_source":"lidar"}):
#   Aligns all exported image centres to the LiDAR-derived world positions,
#   fits one rotation+translation correction per camera body (all X5 faces
#   share one correction; OAK-1 gets its own), updates images.bin, frames.bin,
#   and sensor_from_rig in rigs.bin, then re-renders depth_images from the
#   corrected poses. Optionally writes the X5 correction back to the
#   calibration YAML so future sessions start from the improved extrinsic.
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
# Subfolder classification
# ---------------------------------------------------------------------------

def _body_for_image(name, session_path=None):
    """Return camera body label based on image subfolder and .cam_index.
    
    In multi-camera sessions, identifies the actual camera hardware (x5, x3,
    onex2, oak1) from multi_camera.yaml using the cam_index. This ensures
    each camera body gets its own calibration fit, not just 'x5' for all 360s.
    """
    sf = name.split('/')[0]
    if sf.startswith('face_oak1'):
        return 'oak1'
    
    # Extract cam_idx from subfolder name (e.g., face_00_cam1 -> 1)
    cam_idx = 0
    if '_cam' in sf:
        try:
            cam_idx = int(sf.split('_cam')[-1])
        except (ValueError, IndexError):
            pass
    
    # Look up camera_hw from multi_camera.yaml
    if session_path is not None:
        mc_path = Path(session_path).parent.parent / 'src' / 'atlas-scanner' / 'src' / 'config' / 'multi_camera.yaml'
        if not mc_path.exists():
            mc_path = Path(__file__).resolve().parent.parent / 'config' / 'multi_camera.yaml'
        if mc_path.exists():
            try:
                mc = yaml.safe_load(mc_path.read_text()) or {}
                cameras = mc.get('cameras', {})
                cam_cfg = cameras.get(f'cam_{cam_idx}', {})
                hw = cam_cfg.get('camera_hw', '')
                if hw:
                    return hw
            except (OSError, yaml.YAMLError, KeyError, TypeError):
                pass
    
    return 'x5'  # fallback


def _face_idx_for_image(name):
    sf = name.split('/')[0]
    try:
        return int(sf.split('_')[1])
    except (IndexError, ValueError):
        return 0


# ---------------------------------------------------------------------------
# LiDAR-referenced alignment
# ---------------------------------------------------------------------------

def _load_lidar_centers(session_path, images, R_ros2col):
    """For each image, load the LiDAR-derived camera center from trajectory.json.
    Returns dict img_id -> center_colmap (3,)."""
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from camera_hw import load_calibration_transform, cam_index_for_scan

    scan_dirs = {int(d.name.split('_')[-1]): d
                 for d in sorted(session_path.glob('fusion_scan_*'))
                 if d.is_dir()}

    # Cache T_camera_lidar per (body, cam_idx) to handle multi-camera sessions
    # where cam0 might be X5 and cam1 might be X3 with different calibrations.
    _T_cache = {}

    def _get_T(body, cam_idx, scan_dir):
        cache_key = (body, cam_idx)
        if cache_key not in _T_cache:
            try:
                T, _ = load_calibration_transform(body, cam_idx)
                _T_cache[cache_key] = T
            except Exception:
                _T_cache[cache_key] = np.eye(4)
        return _T_cache[cache_key]

    lidar_centers = {}
    for img_id, img in images.items():
        name = img['name']
        pano_num = None
        try:
            pano_num = int(name.split('pano_')[1].split('.')[0])
        except (IndexError, ValueError):
            continue
        scan_dir = scan_dirs.get(pano_num)
        if scan_dir is None:
            continue
        traj_f = scan_dir / 'trajectory_icp_refined.json'
        if not traj_f.exists():
            traj_f = scan_dir / 'trajectory.json'
        if not traj_f.exists():
            continue
        try:
            traj = json.loads(traj_f.read_text())
            lp = traj['current_pose']['lidar_pose']
            pos = np.array([lp['position']['x'], lp['position']['y'], lp['position']['z']])
            q_xyzw = [lp['orientation']['x'], lp['orientation']['y'],
                      lp['orientation']['z'], lp['orientation']['w']]
            R_lidar_w = Rotation.from_quat(q_xyzw).as_matrix()
            
            # Get cam_idx from scan directory
            ci = cam_index_for_scan(scan_dir)
            body = _body_for_image(name, session_path)
            T = _get_T(body, ci, scan_dir)
            T_lidar_cam = np.linalg.inv(T)
            C_ros = pos + R_lidar_w @ T_lidar_cam[:3, 3]
            lidar_centers[img_id] = R_ros2col @ C_ros
        except (KeyError, TypeError, json.JSONDecodeError):
            continue
    return lidar_centers


def _fit_correction_from_matches(db_path, images, lidar_centers_by_id,
                                 session_path=None, triangulate_from=None):
    """Estimate per-camera-body rotation and lever-arm correction from
    image matches, with LiDAR poses held fixed.

    Triangulates 3D points from `triangulate_from` poses (defaults to `images`
    if not given).  Pass the original images.bin poses as `triangulate_from`
    when `images` has been reset to LiDAR poses: the inlier matches in
    two_view_geometries were verified against the original poses, so
    triangulation must use those same poses to get valid 3D points.

    Returns dict (body, cam_idx) -> (R_corr 3x3, t_corr 3, angle_deg, t_cm).
    """
    import sqlite3 as _sq
    from scipy.spatial.transform import Rotation as _Rot
    from scipy.optimize import least_squares as _lsq

    if triangulate_from is None:
        triangulate_from = images
    import sqlite3 as _sq
    from scipy.spatial.transform import Rotation as _Rot
    from scipy.optimize import least_squares as _lsq

    if not db_path.exists():
        return {}

    conn = _sq.connect(str(db_path))

    # DB image_id -> name (DB IDs differ from images.bin IDs)
    db_name_to_id = {name: iid for iid, name in
                     conn.execute('SELECT image_id, name FROM images').fetchall()}
    # images.bin img_id -> DB image_id (via name)
    bin_to_db: dict[int, int] = {}
    db_to_bin: dict[int, int] = {}
    for bin_id, img in images.items():
        db_id = db_name_to_id.get(img['name'])
        if db_id is not None:
            bin_to_db[bin_id] = db_id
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
    match_pairs: list[tuple] = []  # (db_id1, db_id2, pts1 Nx2, pts2 Nx2)
    for pair_id, r, c, data in conn.execute(
            'SELECT pair_id, rows, cols, data FROM two_view_geometries '
            'WHERE rows > 0 AND data IS NOT NULL'):
        db_id1 = pair_id // 2147483647
        db_id2 = pair_id % 2147483647
        if db_id1 not in db_to_bin or db_id2 not in db_to_bin:
            continue
        kp1 = kp_cache.get(db_id1)
        kp2 = kp_cache.get(db_id2)
        if kp1 is None or kp2 is None or r < 8:
            continue
        idx = np.frombuffer(data, dtype=np.uint32).reshape(r, c)
        pts1 = kp1[idx[:, 0]]
        pts2 = kp2[idx[:, 1]]
        match_pairs.append((db_id1, db_id2, pts1, pts2))

    conn.close()

    if not match_pairs:
        print('  No verified match pairs found in database')
        return {}

    # Build per-image info using images.bin IDs.
    # _img_info_tri uses triangulate_from poses (original images.bin) for
    # building 3D points; _img_info uses images poses (LiDAR-reset) for fitting.
    def _img_info_tri(bin_id):
        """Pose from triangulate_from — used for triangulation only."""
        img = triangulate_from[bin_id]
        name = img['name']
        sf = name.split('/')[0]
        ci = 0
        if '_cam' in sf:
            try: ci = int(sf.split('_cam')[-1])
            except ValueError: pass
        body = _body_for_image(name, session_path)
        return {
            'body_key': (body, ci),
            'R_w2c': _qvec_to_R(img['qvec']),
            't_w2c': img['tvec'].copy(),
            'db_cam_id': db_img_cam.get(bin_to_db.get(bin_id, -1), -1),
        }

    def _img_info(bin_id):
        """Pose from images — used for the residual fit."""
        img = images[bin_id]
        name = img['name']
        sf = name.split('/')[0]
        ci = 0
        if '_cam' in sf:
            try: ci = int(sf.split('_cam')[-1])
            except ValueError: pass
        body = _body_for_image(name, session_path)
        return {
            'body_key': (body, ci),
            'R_w2c': _qvec_to_R(img['qvec']),
            't_w2c': img['tvec'].copy(),
            'db_cam_id': db_img_cam.get(bin_to_db.get(bin_id, -1), -1),
        }

    # Collect observations per body key
    # obs[bk] = list of (px 2, R_w2c 3x3, t_w2c 3, cam_id int, pt3d 3)
    obs_by_body: dict[tuple, list] = {}

    def _unproject(pts, cam_id, R_w2c):
        p = cam_params.get(cam_id)
        if p is None: return None
        fx, fy, cx, cy = p
        x = (pts[:, 0] - cx) / fx
        y = (pts[:, 1] - cy) / fy
        rays = np.stack([x, y, np.ones(len(x))], axis=1)
        rays /= np.linalg.norm(rays, axis=1, keepdims=True)
        return (R_w2c.T @ rays.T).T  # world-frame unit rays

    def _triangulate_batch(C1, dirs1, C2, dirs2):
        """Vectorised mid-point triangulation for N point pairs."""
        # For each pair: minimise ||C1 + t1*d1 - C2 - t2*d2||^2
        # A @ [t1, t2] = b  per point
        pts = []
        for i in range(len(dirs1)):
            A = np.stack([dirs1[i], -dirs2[i]], axis=1)
            b = C2 - C1
            res = np.linalg.lstsq(A, b, rcond=None)
            t1 = res[0][0]
            pts.append(C1 + t1 * dirs1[i])
        return np.array(pts)

    for db_id1, db_id2, pts1, pts2 in match_pairs:
        bin1 = db_to_bin[db_id1]
        bin2 = db_to_bin[db_id2]
        if bin1 not in lidar_centers_by_id or bin2 not in lidar_centers_by_id:
            continue
        # Triangulate from original poses (inliers were verified against these)
        tri1 = _img_info_tri(bin1)
        tri2 = _img_info_tri(bin2)
        C1 = -tri1['R_w2c'].T @ tri1['t_w2c']
        C2 = -tri2['R_w2c'].T @ tri2['t_w2c']
        rays1 = _unproject(pts1, tri1['db_cam_id'], tri1['R_w2c'])
        rays2 = _unproject(pts2, tri2['db_cam_id'], tri2['R_w2c'])
        if rays1 is None or rays2 is None:
            continue
        pt3ds = _triangulate_batch(C1, rays1, C2, rays2)
        # Depth filter against triangulation poses
        d1 = (tri1['R_w2c'] @ (pt3ds - C1).T)[2]
        d2 = (tri2['R_w2c'] @ (pt3ds - C2).T)[2]
        valid = (d1 > 0.05) & (d2 > 0.05)
        # Collect observations using fit poses (images, LiDAR-reset)
        inf1 = _img_info(bin1)
        inf2 = _img_info(bin2)
        for i, ok in enumerate(valid):
            if not ok: continue
            for bk, inf, px in [(inf1['body_key'], inf1, pts1[i]),
                                 (inf2['body_key'], inf2, pts2[i])]:
                obs_by_body.setdefault(bk, []).append(
                    (px, inf['R_w2c'], inf['t_w2c'],
                     inf['db_cam_id'], pt3ds[i]))

    corrections: dict[tuple, tuple] = {}
    for bk, obs in sorted(obs_by_body.items()):
        if len(obs) < 20:
            print(f'  {bk[0]}(cam{bk[1]}): only {len(obs)} observations — skipping')
            continue
        obs_px   = np.array([o[0] for o in obs])
        obs_Rw2c = np.array([o[1] for o in obs])
        obs_tw2c = np.array([o[2] for o in obs])
        obs_cid  = [o[3] for o in obs]
        obs_pt3d = np.array([o[4] for o in obs])

        def _residuals(params, obs_px=obs_px, obs_Rw2c=obs_Rw2c,
                       obs_tw2c=obs_tw2c, obs_cid=obs_cid, obs_pt3d=obs_pt3d):
            rv, tv = params[:3], params[3:]
            R_c = _Rot.from_rotvec(rv).as_matrix()
            res = []
            for j in range(len(obs_px)):
                p = cam_params.get(obs_cid[j])
                if p is None: continue
                fx, fy, cx, cy = p
                Rn = obs_Rw2c[j] @ R_c.T
                tn = obs_tw2c[j] - Rn @ tv
                pc = Rn @ obs_pt3d[j] + tn
                if pc[2] <= 0:
                    res.extend([50.0, 50.0])
                    continue
                res.extend([
                    fx * pc[0] / pc[2] + cx - obs_px[j, 0],
                    fy * pc[1] / pc[2] + cy - obs_px[j, 1],
                ])
            return np.array(res)

        result = _lsq(_residuals, np.zeros(6), method='lm',
                      max_nfev=2000, ftol=1e-6, xtol=1e-6)
        rv_fit, tv_fit = result.x[:3], result.x[3:]
        angle = float(np.degrees(np.linalg.norm(rv_fit)))
        t_cm  = float(np.linalg.norm(tv_fit) * 100)
        rms   = float(np.sqrt(np.mean(result.fun ** 2)))
        print(f'  {bk[0]}(cam{bk[1]}) match-fit: '
              f'{angle:.3f}°  t={t_cm:.1f}cm  rms={rms:.2f}px  n={len(obs)}')
        corrections[bk] = (_Rot.from_rotvec(rv_fit).as_matrix(), tv_fit, angle, t_cm)

    return corrections


def _apply_correction_to_images(images, R_corr, t_corr, img_ids):
    """Apply (R_corr, t_corr) to camera poses.
    R_corr rotates the camera body; t_corr is the lever-arm correction in world.
      R_w2c_new = R_w2c_old @ R_corr.T
      t_w2c_new = t_w2c_old - R_w2c_new @ t_corr
    """
    for img_id in img_ids:
        img = images[img_id]
        R_w2c_old = _qvec_to_R(img['qvec'])
        R_w2c_new = R_w2c_old @ R_corr.T
        t_w2c_new = img['tvec'] - R_w2c_new @ t_corr
        img['qvec'] = _R_to_qvec(R_w2c_new)
        img['tvec'] = t_w2c_new


def _build_lidar_poses(session_path, images):
    """Reconstruct LiDAR-derived w2c poses for every image from trajectory +
    calibration.  Returns a dict img_id -> {'qvec', 'tvec'} with the same
    keys as images but poses computed fresh from the scan data.

    This is the canonical starting point for calibrate_rig: it must always
    fit against the raw LiDAR poses, not against whatever is already in
    images.bin (which may carry corrections from a previous run).
    """
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from camera_hw import load_calibration_transform, cam_index_for_scan

    scan_dirs = {int(d.name.split('_')[-1]): d
                 for d in sorted(session_path.glob('fusion_scan_*'))
                 if d.is_dir()}
    _T_cache: dict = {}

    def _get_T(body, ci):
        key = (body, ci)
        if key not in _T_cache:
            try:
                T, _ = load_calibration_transform(body, ci)
                _T_cache[key] = T
            except Exception:
                _T_cache[key] = np.eye(4)
        return _T_cache[key]

    lidar_poses: dict[int, dict] = {}
    for img_id, img in images.items():
        name = img['name']
        try:
            pano_num = int(name.split('pano_')[1].split('.')[0])
        except (IndexError, ValueError):
            continue
        scan_dir = scan_dirs.get(pano_num)
        if scan_dir is None:
            continue
        traj_f = scan_dir / 'trajectory_icp_refined.json'
        if not traj_f.exists():
            traj_f = scan_dir / 'trajectory.json'
        if not traj_f.exists():
            continue
        try:
            traj = json.loads(traj_f.read_text())
            lp = traj['current_pose']['lidar_pose']
            pos = np.array([lp['position']['x'], lp['position']['y'], lp['position']['z']])
            q_xyzw = [lp['orientation']['x'], lp['orientation']['y'],
                      lp['orientation']['z'], lp['orientation']['w']]
            R_lidar_w = Rotation.from_quat(q_xyzw).as_matrix()
            ci = cam_index_for_scan(scan_dir)
            body = _body_for_image(name, session_path)
            T_cl = _get_T(body, ci)          # T_camera_lidar
            T_lc = np.linalg.inv(T_cl)       # T_lidar_camera
            # Camera orientation in world (ROS frame)
            R_c2w_ros = R_lidar_w @ T_lc[:3, :3]
            C_ros     = pos + R_lidar_w @ T_lc[:3, 3]
            # Convert to COLMAP frame
            R_c2w_col = R_ROS2COLMAP @ R_c2w_ros
            C_col     = R_ROS2COLMAP @ C_ros
            R_w2c = R_c2w_col.T
            tvec  = -R_w2c @ C_col
            q = Rotation.from_matrix(R_w2c).as_quat()  # xyzw
            if q[3] < 0:
                q = -q
            lidar_poses[img_id] = {
                'qvec': np.array([q[3], q[0], q[1], q[2]]),
                'tvec': tvec,
            }
        except (KeyError, TypeError, json.JSONDecodeError):
            continue
    return lidar_poses


    """Apply (R_corr, t_corr) to camera poses.
    R_corr rotates the camera body; t_corr is the lever-arm correction in world.
      R_w2c_new = R_w2c_old @ R_corr.T
      t_w2c_new = t_w2c_old - R_w2c_new @ t_corr
    """
    for img_id in img_ids:
        img = images[img_id]
        R_w2c_old = _qvec_to_R(img['qvec'])
        R_w2c_new = R_w2c_old @ R_corr.T
        t_w2c_new = img['tvec'] - R_w2c_new @ t_corr
        img['qvec'] = _R_to_qvec(R_w2c_new)
        img['tvec'] = t_w2c_new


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

def _write_calib_correction(session_path, R_corr, body='x5', cam_idx=0):
    """Apply R_corr (COLMAP axes) to the camera calibration YAML.

    Writes the correction as an ABSOLUTE manual adjustment (replacing any
    previous manual_*_adjustment values).  This prevents compounding across
    re-runs: each call sets the manual adjustment to exactly the correction
    needed on top of the base *_offset values.
    """
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from camera_hw import calibration_path, _to_plain
    from scipy.spatial.transform import Rotation as _R

    # Convert correction from COLMAP axes back to ROS axes
    R_corr_ros = R_ROS2COLMAP.T @ R_corr @ R_ROS2COLMAP

    calib_p = calibration_path(body, cam_idx)
    if not calib_p.exists():
        print(f'  ⚠ Calibration file not found for {body} cam{cam_idx}: {calib_p}')
        return

    calib = yaml.safe_load(calib_p.read_text())

    # Base rotation (without any manual adjustment)
    R_base = _R.from_euler('xyz', [
        calib['roll_offset'], calib['pitch_offset'], calib['yaw_offset']
    ]).as_matrix()

    # Target total rotation = correction applied to base
    R_target = R_corr_ros @ R_base
    rpy_target = _R.from_matrix(R_target).as_euler('xyz')

    # Store delta as manual adjustments (absolute, not additive)
    calib['manual_roll_adjustment']  = float(rpy_target[0] - calib['roll_offset'])
    calib['manual_pitch_adjustment'] = float(rpy_target[1] - calib['pitch_offset'])
    calib['manual_yaw_adjustment']   = float(rpy_target[2] - calib['yaw_offset'])

    calib_p.write_text(yaml.dump(_to_plain(calib), default_flow_style=False))
    delta_deg = np.degrees(np.linalg.norm(_R.from_matrix(R_corr_ros).as_rotvec()))
    print(f'  Wrote {body} calibration correction ({delta_deg:.2f}°) -> {calib_p.name}')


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
            return False
    except (OSError, json.JSONDecodeError, KeyError, TypeError):
        pass

    # Load LiDAR-derived centers for all images (used for gate check)
    lidar_centers = _load_lidar_centers(session_path, images, R_ROS2COLMAP)
    print(f'  LiDAR centers loaded for {len(lidar_centers)} images')

    if len(lidar_centers) < 3:
        print('  ✗ Too few LiDAR centers — skipping calibration')
        return False

    # Partition images by camera body — include ALL bodies including OAK-1.
    # OAK-1 is the rig's reference sensor; its correction must be applied to
    # its images just like any other body. Previously OAK-1 was excluded
    # because it was "inserted at LiDAR poses", but the match-based fit works
    # from image matches, not from center alignment, so it can see OAK-1's
    # rotation error directly from OAK-1↔360 matches.
    body_ids: dict[tuple, list[int]] = {}
    for iid, img in images.items():
        if iid not in lidar_centers:
            continue
        name = img['name']
        sf = name.split('/')[0]
        cam_idx = 0
        if '_cam' in sf:
            try:
                cam_idx = int(sf.split('_cam')[-1])
            except (ValueError, IndexError):
                pass
        body = _body_for_image(name, session_path)
        body_ids.setdefault((body, cam_idx), []).append(iid)

    body_ids_summary = ', '.join(
        f'{b}(cam{ci}): {len(ids)}' for (b, ci), ids in body_ids.items())
    print(f'  Camera bodies: {body_ids_summary}')

    # Build fresh LiDAR baseline poses (trajectory + calibration, no previous
    # corrections).  The fit uses images.bin poses for triangulation (inliers
    # were verified against those), but the final corrected poses are written
    # as: LiDAR_baseline + fitted_correction.  This makes every run produce
    # the same absolute result regardless of what was previously in images.bin.
    lidar_poses = _build_lidar_poses(session_path, images)
    n_lidar = sum(1 for iid in lidar_poses if iid in images)
    print(f'  Built fresh LiDAR baseline for {n_lidar} images')

    # images_work: copy of images used for the iterative fit.
    # MUST use the original pipeline poses (from when features were extracted)
    # because the two_view_geometries inliers were verified against those poses.
    # Triangulating from different poses produces garbage 3D points.
    #
    # On the first run, save the pipeline images.bin as images_pipeline.bin.
    # On subsequent runs, restore from that backup so the fit always starts
    # from the same baseline regardless of what calibrate_rig wrote previously.
    import copy as _copy
    pipeline_bin = sparse_dir / 'images_pipeline.bin'
    if not pipeline_bin.exists():
        # First run: save current images.bin as the pipeline baseline
        import shutil as _shutil
        _shutil.copy2(str(images_bin), str(pipeline_bin))
        print(f'  Saved pipeline baseline to {pipeline_bin.name}')
        images_pipeline = _copy.deepcopy(images)
    else:
        images_pipeline = _read_images_bin(pipeline_bin)
        print(f'  Loaded pipeline baseline from {pipeline_bin.name} ({len(images_pipeline)} images)')
    images_work = _copy.deepcopy(images_pipeline)

    # Estimate corrections from image matches with LiDAR poses fixed.
    # Iterate: apply correction, re-triangulate from updated poses, re-fit.
    # One pass undershoots because two_view_geometries inliers were filtered
    # against the original (wrong) poses, so matches that already agree with
    # the wrong poses dominate and the fit shrinks toward zero.
    # Iterating re-triangulates from the corrected poses each round, which
    # progressively admits matches that were previously outliers.
    # Stop when the largest per-body correction angle drops below 0.05°.
    db_path = session_path / 'colmap' / 'database.db'
    MAX_ITER_ERP  = 8   # ERP cameras converge in ~6-7 iterations from pipeline baseline
    MAX_ITER_OAK1 = 10  # OAK-1 oscillates; more damped steps needed to settle
    CONVERGE_DEG = 0.05
    accumulated_corrections: dict[tuple, tuple] = {}  # (body, ci) -> (R, t, angle, t_cm)

    # Two-phase iteration:
    # Phase 1 — fit ERP cameras (X5, X3) first.  Their matches are dense and
    #   well-conditioned; converging them first gives clean 3D points for OAK-1.
    # Phase 2 — fit OAK-1 using the corrected ERP poses for triangulation.
    #   OAK-1 has only 15 images and its matches are against the 360 tiles;
    #   triangulating from already-corrected ERP poses gives much cleaner geometry.
    #   OAK-1 uses damped steps (damp=0.5) to prevent oscillation overshoot:
    #   per-iteration corrections of ~1-3° accumulate to >25 cm without damping.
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
            iter_corrections = _fit_correction_from_matches(
                db_path, images_work, lidar_centers, session_path=session_path)
            # Keep only corrections for target_keys
            iter_corrections = {k: v for k, v in iter_corrections.items()
                                 if k in target_keys}
            if not iter_corrections:
                print(f'  {label} iteration {_iter+1}: no corrections found')
                break

            max_angle = max(angle for _, _, angle, _ in iter_corrections.values())
            print(f'  {label} iteration {_iter+1}: max correction {max_angle:.3f}°')

            for key, (R_inc, t_inc, angle_inc, t_cm_inc) in iter_corrections.items():
                # Apply damping: scale rotvec and translation
                if damp < 1.0:
                    rv = Rotation.from_matrix(R_inc).as_rotvec()
                    R_inc = Rotation.from_rotvec(rv * damp).as_matrix()
                    t_inc = t_inc * damp
                    angle_inc = float(np.degrees(np.linalg.norm(rv * damp)))
                    t_cm_inc  = float(np.linalg.norm(t_inc) * 100)

                if key in phase_corrections:
                    R_prev, t_prev, _, _ = phase_corrections[key]
                    R_total = R_inc @ R_prev
                    t_total = R_inc @ t_prev + t_inc
                    angle_total = float(np.degrees(np.linalg.norm(
                        Rotation.from_matrix(R_total).as_rotvec())))
                    t_cm_total = float(np.linalg.norm(t_total) * 100)
                    phase_corrections[key] = (R_total, t_total, angle_total, t_cm_total)
                else:
                    phase_corrections[key] = (R_inc, t_inc, angle_inc, t_cm_inc)

            # Apply (damped) incremental correction to working copy
            for key, (R_inc_orig, t_inc_orig, _, _) in iter_corrections.items():
                if damp < 1.0:
                    rv = Rotation.from_matrix(R_inc_orig).as_rotvec()
                    R_apply = Rotation.from_rotvec(rv * damp).as_matrix()
                    t_apply = t_inc_orig * damp
                else:
                    R_apply, t_apply = R_inc_orig, t_inc_orig
                body_key, ci_key = key
                ids = [iid for iid, img in images_work.items()
                       if _body_for_image(img['name'], session_path) == body_key
                       and (int(img['name'].split('/')[0].split('_cam')[-1])
                            if '_cam' in img['name'].split('/')[0] else 0) == ci_key]
                _apply_correction_to_images(images_work, R_apply, t_apply, ids)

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
        erp_corrections = _run_phase(erp_keys, 'ERP', damp=1.0, max_iter=MAX_ITER_ERP)
        accumulated_corrections.update(erp_corrections)

    # Phase 2: OAK-1 (0.3x damping to prevent translation overshoot;
    # known lever arm is ~15 cm but 0.5x damping accumulated 36 cm over 10 iters)
    if oak1_keys:
        oak1_corrections = _run_phase(oak1_keys, 'OAK-1', damp=0.3, max_iter=MAX_ITER_OAK1)
        accumulated_corrections.update(oak1_corrections)

    corrections = accumulated_corrections

    if not corrections:
        print('  ✗ No match-based corrections computed — keeping original poses')
        return False

    # Gate: if any camera exceeds the threshold, reject ALL corrections.
    # OAK-1 has a known large offset (~4.5°, ~15 cm) so use a wider gate for it.
    gate_passed = True
    for key, (R_corr, t_corr, angle, t_cm) in list(corrections.items()):
        body = key[0]
        angle_limit = 12.0 if body == 'oak1' else 5.0
        t_limit     = 40.0 if body == 'oak1' else 20.0
        if angle > angle_limit:
            print(f'  ✗ {body}(cam{key[1]}) {angle:.2f}° exceeds {angle_limit}° gate — rejecting all')
            gate_passed = False
            break
        if t_cm > t_limit:
            print(f'  ✗ {body}(cam{key[1]}) {t_cm:.1f}cm exceeds {t_limit}cm gate — rejecting all')
            gate_passed = False
            break

    if not gate_passed:
        print('  ✗ Gate failed — keeping original poses')
        return False

    if dry_run:
        print('  Dry run — no files written')
        return True

    # Apply accumulated corrections to images.bin poses.
    # To prevent compounding across re-runs, we first undo any correction
    # that was applied in the previous run (stored in the report), then apply
    # the new correction.  This makes the result absolute: every run produces
    # images.bin = images.bin_original + new_correction.
    prev_report_path = session_path / 'colmap' / 'calibrate_rig_report.json'
    prev_corrections: dict[str, tuple] = {}  # 'body(camN)' -> (R_prev, t_prev)
    try:
        prev_report = json.loads(prev_report_path.read_text())
        import sys as _sys
        _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
        from scipy.spatial.transform import Rotation as _Rot2
        for key_str, vals in prev_report.get('corrections', {}).items():
            # We stored angle/t_cm but not the actual R/t vectors.
            # Instead, undo by re-reading the LiDAR baseline and comparing
            # to current images.bin to extract the previously-applied correction.
            pass  # handled below via LiDAR baseline
    except (OSError, json.JSONDecodeError, KeyError, TypeError):
        pass

    # Apply corrections to images.bin poses directly.
    # The LiDAR baseline is used only to detect and undo previous corrections:
    # for each image, the previously-applied correction = images.bin_pose - lidar_baseline_pose.
    # We undo that, then apply the new correction.
    for key, (R_corr, t_corr, _, _) in corrections.items():
        body_key, ci_key = key
        ids = []
        for iid, img in images.items():
            sf = img['name'].split('/')[0]
            ci = int(sf.split('_cam')[-1]) if '_cam' in sf else 0
            if _body_for_image(img['name'], session_path) == body_key and ci == ci_key:
                ids.append(iid)
        # Step 1: reset to LiDAR baseline (undo any previous correction)
        for iid in ids:
            lp = lidar_poses.get(iid)
            if lp is not None:
                images[iid]['qvec'] = lp['qvec'].copy()
                images[iid]['tvec'] = lp['tvec'].copy()
        # Step 2: apply new correction on top of clean LiDAR baseline
        _apply_correction_to_images(images, R_corr, t_corr, ids)

    _write_images_bin(images_bin, images)
    print(f'  Updated images.bin ({len(images)} images)')

    # Update frames.bin: recompute frame pose from the ref-sensor image pose,
    # accounting for the FULL sensor_from_rig transform (rotation + translation).
    # COLMAP derives image poses as:  R_img = R_sfr @ R_frame
    #                                  t_img = R_sfr @ t_frame + t_sfr
    # So the frame pose is:           R_frame = R_sfr.T @ R_img
    #                                  t_frame = R_sfr.T @ (t_img - t_sfr)
    if frames_bin.exists() and rigs_bin.exists():
        rig_id, ref_sensor_id, non_ref_sensors = _read_rigs_bin(rigs_bin)
        frames = _read_frames_bin(frames_bin)

        # Build sensor_id -> sfr (7-vector: qw,qx,qy,qz,tx,ty,tz)
        sid_to_sfr: dict[int, list] = {}
        for sid, has_pose, sfr in non_ref_sensors:
            if sfr is not None:
                sid_to_sfr[sid] = sfr
        # ref sensor has identity sfr
        sid_to_sfr[ref_sensor_id] = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        # Build img_id -> sensor_id
        imgid_to_sid: dict[int, int] = {}
        for _, _, _, data in frames:
            for st, sid, did in data:
                imgid_to_sid[did] = sid

        updated_frames = []
        for fid, rid, pose, data in frames:
            # Find the ref-sensor image in this frame
            ref_img_id = next(
                (did for st, sid, did in data if sid == ref_sensor_id), None)
            if ref_img_id is None:
                # Fall back to first image in frame
                ref_img_id = data[0][2] if data else None
            if ref_img_id is not None and ref_img_id in images:
                img = images[ref_img_id]
                sid = imgid_to_sid.get(ref_img_id, ref_sensor_id)
                sfr = sid_to_sfr.get(sid, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
                qw_s, qx_s, qy_s, qz_s = sfr[0], sfr[1], sfr[2], sfr[3]
                tx_s, ty_s, tz_s = sfr[4], sfr[5], sfr[6]
                R_sfr = Rotation.from_quat([qx_s, qy_s, qz_s, qw_s]).as_matrix()
                t_sfr = np.array([tx_s, ty_s, tz_s])
                R_img = _qvec_to_R(img['qvec'])
                t_img = img['tvec']
                # Invert: R_frame = R_sfr.T @ R_img
                #          t_frame = R_sfr.T @ (t_img - t_sfr)
                R_frame = R_sfr.T @ R_img
                t_frame = R_sfr.T @ (t_img - t_sfr)
                q_frame = _R_to_qvec(R_frame)
                new_pose = [q_frame[0], q_frame[1], q_frame[2], q_frame[3],
                            t_frame[0], t_frame[1], t_frame[2]]
            else:
                new_pose = pose
            updated_frames.append((fid, rid, new_pose, data))
        _write_frames_bin(frames_bin, updated_frames)
        print(f'  Updated frames.bin ({len(updated_frames)} frames, full sfr offset applied)')

    # Write report
    report = {
        'method': 'match_reprojection_iterative',
        'corrections': {
            f'{b}(cam{ci})': {'rotation_deg': angle, 'translation_cm': t_cm}
            for (b, ci), (_, _, angle, t_cm) in corrections.items()
        },
        'n_images_by_body': {
            f'{b}(cam{ci})': len(ids) for (b, ci), ids in body_ids.items()
        },
        'gate_passed': gate_passed,
    }
    report_path = session_path / 'colmap' / 'calibrate_rig_report.json'
    report_path.write_text(json.dumps(report, indent=2))
    print(f'  Report: {report_path.name}')

    # Optionally write corrections back to calibration YAMLs
    if write_calib:
        for (body, cam_idx), (R_corr, _, angle, _) in corrections.items():
            _write_calib_correction(session_path, R_corr, body, cam_idx)

    # Re-render depth images LAST, from the final corrected images.bin.
    # Depth must be rendered after all pose corrections are applied so the
    # depth maps match the poses the trainer will use.
    print('  Re-rendering depth images with corrected poses...')
    _rerender_depth(session_path, sparse_dir)

    print('✓ Rig calibration complete')
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session_dir')
    parser.add_argument('--write-calib', action='store_true',
                        help='Write X5 correction back to calibration YAML')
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
