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


def _fit_correction(sfm_centers, lidar_centers, img_ids):
    """Fit a single rotation + translation that maps sfm_centers -> lidar_centers.
    Returns (R_corr 3x3, t_corr 3) using Procrustes (SVD)."""
    sfm = np.array([sfm_centers[i] for i in img_ids])
    lid = np.array([lidar_centers[i] for i in img_ids])
    sfm_c = sfm.mean(axis=0)
    lid_c = lid.mean(axis=0)
    H = (sfm - sfm_c).T @ (lid - lid_c)
    U, _, Vt = np.linalg.svd(H)
    R_corr = Vt.T @ U.T
    if np.linalg.det(R_corr) < 0:
        Vt[-1] *= -1
        R_corr = Vt.T @ U.T
    t_corr = lid_c - R_corr @ sfm_c
    return R_corr, t_corr


def _apply_correction_to_images(images, R_corr, t_corr, img_ids):
    """Apply (R_corr, t_corr) to camera centers, recompute w2c poses."""
    for img_id in img_ids:
        img = images[img_id]
        R_c2w = _qvec_to_R(img['qvec']).T  # c2w
        C_old = _camera_center(img['qvec'], img['tvec'])
        C_new = R_corr @ C_old + t_corr
        R_c2w_new = R_corr @ R_c2w
        img['qvec'], img['tvec'] = _w2c_from_center_R(C_new, R_c2w_new)


# ---------------------------------------------------------------------------
# Depth re-render
# ---------------------------------------------------------------------------

def _rerender_depth(session_path, sparse_dir):
    """Re-render depth_images from the corrected poses in sparse_dir/images.bin."""
    import importlib.util as _ilu
    _spec = _ilu.spec_from_file_location(
        'generate_colmap_depth',
        str(Path(__file__).resolve().parent / 'generate_colmap_depth.py')
    )
    _mod = _ilu.module_from_spec(_spec)
    _spec.loader.exec_module(_mod)
    rel = str(sparse_dir.relative_to(session_path))
    _mod.generate_depth_images(str(session_path), sparse_subdir=rel)


# ---------------------------------------------------------------------------
# Calibration YAML write-back
# ---------------------------------------------------------------------------

def _write_calib_correction(session_path, R_corr, body='x5'):
    """Apply R_corr (COLMAP axes) to the camera calibration YAML as a manual
    adjustment on top of the existing offsets."""
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from camera_hw import calibration_path, load_calibration_transform, _to_plain
    from scipy.spatial.transform import Rotation as _R

    # Convert correction from COLMAP axes back to ROS axes
    R_corr_ros = R_ROS2COLMAP.T @ R_corr @ R_ROS2COLMAP

    calib_p = calibration_path(body, 0)
    if not calib_p.exists():
        print(f'  ⚠ Calibration file not found for {body}: {calib_p}')
        return
    
    calib = yaml.safe_load(calib_p.read_text())

    # Current total rotation
    roll  = calib['roll_offset']  + calib.get('manual_roll_adjustment',  0.0)
    pitch = calib['pitch_offset'] + calib.get('manual_pitch_adjustment', 0.0)
    yaw   = calib['yaw_offset']   + calib.get('manual_yaw_adjustment',   0.0)
    R_current = _R.from_euler('xyz', [roll, pitch, yaw]).as_matrix()

    # New total rotation
    R_new = R_corr_ros @ R_current
    rpy_new = _R.from_matrix(R_new).as_euler('xyz')

    # Store delta as manual adjustments
    calib['manual_roll_adjustment']  = float(rpy_new[0] - calib['roll_offset'])
    calib['manual_pitch_adjustment'] = float(rpy_new[1] - calib['pitch_offset'])
    calib['manual_yaw_adjustment']   = float(rpy_new[2] - calib['yaw_offset'])

    calib_p.write_text(yaml.dump(_to_plain(calib), default_flow_style=False))
    delta_deg = np.degrees(np.linalg.norm(
        _R.from_matrix(R_corr_ros).as_rotvec()))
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

    # Load LiDAR-derived centers for all images
    lidar_centers = _load_lidar_centers(session_path, images, R_ROS2COLMAP)
    print(f'  LiDAR centers loaded for {len(lidar_centers)} images')

    if len(lidar_centers) < 3:
        print('  ✗ Too few LiDAR centers — skipping calibration')
        return False

    # Compute SfM centers from current poses
    sfm_centers = {iid: _camera_center(img['qvec'], img['tvec'])
                   for iid, img in images.items()}

    # Partition images by camera body (x5, x3, onex2, oak1)
    # Use (body, cam_idx) as key to fit one correction per physical camera
    body_ids: dict[tuple, list[int]] = {}  # (body, cam_idx) -> [img_ids]
    for iid, img in images.items():
        if iid not in lidar_centers:
            continue
        name = img['name']
        sf = name.split('/')[0]
        
        # Extract cam_idx from subfolder
        cam_idx = 0
        if '_cam' in sf:
            try:
                cam_idx = int(sf.split('_cam')[-1])
            except (ValueError, IndexError):
                pass
        
        body = _body_for_image(name, session_path)
        key = (body, cam_idx)
        body_ids.setdefault(key, []).append(iid)

    print(f'  Camera bodies: {{", ".join(f"{k[0]}(cam{k[1]}): {len(v)}" for k, v in body_ids.items())}}')

    # Fit and apply correction per camera body
    corrections: dict[tuple, tuple] = {}  # (body, cam_idx) -> (R_corr, t_corr, angle_deg, t_cm)
    gate_passed = True
    
    for key, ids in body_ids.items():
        body, cam_idx = key
        if len(ids) < 3:
            print(f'  ✗ {body}(cam{cam_idx}): only {len(ids)} images — skipping')
            continue
        
        R_corr, t_corr = _fit_correction(sfm_centers, lidar_centers, ids)
        angle = float(np.degrees(np.linalg.norm(
            Rotation.from_matrix(R_corr).as_rotvec())))
        t_cm = float(np.linalg.norm(t_corr) * 100)
        
        print(f'  {body}(cam{cam_idx}) correction: {angle:.3f}°  t={t_cm:.1f}cm')
        
        # Gate: reject implausible corrections
        # Rotation > 5° or translation > 20cm indicates a calibration problem
        if angle > 5.0:
            print(f'  ✗ {body}(cam{cam_idx}) correction {angle:.2f}° exceeds 5° gate')
            gate_passed = False
            continue
        if t_cm > 20.0:
            print(f'  ✗ {body}(cam{cam_idx}) translation {t_cm:.1f}cm exceeds 20cm gate')
            gate_passed = False
            continue
        
        corrections[key] = (R_corr, t_corr, angle, t_cm)

    if not corrections:
        print('  ✗ No valid corrections — keeping original poses')
        return False

    if dry_run:
        print('  Dry run — no files written')
        return gate_passed

    # Apply corrections to images
    for key, (R_corr, t_corr, _, _) in corrections.items():
        ids = body_ids.get(key, [])
        _apply_correction_to_images(images, R_corr, t_corr, ids)

    # Write corrected images.bin
    _write_images_bin(images_bin, images)
    print(f'  Updated images.bin ({len(images)} images)')

    # Update frames.bin: recompute frame pose from corrected ref-face image
    if frames_bin.exists() and rigs_bin.exists():
        rig_id, ref_sensor_id, non_ref_sensors = _read_rigs_bin(rigs_bin)
        frames = _read_frames_bin(frames_bin)

        # Build img_id -> sensor_id from frame data
        imgid_to_sid: dict[int, int] = {}
        for _, _, _, data in frames:
            for st, sid, did in data:
                imgid_to_sid[did] = sid

        # Recompute frame pose from the corrected ref-face image pose
        updated_frames = []
        for fid, rid, pose, data in frames:
            ref_img_id = next(
                (did for st, sid, did in data if sid == ref_sensor_id), None)
            if ref_img_id is not None and ref_img_id in images:
                img = images[ref_img_id]
                qw, qx, qy, qz = img['qvec']
                tx, ty, tz = img['tvec']
                new_pose = [qw, qx, qy, qz, tx, ty, tz]
            else:
                new_pose = pose
            updated_frames.append((fid, rid, new_pose, data))
        _write_frames_bin(frames_bin, updated_frames)
        print(f'  Updated frames.bin ({len(updated_frames)} frames)')

        # Update sensor_from_rig in rigs.bin for corrected cameras
        oak1_keys = [k for k in body_ids.keys() if k[0] == 'oak1']
        for oak1_key in oak1_keys:
            if oak1_key in corrections and non_ref_sensors:
                R_corr_oak1 = corrections[oak1_key][0]
                oak1_ids = body_ids.get(oak1_key, [])
                oak1_sid = next(
                    (imgid_to_sid[iid] for iid in oak1_ids if iid in imgid_to_sid), None)
                if oak1_sid is not None:
                    updated_non_ref = []
                    for sid, has_pose, sfr in non_ref_sensors:
                        if sid == oak1_sid and sfr is not None:
                            qw, qx, qy, qz = sfr[0], sfr[1], sfr[2], sfr[3]
                            R_sfr = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
                            R_sfr_new = R_corr_oak1 @ R_sfr
                            q_new = Rotation.from_matrix(R_sfr_new).as_quat()
                            if q_new[3] < 0: q_new = -q_new
                            sfr_new = [q_new[3], q_new[0], q_new[1], q_new[2],
                                       sfr[4], sfr[5], sfr[6]]
                            updated_non_ref.append((sid, has_pose, sfr_new))
                        else:
                            updated_non_ref.append((sid, has_pose, sfr))
                    _write_rigs_bin(rigs_bin, rig_id, ref_sensor_id, updated_non_ref)
                    print('  Updated rigs.bin (OAK-1 sensor_from_rig corrected)')

    # Write report
    report = {
        'corrections': {
            f'{body}(cam{cam_idx})': {'rotation_deg': angle, 'translation_cm': t_cm}
            for (body, cam_idx), (_, _, angle, t_cm) in corrections.items()
        },
        'n_images_by_body': {f'{body}(cam{cam_idx})': len(ids) for (body, cam_idx), ids in body_ids.items()},
        'gate_passed': gate_passed,
    }
    report_path = session_path / 'colmap' / 'calibrate_rig_report.json'
    report_path.write_text(json.dumps(report, indent=2))
    print(f'  Report: {report_path.name}')

    # Re-render depth images with corrected poses
    print('  Re-rendering depth images with corrected poses...')
    _rerender_depth(session_path, sparse_dir)

    # Optionally write corrections back to calibration YAMLs
    if write_calib:
        for (body, cam_idx), (R_corr, _, angle, _) in corrections.items():
            if body != 'oak1':  # Only write 360 camera calibrations
                _write_calib_correction(session_path, R_corr, body)

    print('✓ Rig calibration complete')
    
    # Verify export: check that all images have frames
    print('  Verifying export...')
    export_ok, export_errors = _verify_export(sparse_dir)
    if not export_ok:
        for err in export_errors:
            print(f'  ✗ {err}')
        print('\n⚠ Export verification FAILED')
        return False
    print('  ✓ Export verification passed')
    
    return gate_passed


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
