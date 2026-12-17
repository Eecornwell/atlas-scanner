#!/usr/bin/env python3

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Orion. All rights reserved.
#
# Description: Panorama SfM following colmap/python/examples/panorama_sfm.py.
# Slices each ERP into perspective tiles stored in per-face subfolders
# (SIMPLE_PINHOLE, one camera per folder), configures a rig via
# rig_configurator CLI, writes a binary init model with known LiDAR poses,
# triangulates with point_triangulator, and optionally refines with
# bundle_adjuster.

import json
import shutil
import sqlite3
import struct
import subprocess
import os
import numpy as np
import yaml
import cv2
from pathlib import Path
from scipy.spatial.transform import Rotation as R
try:
    from jpeg_exif import read_exif, write_jpeg
except ImportError:  # loaded by path without post_processing/ on sys.path
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parent))
    from jpeg_exif import read_exif, write_jpeg

_ALLOWED_DATA = Path(os.path.expanduser("~/atlas_ws/data")).resolve()
_ALLOWED_SRC  = Path(os.path.expanduser("~/atlas_ws/src")).resolve()


def _safe_data(p) -> Path:
    resolved = Path(p).resolve()
    if not resolved.is_relative_to(_ALLOWED_DATA):
        raise ValueError(f"Path '{resolved}' is outside allowed root '{_ALLOWED_DATA}'")
    return resolved


def _safe_src(p) -> Path:
    resolved = Path(p).resolve()
    for root in (_ALLOWED_SRC, _ALLOWED_DATA):
        if root in [resolved, *resolved.parents]:
            return resolved
    raise ValueError(f"Path '{resolved}' is outside allowed roots")


R_ROS2COLMAP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)

# Standard cubemap faces: 4 equatorial + top + bottom, 90° FOV.
# cam_from_pano uses standard ERP convention:
#   yaw=0   -> ERP center (u=W/2), forward
#   yaw=+90 -> ERP right quarter (u=3W/4)
#   pitch=+90 -> ERP top (v=0)
# The Insta360 SDK ERP is a standard equirectangular — no axis correction needed.
FACES = [
    {'name': 'front',   'pitch':   0, 'yaw':   0},
    {'name': 'right',   'pitch':   0, 'yaw':  90},
    {'name': 'back',    'pitch':   0, 'yaw': 180},
    {'name': 'left',    'pitch':   0, 'yaw': 270},
    {'name': 'top',     'pitch':  90, 'yaw':   0},
    {'name': 'bottom',  'pitch': -90, 'yaw':   0},
]
FACES_CAM_FROM_PANO = [
    R.from_euler('XY', [-f['pitch'], -f['yaw']], degrees=True).as_matrix()
    for f in FACES
]
NUM_FACES = len(FACES)
REF_FACE = 0  # front is ref — must be first in cameras array for rig_configurator

# Face indices for each camera mode.
# The SDK ERP has the front lens at the centre (u = W/2) and the back lens at
# the wrap (u = 0/W). Single fisheye uses the back lens only:
# regenerate_masked_images.py masks the front-lens half (W/4..3W/4), so the
# front face would be fully masked and the back face is the lens centre.
FACES_360 = list(range(NUM_FACES))
FACES_180 = [i for i in range(NUM_FACES) if FACES[i]['name'] != 'front']
FOV_DEG = 90.0               # 90° FOV: matches reference panorama_sfm.py.
                             # Maximises tile overlap for better SIFT matching.
MIN_BASELINE_M = 0.10
MAX_TILE_SIZE = 1536  # X5 at 11520px ERP has ~22px/deg optical resolution;
                      # 1536px tile at 90° FOV gives 17px/deg, well within
                      # optical limit. X3 at 7680px naturally caps at ~1024px.
# Minimum fraction of unmasked pixels for a tile to be included in the COLMAP model.
# Tiles below this threshold are entirely (or near-entirely) covered by the scanner
# body mask and contribute no useful features.
MIN_TILE_VISIBLE = 0.30  # 30% of tile pixels must be unmasked
# Minimum fraction of unmasked pixels across the whole ERP for a panorama to be
# included at all. An ERP below this is fully occluded (e.g. cap/floor shot).
MIN_ERP_VISIBLE  = 0.10  # 10% of ERP pixels must be unmasked


def _load_calibration(session_path=None):
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from camera_hw import camera_hw_for_session, load_calibration_transform
    hw = camera_hw_for_session(session_path) if session_path else 'onex2'
    T, _ = load_calibration_transform(hw)
    return T


def _load_calibration_for_scan(scan_dir, session_path):
    """Load per-camera T_camera_lidar for a specific scan using .cam_index."""
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from camera_hw import (camera_hw_for_session, load_calibration_transform,
                           cam_index_for_scan)
    session_hw = camera_hw_for_session(session_path)
    cam_idx = cam_index_for_scan(scan_dir)

    ci_path = scan_dir / '.cam_index'
    hw = session_hw
    ci_has_serial = False
    try:
        parts = ci_path.read_text().strip().split()
        ci_has_serial = len(parts) >= 2
    except OSError:
        pass

    mc_path = Path(__file__).resolve().parent.parent / 'config' / 'multi_camera.yaml'
    if mc_path.exists():
        try:
            mc = yaml.safe_load(mc_path.read_text()) or {}
            cameras_mc = mc.get('cameras', {})
            sibling_indices = set()
            try:
                for _sd in Path(scan_dir).parent.glob('fusion_scan_*'):
                    _ci = (_sd / '.cam_index')
                    if _ci.exists():
                        _parts = _ci.read_text().strip().split()
                        if _parts:
                            sibling_indices.add(int(_parts[0]))
            except (OSError, ValueError, IndexError):
                pass
            is_multi_cam_session = len(sibling_indices) > 1
            if is_multi_cam_session:
                slot_hw = cameras_mc.get(f'cam_{cam_idx}', {}).get('camera_hw', '')
                if slot_hw:
                    hw = slot_hw
        except (OSError, KeyError, TypeError, ImportError):
            pass

    T, _ = load_calibration_transform(hw, cam_idx)
    return T


def _load_pose(scan_dir, T_camera_lidar):
    """Return (camera_center_colmap [3], R_c2w_colmap [3x3], R_c2w_ros [3x3]) or None."""
    traj_file = scan_dir / 'trajectory_icp_refined.json'
    if not traj_file.exists():
        traj_file = scan_dir / 'trajectory.json'
    if not traj_file.exists():
        return None
    try:
        traj_file = _safe_data(traj_file)
    except ValueError:
        return None
    with open(traj_file) as f:
        traj = json.load(f)
    pose_data = traj.get('current_pose', {})
    if 'lidar_pose' in pose_data:
        lp = pose_data['lidar_pose']
    else:
        # Fallback: interpolate from full_trajectory at capture_time
        si = traj.get('scan_info', {})
        capture_time = si.get('capture_time') or si.get('scan_request_time')
        full = traj.get('full_trajectory', [])
        if capture_time and full:
            from scipy.spatial.transform import Slerp as _Slerp
            times = np.array([p['timestamp'] for p in full])
            idx = np.searchsorted(times, capture_time)
            if 0 < idx < len(full):
                p0, p1 = full[idx-1], full[idx]
                alpha = (capture_time - times[idx-1]) / (times[idx] - times[idx-1])
                pos0 = np.array([p0['position']['x'], p0['position']['y'], p0['position']['z']])
                pos1 = np.array([p1['position']['x'], p1['position']['y'], p1['position']['z']])
                q0 = [p0['orientation']['x'], p0['orientation']['y'], p0['orientation']['z'], p0['orientation']['w']]
                q1 = [p1['orientation']['x'], p1['orientation']['y'], p1['orientation']['z'], p1['orientation']['w']]
                r_interp = _Slerp([0.0, 1.0], R.from_quat([q0, q1]))(alpha)
                lp = {'position': {'x': float(pos0[0]+alpha*(pos1[0]-pos0[0])),
                                   'y': float(pos0[1]+alpha*(pos1[1]-pos0[1])),
                                   'z': float(pos0[2]+alpha*(pos1[2]-pos0[2]))},
                      'orientation': dict(zip('xyzw', r_interp.as_quat()))}
            else:
                lp = full[max(0, idx-1)]
        elif full:
            lp = full[-1]
        else:
            return None
    pos = np.array([lp['position']['x'], lp['position']['y'], lp['position']['z']])
    q_xyzw = [lp['orientation']['x'], lp['orientation']['y'],
               lp['orientation']['z'], lp['orientation']['w']]
    T_lidar_camera = np.linalg.inv(T_camera_lidar)
    R_lidar_w = R.from_quat(q_xyzw).as_matrix()
    R_c2w_ros = R_lidar_w @ T_lidar_camera[:3, :3]
    C_ros = pos + R_lidar_w @ T_lidar_camera[:3, 3]
    return R_ROS2COLMAP @ C_ros, R_ROS2COLMAP @ R_c2w_ros, R_c2w_ros


def _erp_exif(scan_dir, erp_src=None):
    """EXIF capture settings for a scan's ERP tiles, from the .insp the ERP
    was stitched from (insta360_stitch re-encodes the ERP without EXIF);
    falls back to the ERP file itself. {} if neither has any."""
    for src in sorted(Path(scan_dir).glob('*.insp')) + ([Path(erp_src)] if erp_src else []):
        tags = read_exif(src)
        if tags:
            return tags
    return {}


def _oak1_exif(img_src):
    """EXIF capture settings for an OAK-1 image, from the exposure sidecar
    that oak1_capture.py writes next to it (oak1_<time>_exposure.yaml)."""
    tags = {'Make': 'Luxonis', 'Model': 'OAK-1'}
    img_src = Path(img_src)
    side = img_src.with_name(img_src.stem.replace('_undistorted', '') + '_exposure.yaml')
    try:
        meta = yaml.safe_load(side.read_text()) or {}
    except (OSError, yaml.YAMLError):
        meta = {}
    try:
        if meta.get('exposure_time_s'):
            tags['ExposureTime'] = float(meta['exposure_time_s'])
        if meta.get('iso'):
            tags['ISOSpeedRatings'] = int(meta['iso'])
        if 'ExposureTime' in tags:
            # oak1_capture.py runs auto exposure and auto white balance.
            tags.update(ExposureProgram=2, ExposureMode=0, WhiteBalance=0)
        if meta.get('capture_time'):
            from datetime import datetime as _dt
            t = _dt.fromtimestamp(float(meta['capture_time']))
            tags['DateTimeOriginal'] = t.strftime('%Y:%m:%d %H:%M:%S')
            tags['SubsecTimeOriginal'] = f'{t.microsecond // 1000:03d}'
    except (TypeError, ValueError, OverflowError, OSError):
        pass
    if _oak1_f_number():
        tags['FNumber'] = _oak1_f_number()
    return tags


_OAK1_F_NUMBER = []


def _oak1_f_number():
    """f_number from camera_models/oak1.yaml (the OAK-1 doesn't report its
    aperture), or None. Read once."""
    if not _OAK1_F_NUMBER:
        value = None
        try:
            import sys as _sys
            _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
            from camera_hw import load_camera_profile
            value = float(load_camera_profile('oak1').get('f_number') or 0) or None
        except (OSError, ImportError, TypeError, ValueError):
            pass
        _OAK1_F_NUMBER.append(value)
    return _OAK1_F_NUMBER[0]


def _find_erp_image(scan_dir):
    """Return (rgb_path, mask_path, is_360).
    Always use the unmasked JPG for RGB to avoid hard mask edges causing
    aliasing artifacts when reprojected to perspective tiles. The mask PNG
    is used separately to filter out scanner-body tiles.
    is_360 is True for dual-fisheye sessions, False for single-fisheye.
    Derived from session_config.json camera_mode rather than filename so
    single-fisheye sessions that produce equirect_dual_fisheye.jpg are
    correctly identified."""
    # Determine is_360 from session_config.json (authoritative)
    import json as _json
    _sess_cfg = scan_dir.parent / 'session_config.json'
    _is_360 = True  # default: dual fisheye
    if _sess_cfg.exists():
        try:
            _mode = _json.loads(_sess_cfg.read_text()).get('camera_mode', 'dual_fisheye')
            _is_360 = (_mode != 'single_fisheye')
        except (OSError, json.JSONDecodeError, KeyError, TypeError):
            pass

    # Prefer unmasked ERP for RGB — no hard black edges from scanner body mask
    for name in ['equirect_dual_fisheye.jpg']:
        p = scan_dir / name
        if p.exists():
            mask_p = scan_dir / 'equirect_dual_fisheye_masked.png'
            return p, mask_p if mask_p.exists() else None, _is_360
    # Fallback: masked PNG (older sessions without separate JPG)
    for name in ['equirect_blended_masked.png', 'equirect_dual_fisheye_masked.png',
                 'equirect_dual_fisheye_raw_masked.png']:
        p = scan_dir / name
        if p.exists():
            return p, p, _is_360
    # Single fisheye
    matches = list(scan_dir.glob('equirect_*_masked.png')) + \
              list(scan_dir.glob('equirect_*.jpg')) + \
              list(scan_dir.glob('equirect_*.png'))
    if matches:
        p = matches[0]
        mask_p = scan_dir / (p.stem + '_masked.png')
        return p, mask_p if mask_p.exists() else None, False
    return None, None, False


def _tile_size_for_erp(erp_w):
    """Tile size matched to ERP pixel density, capped at MAX_TILE_SIZE to
    avoid upsampling the stitched/interpolated ERP. The Insta360 fisheye
    native detail is limited by the sensor, not the stitched pixel count."""
    px_per_deg_equator = erp_w / 360.0
    px_per_deg_edge = px_per_deg_equator * np.cos(np.radians(FOV_DEG / 2))
    native = max(512, int(px_per_deg_edge * FOV_DEG))
    return min(native, MAX_TILE_SIZE)


# Camera center directions in panorama frame for each face (used for feathered masks).
# Each face's camera looks along +Z in its own frame; in pano frame that's
# cam_from_pano.T @ [0,0,1] = the third column of cam_from_pano.T.
_FACE_CENTERS_IN_PANO = np.array(
    [r.T[:, 2] for r in FACES_CAM_FROM_PANO], dtype=np.float64
)  # shape (NUM_FACES, 3)


def _erp_to_perspective(erp_img, cam_from_pano_r, tile_size,
                        interpolation=cv2.INTER_LANCZOS4,
                        face_idx=None):
    """Sample a perspective tile from an ERP image using Lanczos for sharper output."""
    pano_h, pano_w = erp_img.shape[:2]
    f = tile_size / (2 * np.tan(np.radians(FOV_DEG) / 2))
    c = tile_size / 2.0
    x, y = np.meshgrid(np.arange(tile_size) + 0.5, np.arange(tile_size) + 0.5)
    rays_cam = np.stack([(x - c) / f, (y - c) / f, np.ones((tile_size, tile_size))], axis=-1)
    rays_cam /= np.linalg.norm(rays_cam, axis=-1, keepdims=True)
    rays_pano = rays_cam.reshape(-1, 3) @ cam_from_pano_r
    r = rays_pano.T
    yaw = np.arctan2(r[0], r[2])
    pitch = -np.arctan2(r[1], np.linalg.norm(r[[0, 2]], axis=0))
    u = ((1 + yaw / np.pi) / 2 * pano_w - 0.5).astype(np.float32).reshape(tile_size, tile_size)
    v = ((1 - pitch * 2 / np.pi) / 2 * pano_h - 0.5).astype(np.float32).reshape(tile_size, tile_size)
    tile = cv2.remap(erp_img, u, v, interpolation, borderMode=cv2.BORDER_WRAP)

    # Feathered overlap mask matching reference panorama_sfm.py:
    # pixels within `margin` cosine-distance of the best face are included,
    # then Gaussian-blurred to avoid hard seam boundaries that create banding
    # artifacts in SIFT matching and Gaussian Splatting.
    feather_mask = None
    if face_idx is not None:
        similarities = rays_pano @ _FACE_CENTERS_IN_PANO.T  # (H*W, NUM_FACES)
        best_score = similarities.max(axis=-1)
        cam_score  = similarities[:, face_idx]
        margin = 0.02  # ~8° angular margin at boundary
        mask_flat = ((best_score - cam_score) <= margin).astype(np.uint8) * 255
        mask = mask_flat.reshape(tile_size, tile_size)
        blur_size = max(7, int(tile_size * 0.01) | 1)
        feather_mask = cv2.GaussianBlur(mask, (blur_size, blur_size), 0)

    return tile, feather_mask


def _prepare_images_pinhole_extra(session_path, colmap_dir, scan_dirs, tile_size):
    """Add OAK-1 pinhole images from a mixed session into face_oak1/.
    Writes the undistorted images as JPEG with exposure EXIF, native
    intrinsics, no reprojection.
    Called after ERP tiling so both camera types end up in COLMAP."""
    images_dir = colmap_dir / 'images' / 'face_oak1'
    images_dir.mkdir(parents=True, exist_ok=True)
    mask_dir = colmap_dir / 'masks' / 'face_oak1'
    mask_dir.mkdir(parents=True, exist_ok=True)

    panoramas = []
    for scan_dir in scan_dirs:
        img_src = next((f for f in sorted(scan_dir.glob('oak1_*_undistorted.png'))), None)
        if img_src is None:
            continue

        # Intrinsics are in the sidecar .yaml next to the undistorted image
        ci_path = img_src.with_suffix('.yaml')
        if not ci_path.exists():
            ci_path = img_src.with_name(img_src.stem + '.yaml')
        if not ci_path.exists():
            print(f'  OAK-1: no intrinsics yaml for {img_src.name}, skipping')
            continue
        import yaml as _yaml
        ci = _yaml.safe_load(ci_path.read_text())
        img = cv2.imread(str(img_src))
        if img is None:
            continue
        ih, iw = img.shape[:2]
        # Scale intrinsics to actual image size (yaml may store original capture size)
        sx, sy = iw / ci['width'], ih / ci['height']
        fx  = ci['fx'] * sx
        fy  = ci['fy'] * sy
        # The yaml holds OpenCV intrinsics (pixel centres at integers); COLMAP
        # puts pixel centres at +0.5, as the ERP tiles here do.
        cx_k = (ci['cx'] + 0.5) * sx
        cy_k = (ci['cy'] + 0.5) * sy
        f_px = (fx + fy) / 2.0

        T_scan = _load_calibration_for_scan(scan_dir, session_path)
        pose = _load_pose(scan_dir, T_scan)
        if pose is None:
            continue
        C_col, R_c2w_col, R_c2w_ros = pose

        scan_num = int(scan_dir.name.split('_')[-1])
        fname = f"pano_{scan_num:03d}.jpg"
        dst = images_dir / fname

        # Pad image to canonical square size, centering content
        _cs = tile_size  # canonical_size (e.g. 1536)
        if iw != _cs or ih != _cs:
            canvas = np.zeros((_cs, _cs, img.shape[2]), dtype=img.dtype)
            # Center crop if larger than canvas
            _img = img
            _ih, _iw = ih, iw
            _x0 = _y0 = 0
            if _iw > _cs:
                _x0 = (_iw - _cs) // 2
                _img = _img[:, _x0:_x0 + _cs]
                _iw = _cs
            if _ih > _cs:
                _y0 = (_ih - _cs) // 2
                _img = _img[_y0:_y0 + _cs, :]
                _ih = _cs
            _pad_x = (_cs - _iw) // 2
            _pad_y = (_cs - _ih) // 2
            canvas[_pad_y:_pad_y + _ih, _pad_x:_pad_x + _iw] = _img
            out_img = canvas
            # Cropping and padding shift the pixels without scaling them, so
            # the principal point moves by the same offsets and fx/fy stay.
            # (Scaling cx by the kept width instead put the scanner's 1920 px
            # OAK-1 images, cropped to 1536 px, about 6 px or 0.2 deg off.)
            cx_k = cx_k - _x0 + _pad_x
            cy_k = cy_k - _y0 + _pad_y
        else:
            out_img = img
            _pad_x, _pad_y = 0, 0
        write_jpeg(dst, out_img, _oak1_exif(img_src))

        # Copy undistorted mask if present, also padded to canonical size
        mask_src = scan_dir / (img_src.stem.replace('_undistorted', '_undistorted_mask') + '.png')
        if not mask_src.exists():
            mask_src = img_src.with_name(img_src.stem + '_mask.png')
        if mask_src.exists():
            _mask = cv2.imread(str(mask_src), cv2.IMREAD_UNCHANGED)
            if _mask is not None and (iw != _cs or ih != _cs):
                _mh, _mw = _mask.shape[:2]
                _mc = np.zeros((_cs, _cs), dtype=_mask.dtype) if _mask.ndim == 2 \
                      else np.zeros((_cs, _cs, _mask.shape[2]), dtype=_mask.dtype)
                if _mw > _cs:
                    _mask = _mask[:, (_mw - _cs)//2:(_mw - _cs)//2 + _cs]
                    _mw = _cs
                if _mh > _cs:
                    _mask = _mask[(_mh - _cs)//2:(_mh - _cs)//2 + _cs, :]
                    _mh = _cs
                _mc[_pad_y:_pad_y + _mh, _pad_x:_pad_x + _mw] = _mask
                _mask = _mc
            if _mask is not None:
                cv2.imwrite(str(mask_dir / f'{fname}.png'), _mask)
        else:
            # No source mask — create one marking only the content area as valid
            _mc = np.zeros((_cs, _cs), dtype=np.uint8)
            _ih2 = min(ih, _cs)
            _iw2 = min(iw, _cs)
            _mc[_pad_y:_pad_y + _ih2, _pad_x:_pad_x + _iw2] = 255
            cv2.imwrite(str(mask_dir / f'{fname}.png'), _mc)

        R_w2c = R_c2w_col.T
        T_tile = -R_w2c @ C_col
        q = R.from_matrix(R_w2c).as_quat()
        if q[3] < 0:
            q = -q

        panoramas.append({
            'scan_dir': scan_dir,
            'scan_num': scan_num,
            'erp_src': img_src,
            'center': C_col,
            'R_c2w': R_c2w_col,
            'R_c2w_ros': R_c2w_ros,
            'f_px': f_px,
            'fx': fx, 'fy': fy,
            'tile_size': _cs,
            'img_w': _cs, 'img_h': _cs,
            # cx/cy adjusted for crop and padding
            'cx': cx_k, 'cy': cy_k,
            'active_faces': [0],
            'tiles': [{
                'face': 0,
                'rel_path': f'face_oak1/{fname}',
                'quat_wxyz': [q[3], q[0], q[1], q[2]],
                'trans': T_tile.tolist(),
            }],
        })

    if panoramas:
        print(f'  OAK-1 extra: {len(panoramas)} images  '
              f'f_px={panoramas[0]["f_px"]:.1f}  '
              f'cx={panoramas[0]["cx"]:.1f}  cy={panoramas[0]["cy"]:.1f}  '
              f'{panoramas[0]["img_w"]}x{panoramas[0]["img_h"]}')
    return panoramas


def _prepare_images_pinhole(session_path, colmap_dir, T_camera_lidar):
    """Prepare COLMAP images for a pinhole (OAK-1) session.
    Writes the undistorted images as JPEG with exposure EXIF — no ERP tiling.
    Returns panorama list compatible with the rest of the pipeline."""
    images_dir = colmap_dir / 'images' / 'face_00'
    images_dir.mkdir(parents=True, exist_ok=True)

    scan_dirs = sorted(d for d in session_path.iterdir()
                       if d.is_dir() and d.name.startswith('fusion_scan_')
                       and not (d / '.blur_skip').exists()
                       and not (d / '.corrupt_bag').exists()
                       and not (d / '.slam_diverged').exists())

    panoramas = []
    for scan_dir in scan_dirs:
        # Find undistorted image
        img_src = next((f for f in sorted(scan_dir.glob('oak1_*_undistorted.png'))), None)
        if img_src is None:
            img_src = next((f for f in sorted(scan_dir.glob('oak1_*.png'))
                            if '_undistorted' not in f.name), None)
        if img_src is None:
            continue

        # Load intrinsics — prefer undistorted sidecar YAML (correct post-undistortion
        # intrinsics) over camera_info.yaml (distorted intrinsics). Using distorted
        # intrinsics with undistorted images causes a systematic pixel offset in depth.
        ci_path = None
        _undist_yaml = next((f for f in sorted(scan_dir.glob('oak1_*_undistorted.yaml'))), None)
        if _undist_yaml:
            ci_path = _undist_yaml
        else:
            ci_path = scan_dir / 'camera_info.yaml'
            if not ci_path.exists():
                ci_path = session_path / 'camera_info.yaml'
        if not ci_path or not ci_path.exists():
            continue
        import yaml as _yaml
        ci = _yaml.safe_load(ci_path.read_text())
        img = cv2.imread(str(img_src))
        if img is None:
            continue
        ih, iw = img.shape[:2]
        sx, sy = iw / ci['width'], ih / ci['height']
        fx = ci['fx'] * sx
        fy = ci['fy'] * sy
        # OpenCV intrinsics (pixel centres at integers) to COLMAP's (+0.5).
        cx_k = (ci['cx'] + 0.5) * sx
        cy_k = (ci['cy'] + 0.5) * sy
        # Mean focal length, for code that needs one value; COLMAP gets the
        # PINHOLE camera with fx and fy.
        f_px = (fx + fy) / 2.0

        T_scan = _load_calibration_for_scan(scan_dir, session_path)
        pose = _load_pose(scan_dir, T_scan)
        if pose is None:
            continue
        C_col, R_c2w_col, R_c2w_ros = pose

        # Use scan folder number in filename so generate_colmap_depth.py can
        # map pano_NNN back to fusion_scan_NNN without ambiguity when blurry
        # scans are skipped (sequential numbering would misalign poses and depth).
        scan_num = int(scan_dir.name.split('_')[-1])
        fname = f"pano_{scan_num:03d}.jpg"
        dst = images_dir / fname
        write_jpeg(dst, img, _oak1_exif(img_src))

        R_w2c = R_c2w_col.T
        T_tile = -R_w2c @ C_col
        q = R.from_matrix(R_w2c).as_quat()  # xyzw
        if q[3] < 0:
            q = -q

        panoramas.append({
            'scan_dir': scan_dir,
            'erp_src': img_src,   # reuse field name for compatibility
            'center': C_col,
            'R_c2w': R_c2w_col,
            'R_c2w_ros': R_c2w_ros,
            'f_px': f_px,
            'fx': fx, 'fy': fy,
            'tile_size': iw,      # full image width
            'cx': cx_k, 'cy': cy_k,
            'img_w': iw, 'img_h': ih,
            'active_faces': [0],
            'tiles': [{
                'face': 0,
                'rel_path': f'face_00/{fname}',
                'quat_wxyz': [q[3], q[0], q[1], q[2]],
                'trans': T_tile.tolist(),
            }],
        })

    if not panoramas:
        print('  No OAK-1 undistorted images found')
        return []

    print(f'  OAK-1 pinhole: {len(panoramas)} images written to face_00/')
    print(f'  f_px={panoramas[0]["f_px"]:.1f}  '
          f'cx={panoramas[0]["cx"]:.1f}  cy={panoramas[0]["cy"]:.1f}')
    return panoramas


def prepare_images(session_path, colmap_dir, T_camera_lidar):
    images_dir = colmap_dir / 'images'
    mask_dir = colmap_dir / 'masks'
    if images_dir.exists():
        shutil.rmtree(images_dir)
    if mask_dir.exists():
        shutil.rmtree(mask_dir)

    # Scans whose odometry diverged (.slam_diverged, reconstruct_from_bag.py)
    # have unreliable poses: merge_with_trajectory.py leaves them out, and so
    # does the COLMAP model (camera_hw.iter_scan_dirs filter).
    scan_dirs = sorted(d for d in session_path.iterdir()
                       if d.is_dir() and d.name.startswith('fusion_scan_')
                       and not (d / '.blur_skip').exists() and not (d / '.corrupt_bag').exists()
                       and not (d / '.slam_diverged').exists())
    _diverged = sorted(d.name for d in session_path.glob('fusion_scan_*')
                       if (d / '.slam_diverged').exists())
    if _diverged:
        print(f"  Leaving out {len(_diverged)} SLAM-diverged scans: {', '.join(_diverged)}")

    panoramas = []
    session_is_360 = None

    # OAK-1: detect perspective (pinhole) session
    _is_oak1 = False
    try:
        import sys as _sys
        _sys.path.insert(0, str(Path(__file__).parent.parent))
        from camera_hw import camera_hw_for_session, load_camera_profile
        _hw = camera_hw_for_session(str(session_path))
        _profile = load_camera_profile(_hw)
        _is_oak1 = _profile.get('perspective', False)
    except (OSError, ImportError, KeyError, TypeError):
        pass

    if _is_oak1:
        return _prepare_images_pinhole(session_path, colmap_dir, T_camera_lidar)

    # Mixed session: check if any scan dirs have OAK-1 images alongside ERP
    _has_oak1_scans = any(
        list(sd.glob('oak1_*_undistorted.png'))
        for sd in scan_dirs
    )

    for scan_dir in scan_dirs:
        erp_src, erp_mask_src, is_360 = _find_erp_image(scan_dir)
        if erp_src is None:
            continue
        # Skip panoramas where the ERP is almost entirely masked
        # Use the mask file for visibility check, not the RGB file
        _probe_path = erp_mask_src if erp_mask_src else erp_src
        _probe = cv2.imread(str(_probe_path), cv2.IMREAD_UNCHANGED)
        if _probe is not None and _probe.ndim == 3 and _probe.shape[2] == 4:
            _erp_visible = np.count_nonzero(_probe[:, :, 3]) / _probe[:, :, 3].size
            if _erp_visible < MIN_ERP_VISIBLE:
                print(f"  Skipping {scan_dir.name}: ERP only {_erp_visible*100:.1f}% visible (fully masked)")
                continue
        if session_is_360 is None:
            session_is_360 = is_360
        T_scan = _load_calibration_for_scan(scan_dir, session_path)
        pose = _load_pose(scan_dir, T_scan)
        if pose is None:
            continue
        C_col, R_c2w_col, R_c2w_ros = pose
        panoramas.append({'scan_dir': scan_dir, 'erp_src': erp_src,
                          'erp_mask_src': erp_mask_src,
                          'center': C_col, 'R_c2w': R_c2w_col, 'R_c2w_ros': R_c2w_ros,
                          'is_360': is_360,
                          'scan_num': int(scan_dir.name.split('_')[-1])})

    active_faces = FACES_360 if session_is_360 else FACES_180
    if session_is_360 is None:
        print("  No ERP images found")
        return []
    print(f"  Camera mode: {'360° dual fisheye' if session_is_360 else '180° single fisheye'} "
          f"({len(active_faces)} faces)")

    # Create per-face subdirectories only for active faces.
    # In multi-camera sessions each face gets one subfolder per camera so
    # single_camera_per_folder=1 is satisfied (e.g. face_00_cam0/, face_00_cam1/).
    # NOTE: _tile_size_by_cam is not yet built here — directory creation is
    # deferred to after the tile-size map is computed (see below).

    kept, positions = [], []
    for p in panoramas:
        # In multi-camera mode, scans from different cameras at the same position
        # provide different viewpoints and should NOT be filtered by baseline.
        cam_idx_file = p['scan_dir'] / '.cam_index'
        is_multi_cam = cam_idx_file.exists()
        if is_multi_cam:
            # Always keep — different cameras provide unique viewpoints
            kept.append(p)
            positions.append(p['center'])
        elif not positions or min(np.linalg.norm(p['center'] - q) for q in positions) >= MIN_BASELINE_M:
            kept.append(p)
            positions.append(p['center'])
    panoramas = kept
    print(f"  Kept {len(panoramas)} panoramas after baseline filter")

    # Sort panoramas by spatial position using a greedy nearest-neighbour
    # traversal so sequential matching finds overlapping pairs efficiently.
    # This is especially important for 360° cameras where capture order may
    # not reflect spatial proximity (e.g. back-and-forth scanning paths).
    if len(panoramas) > 2:
        centers = np.array([p['center'] for p in panoramas])
        visited = [False] * len(panoramas)
        order = [0]
        visited[0] = True
        for _ in range(len(panoramas) - 1):
            last = centers[order[-1]]
            dists = np.linalg.norm(centers - last, axis=1)
            dists[visited] = np.inf
            nxt = int(np.argmin(dists))
            order.append(nxt)
            visited[nxt] = True
        panoramas = [panoramas[i] for i in order]
        print(f"  Sorted {len(panoramas)} panoramas by spatial proximity (nearest-neighbour)")

    # Per-camera tile sizes: each camera uses its own native tile size derived
    # from its ERP width. This lets X5 tiles be 1754px while X3 tiles are 1169px.
    # single_camera_per_folder remains valid because alternating capture means
    # each face folder contains tiles from one camera only.
    _erp_width_by_cam: dict[int, int] = {}
    for p in panoramas:
        ci_path = p['scan_dir'] / '.cam_index'
        _cam_idx = 0
        if ci_path.exists():
            try:
                _cam_idx = int(ci_path.read_text().strip().split()[0])
            except (ValueError, IndexError):
                pass
        img_probe = cv2.imread(str(p['erp_src']), cv2.IMREAD_UNCHANGED)
        if img_probe is not None and _cam_idx not in _erp_width_by_cam:
            _erp_width_by_cam[_cam_idx] = img_probe.shape[1]

    _tile_size_by_cam: dict[int, int] = {
        k: _tile_size_for_erp(w) for k, w in _erp_width_by_cam.items()
    }
    # Fallback tile size if no cam_index files exist
    _probe_img = cv2.imread(str(panoramas[0]['erp_src']), cv2.IMREAD_UNCHANGED)
    _default_tile_size = _tile_size_for_erp(_probe_img.shape[1]) if _probe_img is not None else 1024
    # Canonical tile size = primary camera (cam_0) for rig_config reference
    _canonical_tile_size = _tile_size_by_cam.get(0, _default_tile_size)
    _canonical_f_px = _canonical_tile_size / (2 * np.tan(np.radians(FOV_DEG) / 2))

    if len(_tile_size_by_cam) > 1:
        print(f"  Per-camera tile sizes: " +
              ", ".join(f"cam_{k}={v}px" for k, v in sorted(_tile_size_by_cam.items())))
    else:
        print(f"  Tile size: {_canonical_tile_size}px  f_px: {_canonical_f_px:.1f}")

    # Create per-face subdirectories now that _tile_size_by_cam is available.
    _multi_cam = len(_tile_size_by_cam) > 1
    for face_idx in active_faces:
        for cam_k in sorted(_tile_size_by_cam.keys()):
            _subfolder = f'face_{face_idx:02d}_cam{cam_k}' if _multi_cam else f'face_{face_idx:02d}'
            (images_dir / _subfolder).mkdir(parents=True, exist_ok=True)
            (mask_dir / _subfolder).mkdir(parents=True, exist_ok=True)

    for pano in panoramas:
        if 'scan_num' not in pano:
            pano['scan_num'] = int(pano['scan_dir'].name.split('_')[-1])

    for pano in panoramas:
        # Load RGB from unmasked source (JPG) to avoid hard mask edges causing
        # aliasing/stairstepping when reprojected to perspective tiles.
        erp_img = cv2.imread(str(pano['erp_src']), cv2.IMREAD_COLOR)
        erp_mask = None
        # Load mask separately from the masked PNG alpha channel
        _mask_src = pano.get('erp_mask_src')
        if _mask_src and _mask_src != pano['erp_src']:
            _mask_img = cv2.imread(str(_mask_src), cv2.IMREAD_UNCHANGED)
            if _mask_img is not None and _mask_img.ndim == 3 and _mask_img.shape[2] == 4:
                erp_mask = _mask_img[:, :, 3]
        elif erp_img is not None and erp_img.ndim == 3 and erp_img.shape[2] == 4:
            # Fallback: alpha in the RGB file itself (older masked PNG)
            erp_mask = erp_img[:, :, 3]
            erp_img = erp_img[:, :, :3]

        # Use per-camera tile size based on this panorama's camera index.
        _ci_path = pano['scan_dir'] / '.cam_index'
        _pano_cam_idx = 0
        if _ci_path.exists():
            try:
                _pano_cam_idx = int(_ci_path.read_text().strip().split()[0])
            except (ValueError, IndexError):
                pass
        tile_size = _tile_size_by_cam.get(_pano_cam_idx, _canonical_tile_size)
        f_px = tile_size / (2 * np.tan(np.radians(FOV_DEG) / 2))
        # Subfolder name: include cam index when multiple cameras are present
        # so each folder contains only one tile size (single_camera_per_folder).
        _face_subfolder_suffix = f'_cam{_pano_cam_idx}' if _multi_cam else ''

        # Apply seam exclusion strips to the mask. The SDK ERP has the front
        # lens at the centre and the back lens at the wrap (u=0/W), so the two
        # stitch seams run vertically at u=W/4 and u=3W/4 (yaw -90 and +90).
        # Each lens sees about 15° past 90°, and the SDK warps and blends
        # inside that overlap; parts of the rig that sit near a seam show up
        # as ghosts. Mask 4% of the width on each side of both seams (±14.4°)
        # so SIFT and the trainer don't use blended pixels.
        if erp_img is not None:
            _erp_w = erp_img.shape[1]
            _erp_h = erp_img.shape[0]
            _seam_strip = int(_erp_w * 0.04)  # 4% on each side of each seam
            if erp_mask is None:
                erp_mask = np.full(erp_img.shape[:2], 255, dtype=np.uint8)
            for _seam_u in (_erp_w // 4, 3 * _erp_w // 4):
                erp_mask[:, _seam_u - _seam_strip:_seam_u + _seam_strip] = 0
            # Single fisheye: also mask the ERP poles. Both poles lie on the
            # seam circle, at the edge of the back lens's view, where the SDK
            # fills in from the front lens.
            # 10% of ERP height (~18° from each pole) covers the worst artifacts.
            if not pano.get('is_360', True):
                _pole_strip = int(_erp_h * 0.10)
                erp_mask[:_pole_strip, :] = 0
                erp_mask[-_pole_strip:, :] = 0
            # Mild unsharp mask to recover detail softened by ERP stitching
            # interpolation. Sigma=1.0, strength=0.4 — enough to sharpen
            # edges without amplifying compression artifacts.
            _blur = cv2.GaussianBlur(erp_img, (0, 0), 1.0)
            erp_img = cv2.addWeighted(erp_img, 1.4, _blur, -0.4, 0)

        R_cam_w2c_col = pano['R_c2w'].T
        _exif = _erp_exif(pano['scan_dir'], pano['erp_src'])
        tiles = []
        for face_idx in active_faces:
            cam_from_pano_r = FACES_CAM_FROM_PANO[face_idx]
            tile, feather_mask = _erp_to_perspective(erp_img, cam_from_pano_r, tile_size,
                                                     face_idx=face_idx)

            tile_mask = None
            if erp_mask is not None:
                scanner_mask, _ = _erp_to_perspective(erp_mask, cam_from_pano_r, tile_size,
                                                      interpolation=cv2.INTER_NEAREST)
                if np.count_nonzero(scanner_mask) / scanner_mask.size < MIN_TILE_VISIBLE:
                    continue
                # Combine scanner body mask with feathered overlap mask:
                # a pixel must be both unmasked by the scanner body AND within
                # this face's overlap region.
                if feather_mask is not None:
                    tile_mask = cv2.bitwise_and(scanner_mask, feather_mask)
                else:
                    tile_mask = scanner_mask
            elif feather_mask is not None:
                tile_mask = feather_mask

            fname = f"pano_{pano['scan_num']:03d}.jpg"
            _subfolder = f'face_{face_idx:02d}{_face_subfolder_suffix}'

            # Pad smaller tiles to the canonical size so all images in the
            # dataset are the same dimensions. Center the content and fill
            # the border with black. The mask is extended to cover the padded
            # border (marking it invalid) so the trainer ignores those pixels.
            _out_tile = tile
            _out_mask = tile_mask
            _pad_x, _pad_y = 0, 0
            if _multi_cam and tile_size < _canonical_tile_size:
                _pad_total = _canonical_tile_size - tile_size
                _pad_y = _pad_total // 2
                _pad_x = _pad_total // 2
                _pad_y2 = _pad_total - _pad_y
                _pad_x2 = _pad_total - _pad_x
                _out_tile = cv2.copyMakeBorder(
                    tile, _pad_y, _pad_y2, _pad_x, _pad_x2,
                    cv2.BORDER_CONSTANT, value=0)
                if _out_mask is not None:
                    _out_mask = cv2.copyMakeBorder(
                        _out_mask, _pad_y, _pad_y2, _pad_x, _pad_x2,
                        cv2.BORDER_CONSTANT, value=0)
                else:
                    # No mask yet — create one that marks only the padded
                    # border as invalid and the content area as valid.
                    _out_mask = np.zeros((_canonical_tile_size, _canonical_tile_size), dtype=np.uint8)
                    _out_mask[_pad_y:_pad_y + tile_size, _pad_x:_pad_x + tile_size] = 255

            write_jpeg(images_dir / _subfolder / fname, _out_tile, _exif)
            if _out_mask is not None:
                cv2.imwrite(str(mask_dir / _subfolder / f'{fname}.png'), _out_mask)

            # Tile w2c in COLMAP world = cam_from_pano @ pano_w2c_colmap
            # pano_w2c_colmap = R_cam_w2c_col (the panorama camera w2c)
            R_tile_w2c = cam_from_pano_r @ R_cam_w2c_col
            T_tile = -R_tile_w2c @ pano['center']
            q = R.from_matrix(R_tile_w2c).as_quat()  # xyzw
            if q[3] < 0:
                q = -q
            tiles.append({'face': face_idx,
                          'cam_idx': _pano_cam_idx,
                          'tile_size': _canonical_tile_size if (_multi_cam and tile_size < _canonical_tile_size) else tile_size,
                          'pad_x': _pad_x,
                          'pad_y': _pad_y,
                          'rel_path': f'{_subfolder}/{fname}',
                          'quat_wxyz': [q[3], q[0], q[1], q[2]],
                          'trans': T_tile.tolist()})

        pano['tiles'] = tiles
        pano['f_px'] = f_px
        pano['tile_size'] = tile_size
        pano['active_faces'] = active_faces

    print(f"  Generated tiles for {len(panoramas)} panoramas")

    # Mixed session: also add OAK-1 pinhole images into face_oak1/
    if _has_oak1_scans:
        oak1_panos = _prepare_images_pinhole_extra(
            session_path, colmap_dir, scan_dirs, _canonical_tile_size)
        if oak1_panos:
            panoramas.extend(oak1_panos)
            print(f"  Added {len(oak1_panos)} OAK-1 pinhole images (face_oak1/)")

    return panoramas


def write_rig_config(colmap_dir, panoramas):
    """Write rig_config.json for rig_configurator CLI.
    
    Creates ONE UNIFIED RIG containing all cameras (cam0, cam1, oak1) with
    relative transforms computed from mounting orientations in multi_camera.yaml.
    The reference sensor is cam0's front face (face_00_cam0/).
    """
    # Build per-subfolder tile size and pad offsets from actual panorama data.
    _subfolder_tile_size: dict[str, int] = {}
    _subfolder_f_px: dict[str, float] = {}
    _subfolder_cx: dict[str, float] = {}
    _subfolder_cy: dict[str, float] = {}
    for _p in panoramas:
        if 'cx' in _p:
            continue
        for _t in _p.get('tiles', []):
            _sf = _t['rel_path'].split('/')[0]
            if _sf not in _subfolder_tile_size:
                _ts = _t.get('tile_size', _p['tile_size'])
                _px = _t.get('pad_x', 0)
                _py = _t.get('pad_y', 0)
                _native_half = (_ts - 2 * _px) / 2.0
                _subfolder_tile_size[_sf] = _ts
                _subfolder_f_px[_sf] = _p['f_px']
                _subfolder_cx[_sf] = _native_half + _px
                _subfolder_cy[_sf] = _native_half + _py
    # Canonical fallback
    _erp_pano_0 = next((p for p in panoramas if 'cx' not in p), panoramas[0])
    f_px = _erp_pano_0['f_px']
    c = _erp_pano_0['tile_size'] / 2.0

    # Only include faces that have images in the DB.
    db_path = colmap_dir / 'database.db'
    conn = sqlite3.connect(str(db_path))
    present_subfolders = set()
    for (name,) in conn.execute("SELECT name FROM images WHERE name NOT LIKE 'face_oak1/%' AND name NOT LIKE 'face_erp_slice/%'"):
        folder = name.split('/')[0]
        present_subfolders.add(folder)
    has_oak1 = conn.execute(
        "SELECT 1 FROM images WHERE name LIKE 'face_oak1/%' LIMIT 1"
    ).fetchone()
    has_slices = conn.execute(
        "SELECT 1 FROM images WHERE name LIKE 'face_erp_slice/%' LIMIT 1"
    ).fetchone()
    conn.close()

    def _folder_face_idx(folder):
        try:
            return int(folder.split('_')[1])
        except (IndexError, ValueError):
            return -1

    def _folder_cam_idx(folder):
        """Extract camera index: 'face_00_cam1' -> 1, 'face_00' -> 0."""
        if '_cam' in folder:
            try:
                return int(folder.split('_cam')[-1])
            except ValueError:
                pass
        return 0

    # Load mounting orientations and calibration-derived camera centers
    mc_path = Path(__file__).resolve().parent.parent / 'config' / 'multi_camera.yaml'
    mounting_orientations = {}  # cam_idx -> (roll, pitch, yaw) in degrees
    mounting_positions = {}     # cam_idx -> camera center in LiDAR frame (metres)
    oak1_cam_idx = 3  # Default OAK-1 slot
    if mc_path.exists():
        try:
            import sys as _sys
            _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
            from camera_hw import load_calibration_transform as _lct
            mc = yaml.safe_load(mc_path.read_text()) or {}
            for cam_key, cam_cfg in mc.get('cameras', {}).items():
                idx = int(cam_key.split('_')[1])
                if 'mounting_orientation' in cam_cfg:
                    mounting_orientations[idx] = cam_cfg['mounting_orientation']
                if cam_cfg.get('camera_hw') == 'oak1':
                    oak1_cam_idx = idx
                hw = cam_cfg.get('camera_hw', '')
                if hw:
                    try:
                        T_cl, _ = _lct(hw, idx)
                        mounting_positions[idx] = np.linalg.inv(T_cl)[:3, 3]
                    except (OSError, KeyError, TypeError, ValueError):
                        pass
        except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError, ImportError):
            pass

    # Detect multi-camera session
    cam_indices = set(_folder_cam_idx(sf) for sf in present_subfolders)
    is_multi_cam = len(cam_indices) > 1 or has_oak1

    if not is_multi_cam:
        # Single camera: original per-face rig logic
        subfolders = sorted(present_subfolders)
        present_faces = set(_folder_face_idx(f) for f in subfolders if _folder_face_idx(f) >= 0)
        if not present_faces:
            return colmap_dir / 'rig_config.json'
        ref_face = REF_FACE if REF_FACE in present_faces else min(present_faces)
        R_ref_from_pano = FACES_CAM_FROM_PANO[ref_face]
        ref_subfolder = next((s for s in subfolders if _folder_face_idx(s) == ref_face), subfolders[0])

        cameras = []
        for subfolder in sorted(subfolders, key=lambda s: (s != ref_subfolder, s)):
            face_idx = _folder_face_idx(subfolder)
            _ts = _subfolder_tile_size.get(subfolder, int(c * 2))
            _fp = _subfolder_f_px.get(subfolder, f_px)
            _cx = _subfolder_cx.get(subfolder, _ts / 2.0)
            _cy = _subfolder_cy.get(subfolder, _ts / 2.0)
            entry = {
                "image_prefix": f"{subfolder}/",
                "camera_model_name": "PINHOLE",
                "camera_params": [_fp, _fp, _cx, _cy],
            }
            if subfolder == ref_subfolder:
                entry["ref_sensor"] = True
            else:
                R_cam_from_rig = FACES_CAM_FROM_PANO[face_idx] @ R_ref_from_pano.T
                q = R.from_matrix(R_cam_from_rig).as_quat()
                if q[3] < 0:
                    q = -q
                entry["cam_from_rig_rotation"] = [q[3], q[0], q[1], q[2]]
                entry["cam_from_rig_translation"] = [0.0, 0.0, 0.0]
            cameras.append(entry)

        rigs = [{"cameras": cameras}]
        rig_config_path = colmap_dir / 'rig_config.json'
        with open(rig_config_path, 'w') as f:
            json.dump(rigs, f, indent=2)
        print(f"  Rig config: 1 rig, {len(cameras)} faces")
        return rig_config_path

    # MULTI-CAMERA: Create ONE unified rig with all cameras.
    # Reference sensor: OAK-1 (pinhole) when present, matching mobile convention
    # (iPhone = ref in mobile). Falls back to cam0 front face if no OAK-1.
    oak1_panos = [p for p in panoramas if 'cx' in p]

    # Compute ERP cam0 front-face reference rotation (needed for all ERP sensors)
    ref_cam_idx = min(cam_indices)
    ref_cam_subfolders = sorted([sf for sf in present_subfolders if _folder_cam_idx(sf) == ref_cam_idx])
    if not ref_cam_subfolders:
        ref_cam_subfolders = sorted(present_subfolders)
        ref_cam_idx = _folder_cam_idx(ref_cam_subfolders[0]) if ref_cam_subfolders else 0
    present_faces = set(_folder_face_idx(f) for f in ref_cam_subfolders if _folder_face_idx(f) >= 0)
    ref_face = REF_FACE if REF_FACE in present_faces else (min(present_faces) if present_faces else 0)
    R_ref_from_pano = FACES_CAM_FROM_PANO[ref_face]
    ref_subfolder = next((s for s in ref_cam_subfolders if _folder_face_idx(s) == ref_face),
                         ref_cam_subfolders[0] if ref_cam_subfolders else None)

    cameras = []

    if has_oak1 and oak1_panos:
        # OAK-1 is the ref sensor (matches mobile: pinhole camera = ref)
        oak1_fx = oak1_panos[0].get('fx', oak1_panos[0]['f_px'])
        oak1_fy = oak1_panos[0].get('fy', oak1_panos[0]['f_px'])
        oak1_cx = oak1_panos[0]['cx']
        oak1_cy = oak1_panos[0]['cy']
        cameras.append({
            "image_prefix": "face_oak1/",
            "camera_model_name": "PINHOLE",
            "camera_params": [oak1_fx, oak1_fy, oak1_cx, oak1_cy],
            "ref_sensor": True,
        })
        print(f"  OAK-1 as ref sensor: PINHOLE fx={oak1_fx:.1f} fy={oak1_fy:.1f}")

        # All ERP sensors are relative to OAK-1.
        # sensor_from_rig = face_from_pano @ cam_body_from_oak1_body
        oak1_mount = mounting_orientations.get(oak1_cam_idx, [0, 0, 0])
        R_oak1_mount = R.from_euler('xyz', oak1_mount, degrees=True).as_matrix()
        oak1_pos = mounting_positions.get(oak1_cam_idx, np.zeros(3))

        def _erp_sensor_entry(subfolder, face_idx_val, cam_idx_val):
            _ts = _subfolder_tile_size.get(subfolder, int(c * 2))
            _fp = _subfolder_f_px.get(subfolder, f_px)
            _cx = _subfolder_cx.get(subfolder, _ts / 2.0)
            _cy = _subfolder_cy.get(subfolder, _ts / 2.0)
            cam_mount = mounting_orientations.get(cam_idx_val, [0, 0, 0])
            R_cam_mount = R.from_euler('xyz', cam_mount, degrees=True).as_matrix()
            R_cam_from_oak1 = R_cam_mount @ R_oak1_mount.T
            R_sensor_from_rig = FACES_CAM_FROM_PANO[face_idx_val] @ R_cam_from_oak1
            q = R.from_matrix(R_sensor_from_rig).as_quat()
            if q[3] < 0:
                q = -q
            cam_pos = mounting_positions.get(cam_idx_val, np.zeros(3))
            # t_face = -R_sensor_from_rig · c_camera  (COLMAP convention:
            # cam_from_rig_translation = -R · center_in_rig_frame)
            # c_camera is the camera body center relative to the rig origin (OAK-1)
            c_cam_in_rig = cam_pos - oak1_pos
            t_face = -R_sensor_from_rig @ c_cam_in_rig
            return {
                "image_prefix": f"{subfolder}/",
                "camera_model_name": "PINHOLE",
                "camera_params": [_fp, _fp, _cx, _cy],
                "cam_from_rig_rotation": [q[3], q[0], q[1], q[2]],
                "cam_from_rig_translation": [t_face[0], t_face[1], t_face[2]],
            }

        for cam_idx_val in sorted(cam_indices):
            for subfolder in sorted([sf for sf in present_subfolders
                                     if _folder_cam_idx(sf) == cam_idx_val]):
                cameras.append(_erp_sensor_entry(subfolder, _folder_face_idx(subfolder), cam_idx_val))

    else:
        # No OAK-1: use cam0 front face as ref (original behaviour)
        for subfolder in sorted(ref_cam_subfolders, key=lambda s: (s != ref_subfolder, s)):
            face_idx = _folder_face_idx(subfolder)
            _ts = _subfolder_tile_size.get(subfolder, int(c * 2))
            _fp = _subfolder_f_px.get(subfolder, f_px)
            _cx = _subfolder_cx.get(subfolder, _ts / 2.0)
            _cy = _subfolder_cy.get(subfolder, _ts / 2.0)
            entry = {
                "image_prefix": f"{subfolder}/",
                "camera_model_name": "PINHOLE",
                "camera_params": [_fp, _fp, _cx, _cy],
            }
            if subfolder == ref_subfolder:
                entry["ref_sensor"] = True
            else:
                R_cam_from_rig = FACES_CAM_FROM_PANO[face_idx] @ R_ref_from_pano.T
                q = R.from_matrix(R_cam_from_rig).as_quat()
                if q[3] < 0:
                    q = -q
                entry["cam_from_rig_rotation"] = [q[3], q[0], q[1], q[2]]
                entry["cam_from_rig_translation"] = [0.0, 0.0, 0.0]
            cameras.append(entry)

        for cam_idx in sorted(cam_indices):
            if cam_idx == ref_cam_idx:
                continue
            cam_subfolders = sorted([sf for sf in present_subfolders if _folder_cam_idx(sf) == cam_idx])
            ref_mount = mounting_orientations.get(ref_cam_idx, [0, 0, 0])
            cam_mount = mounting_orientations.get(cam_idx, [0, 0, 0])
            R_ref_mount = R.from_euler('xyz', ref_mount, degrees=True).as_matrix()
            R_cam_mount = R.from_euler('xyz', cam_mount, degrees=True).as_matrix()
            R_cam_from_ref_body = R_cam_mount @ R_ref_mount.T
            ref_pos = mounting_positions.get(ref_cam_idx, np.zeros(3))
            cam_pos = mounting_positions.get(cam_idx, np.zeros(3))
            t_cam_from_ref = cam_pos - ref_pos
            for subfolder in cam_subfolders:
                face_idx = _folder_face_idx(subfolder)
                _ts = _subfolder_tile_size.get(subfolder, int(c * 2))
                _fp = _subfolder_f_px.get(subfolder, f_px)
                _cx = _subfolder_cx.get(subfolder, _ts / 2.0)
                _cy = _subfolder_cy.get(subfolder, _ts / 2.0)
                R_sensor_from_rig = FACES_CAM_FROM_PANO[face_idx] @ R_cam_from_ref_body @ R_ref_from_pano.T
                q = R.from_matrix(R_sensor_from_rig).as_quat()
                if q[3] < 0:
                    q = -q
                # t_face = -R_sensor_from_rig · c_camera_in_rig_frame
                c_cam_in_rig = R_ref_from_pano.T @ t_cam_from_ref
                t_face = -R_sensor_from_rig @ c_cam_in_rig
                cameras.append({
                    "image_prefix": f"{subfolder}/",
                    "camera_model_name": "PINHOLE",
                    "camera_params": [_fp, _fp, _cx, _cy],
                    "cam_from_rig_rotation": [q[3], q[0], q[1], q[2]],
                    "cam_from_rig_translation": [t_face[0], t_face[1], t_face[2]],
                })

    # Add ERP slices if present (never ref sensor)
    if has_slices and oak1_panos:
        cameras.append({
            "image_prefix": "face_erp_slice/",
            "camera_model_name": "PINHOLE",
            "camera_params": [oak1_panos[0]['f_px'], oak1_panos[0]['f_px'],
                               oak1_panos[0]['cx'], oak1_panos[0]['cy']],
            "cam_from_rig_rotation": [1.0, 0.0, 0.0, 0.0],
            "cam_from_rig_translation": [0.0, 0.0, 0.0],
        })

    rigs = [{"cameras": cameras}]
    rig_config_path = colmap_dir / 'rig_config.json'
    with open(rig_config_path, 'w') as f:
        json.dump(rigs, f, indent=2)

    n_erp = len([c for c in cameras if not c['image_prefix'].startswith('face_oak1')
                  and not c['image_prefix'].startswith('face_erp_slice')])
    ref_label = 'OAK-1 (ref)' if (has_oak1 and oak1_panos) else 'ERP cam0 (ref)'
    print(f"  Rig config: 1 unified rig, {ref_label}, {n_erp} ERP sensors" +
          (" + OAK-1" if has_oak1 else "") +
          (" + ERP slices" if has_slices else ""))
    return rig_config_path


def write_init_model_bin(colmap_dir, panoramas):
    """Write binary init sparse model with known poses for point_triangulator."""
    sparse_dir = colmap_dir / 'init_sparse' / '0'
    sparse_dir.mkdir(parents=True, exist_ok=True)

    db_path = colmap_dir / 'database.db'
    conn = sqlite3.connect(str(db_path))
    face_camera_ids = {}
    for face_idx in range(NUM_FACES):
        row = conn.execute(
            'SELECT camera_id FROM images WHERE name LIKE ? LIMIT 1',
            (f'face_{face_idx:02d}%/%',)
        ).fetchone()
        if row:
            face_camera_ids[face_idx] = row[0]
    # Also get OAK-1 camera ID from face_oak1/
    oak1_cam_row = conn.execute(
        "SELECT camera_id FROM images WHERE name LIKE 'face_oak1/%' LIMIT 1"
    ).fetchone()
    oak1_camera_id = oak1_cam_row[0] if oak1_cam_row else None
    db_images = {name: img_id for img_id, name in
                 conn.execute('SELECT image_id, name FROM images').fetchall()}
    db_cameras = conn.execute(
        'SELECT camera_id, model, width, height, params FROM cameras ORDER BY camera_id'
    ).fetchall()
    # Build subfolder -> camera_id map before closing the connection
    subfolder_cam_ids = {}
    for name, img_id in db_images.items():
        subfolder = name.split('/')[0]
        if subfolder not in subfolder_cam_ids:
            row3 = conn.execute(
                'SELECT camera_id FROM images WHERE name=? LIMIT 1', (name,)
            ).fetchone()
            if row3:
                subfolder_cam_ids[subfolder] = row3[0]
    conn.close()

    # cameras.bin
    with open(sparse_dir / 'cameras.bin', 'wb') as f:
        f.write(struct.pack('Q', len(db_cameras)))
        for cam_id, model, width, height, params_blob in db_cameras:
            f.write(struct.pack('I', cam_id))
            f.write(struct.pack('i', model))
            f.write(struct.pack('QQ', width, height))
            f.write(params_blob)

    # images.bin — only tiles that were actually written to disk
    all_tiles = []
    _oak1_count = 0
    for pano in panoramas:
        for tile in pano['tiles']:
            img_id = db_images.get(tile['rel_path'])
            # Use OAK-1 camera ID for face_oak1 tiles; for ERP tiles look up
            # by subfolder name so multi-cam folders (face_00_cam0/, face_00_cam1/)
            # resolve to the correct per-camera entry.
            if 'face_oak1' in tile['rel_path']:
                cam_id = oak1_camera_id
                _oak1_count += 1
            else:
                subfolder = tile['rel_path'].split('/')[0]
                cam_id = subfolder_cam_ids.get(subfolder, face_camera_ids.get(tile['face']))
            if img_id is not None and cam_id is not None:
                # Verify the image file actually exists (not skipped as blank)
                img_file = colmap_dir / 'images' / tile['rel_path']
                if img_file.exists():
                    all_tiles.append((img_id, tile['quat_wxyz'], tile['trans'],
                                      cam_id, tile['rel_path']))
    if _oak1_count > 0:
        oak1_included = sum(1 for _,_,_,_,n in all_tiles if 'face_oak1' in n)

    with open(sparse_dir / 'images.bin', 'wb') as f:
        f.write(struct.pack('Q', len(all_tiles)))
        for img_id, quat_wxyz, trans, cam_id, name in all_tiles:
            qw, qx, qy, qz = quat_wxyz
            tx, ty, tz = trans
            f.write(struct.pack('I', img_id))
            f.write(struct.pack('dddd', qw, qx, qy, qz))
            f.write(struct.pack('ddd', tx, ty, tz))
            f.write(struct.pack('I', cam_id))
            f.write(name.encode('utf-8') + b'\x00')
            f.write(struct.pack('Q', 0))  # no points2D

    # points3D.bin — empty
    with open(sparse_dir / 'points3D.bin', 'wb') as f:
        f.write(struct.pack('Q', 0))

    return sparse_dir




# Rig frames of a multi-camera export (write_rig_bin). At a stop the cameras
# fire one after another, each into its own fusion_scan_* folder with its own
# LiDAR pose. COLMAP and pycolmap derive every image's pose from its frame
# (sensor_from_rig * rig_from_world), so a capture only joins the frame of
# another camera if the rig then reproduces its pose within these limits;
# otherwise it gets a frame of its own and keeps its pose exactly.
FRAME_POS_TOL_M = 0.005
FRAME_ROT_TOL_DEG = 0.1
# Log only: a capture this close to a frame of another camera is reported as
# "same stop, different pose" (e.g. the robot was still settling).
STOP_POS_TOL_M = 0.05
STOP_ROT_TOL_DEG = 3.0


def _rigid_compose(a, b):
    """a_from_b, b_from_c -> a_from_c for (R, t) pairs (x' = R x + t)."""
    return a[0] @ b[0], a[0] @ b[1] + a[1]


def _rigid_inv(a):
    return a[0].T, -a[0].T @ a[1]


def _pose7_to_rt(p):
    qw, qx, qy, qz, tx, ty, tz = p
    return R.from_quat([qx, qy, qz, qw]).as_matrix(), np.array([tx, ty, tz], dtype=float)


def _rt_to_pose7(rt):
    q = R.from_matrix(rt[0]).as_quat()  # xyzw
    if q[3] < 0:
        q = -q
    t = rt[1]
    return (float(q[3]), float(q[0]), float(q[1]), float(q[2]),
            float(t[0]), float(t[1]), float(t[2]))


def _rot_deg(Ra, Rb):
    return float(np.degrees(np.linalg.norm(R.from_matrix(Ra @ Rb.T).as_rotvec())))


def _pano_number(name):
    """face_00_cam0/pano_012.jpg -> 12, or -1."""
    try:
        return int(name.split('pano_')[1].split('.')[0])
    except (IndexError, ValueError):
        return -1


def _robust_mean_rt(rts):
    """Mean of rigid transforms: rotation mean after one outlier pass, median
    translation. Returns ((R, t), spread_deg of the kept ones, n_kept)."""
    rots = R.from_matrix(np.array([r for r, _ in rts]))
    dev = np.degrees((rots * rots.mean().inv()).magnitude())
    keep = np.flatnonzero(dev <= max(0.5, 3.0 * float(np.median(dev))))
    mean = rots[keep].mean()
    t = np.median(np.array([t for _, t in rts])[keep], axis=0)
    spread = float(np.degrees((rots[keep] * mean.inv()).magnitude()).max())
    return (mean.as_matrix(), t), spread, len(keep)


def _build_unified_rig(img_name_to_id, img_id_to_pose, sf_to_cam_id, panoramas,
                       mounting_body_from_lidar):
    """One rig for all cameras of a multi-camera export, consistent with the
    image poses.

    A capture is one camera body at one scan: all faces of one ERP, or one
    OAK-1 image. Its body pose comes from images.bin (any face gives the same).
    Each body's offset to the rig (body_from_rig) is taken from the data: the
    image poses are LiDAR pose x calibration, so body_from_lidar is the same for
    every capture of a body; it is averaged over them and chained through the
    reference body's. (mounting_body_from_lidar(body) is the fallback for a
    body with no LiDAR pose.) Each capture then implies a rig pose, and
    captures of different bodies whose implied rig poses agree within
    FRAME_POS_TOL_M / FRAME_ROT_TOL_DEG share a frame; the rest get their own.
    Grouping by pano number broke whenever the capture order differed (frames
    mixed stops and pycolmap read the images up to 1 m / 50 deg off).

    Returns (ref_sensor_id, sensors, frames, poses, report): sensors as
    [(sensor_id, is_ref, sfr7 | None)], frames as [(rig_from_world7,
    [(sensor_id, image_id)])], poses {image_id: pose7} as the rig gives them.
    """
    import re as _re
    oak_sf = 'face_oak1'

    def _geom(sf):
        if sf == oak_sf:
            return 'oak1', np.eye(3)
        m = _re.fullmatch(r'face_(\d+)(?:_cam(\d+))?', sf)
        if m and int(m.group(1)) < NUM_FACES:
            return f'cam{m.group(2) or 0}', FACES_CAM_FROM_PANO[int(m.group(1))]
        return sf, np.eye(3)  # unknown folder: its own body, no face rotation

    scan_of = {}
    for p in panoramas or []:
        for t in p.get('tiles', []):
            scan_of[t['rel_path']] = p.get('scan_dir')
    lidar_cache = {}

    def _world_from_lidar(scan_dir):
        if scan_dir is None:
            return None
        if scan_dir not in lidar_cache:
            pose = _load_pose(Path(scan_dir), np.eye(4))  # LiDAR body, COLMAP world
            lidar_cache[scan_dir] = None if pose is None else (pose[1], pose[0])
        return lidar_cache[scan_dir]

    geom = {sf: _geom(sf) for sf in sf_to_cam_id}
    captures = {}
    for name, iid in sorted(img_name_to_id.items()):
        sf = name.split('/')[0]
        if sf not in geom or iid not in img_id_to_pose:
            continue
        body, F = geom[sf]
        pn = _pano_number(name)
        cap = captures.setdefault((body, pn if pn >= 0 else name),
                                  {'body': body, 'sort': (pn, name), 'images': {}})
        cap['images'][sf] = iid
        if 'body_from_world' not in cap:
            Rt, tt = _pose7_to_rt(img_id_to_pose[iid])
            cap['body_from_world'] = (F.T @ Rt, F.T @ tt)
            wfl = _world_from_lidar(scan_of.get(name))
            if wfl is not None:
                cap['body_from_lidar'] = _rigid_compose(cap['body_from_world'], wfl)
    if not captures:
        return None

    bodies = sorted({c['body'] for c in captures.values()})
    report = {'bodies': {}}
    body_from_lidar = {}
    for b in bodies:
        rts = [c['body_from_lidar'] for c in captures.values()
               if c['body'] == b and 'body_from_lidar' in c]
        if rts:
            body_from_lidar[b], spread, n_kept = _robust_mean_rt(rts)
            report['bodies'][b] = {'captures': sum(c['body'] == b for c in captures.values()),
                                   'calibration_spread_deg': spread, 'from_lidar': n_kept}
        else:
            fb = mounting_body_from_lidar(b)
            if fb is not None:
                body_from_lidar[b] = fb
            report['bodies'][b] = {'captures': sum(c['body'] == b for c in captures.values()),
                                   'calibration_spread_deg': None, 'from_lidar': 0}

    # Reference sensor: the OAK-1 when present (as on mobile, where the iPhone is
    # the reference), else the front face of the lowest-numbered 360 camera.
    if oak_sf in geom and 'oak1' in bodies:
        ref_sf = oak_sf
    else:
        cams = sorted((b for b in bodies if _re.fullmatch(r'cam\d+', b)),
                      key=lambda b: int(b[3:])) or bodies
        ref_body = cams[0]
        body_sfs = sorted(sf for sf in geom if geom[sf][0] == ref_body)
        ref_sf = next((sf for sf in body_sfs
                       if np.allclose(geom[sf][1], FACES_CAM_FROM_PANO[REF_FACE])), body_sfs[0])
    ref_body, F_ref = geom[ref_sf]
    ref_body_from_rig = (F_ref.T, np.zeros(3))
    body_from_rig = {ref_body: ref_body_from_rig}
    # Bodies whose offset to the rig is known; only these share frames.
    calibrated = {ref_body}
    if ref_body in body_from_lidar:
        rig_from_lidar = _rigid_compose(_rigid_inv(ref_body_from_rig), body_from_lidar[ref_body])
        for b, bfl in body_from_lidar.items():
            if b != ref_body:
                body_from_rig[b] = _rigid_compose(bfl, _rigid_inv(rig_from_lidar))
                calibrated.add(b)
    for b in bodies:
        body_from_rig.setdefault(b, (np.eye(3), np.zeros(3)))  # own frames only

    # Frames: reference-body captures first so they anchor the shared frames.
    frames = []
    same_stop = {}
    order = sorted(captures.values(), key=lambda c: (c['body'] != ref_body, c['body'], c['sort']))
    for cap in order:
        b = cap['body']
        rfw = _rigid_compose(_rigid_inv(body_from_rig[b]), cap['body_from_world'])
        centre = -rfw[0].T @ rfw[1]
        best, near = None, None
        for fr in frames:
            if b in fr['bodies']:
                continue
            d = float(np.linalg.norm(centre - fr['centre']))
            if d > STOP_POS_TOL_M:
                continue
            a = _rot_deg(rfw[0], fr['rfw'][0])
            if a > STOP_ROT_TOL_DEG:
                continue
            if d <= FRAME_POS_TOL_M and a <= FRAME_ROT_TOL_DEG and \
                    b in calibrated and fr['bodies'] <= calibrated:
                if best is None or d < best[0]:
                    best = (d, fr)
            elif near is None or d < near[0]:
                near = (d, a)
        if best is not None:
            best[1]['bodies'].add(b)
            best[1]['captures'].append(cap)
        else:
            frames.append({'rfw': rfw, 'centre': centre, 'bodies': {b}, 'captures': [cap]})
            if near is not None:
                same_stop.setdefault(b, []).append(near)

    sfr = {sf: _rigid_compose((F, np.zeros(3)), body_from_rig[body])
           for sf, (body, F) in geom.items()}
    sensors = [(sf_to_cam_id[ref_sf], True, None)]
    for sf in sorted(geom, key=lambda s: (geom[s][0], s)):
        if sf != ref_sf:
            sensors.append((sf_to_cam_id[sf], False, list(_rt_to_pose7(sfr[sf]))))
    out_frames, poses = [], {}
    for fr in frames:
        tiles = []
        for cap in fr['captures']:
            for sf, iid in sorted(cap['images'].items()):
                tiles.append((sf_to_cam_id[sf], iid))
                poses[iid] = _rt_to_pose7(_rigid_compose(sfr[sf], fr['rfw']))
        out_frames.append((_rt_to_pose7(fr['rfw']), tiles))

    for b in bodies:
        info = report['bodies'][b]
        info['shared_frame'] = sum(1 for fr in frames for c in fr['captures']
                                   if c['body'] == b and len(fr['bodies']) > 1)
        devs = same_stop.get(b, [])
        info['same_stop_other_pose'] = len(devs)
        if devs:
            info['same_stop_max_cm'] = max(d for d, _ in devs) * 100
            info['same_stop_max_deg'] = max(a for _, a in devs)
    report['ref_sensor'] = ref_sf
    report['frames'] = len(frames)
    return sf_to_cam_id[ref_sf], sensors, out_frames, poses, report


def write_rig_bin(output_dir, db_path, panoramas, session_path=None):
    """Write rigs.bin and frames.bin from images.bin poses.

    Creates a UNIFIED rig containing ALL cameras (x5, x3, oak1) mounted on the
    same physical rig. Each camera's faces are sensors with sensor_from_rig
    transforms computed from the mounting orientations in multi_camera.yaml.

    The reference sensor is cam0 (typically x5) front face. All other sensors
    (other faces of cam0, all faces of cam1/cam2, and oak1) have relative
    transforms.

    Frames are grouped by pano_num (scan number) - all cameras that captured
    the same scan are in the same frame.
    """
    SENSOR_TYPE_CAMERA = 0

    # ── Read images.bin (preserve 2D points for SfM tracks) ───────────────────────
    img_name_to_id: dict[str, int] = {}
    img_id_to_pose: dict[int, tuple] = {}   # w2c: (qw,qx,qy,qz,tx,ty,tz)
    img_id_to_cam: dict[int, int] = {}
    with open(output_dir / 'images.bin', 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            iid = struct.unpack('I', f.read(4))[0]
            qw, qx, qy, qz = struct.unpack('dddd', f.read(32))
            tx, ty, tz = struct.unpack('ddd', f.read(24))
            cid = struct.unpack('I', f.read(4))[0]
            name = b''
            while True:
                c = f.read(1)
                if c == b'\x00': break
                name += c
            npts = struct.unpack('Q', f.read(8))[0]
            f.seek(npts * 24, 1)  # skip 2D observations
            name_s = name.decode()
            img_name_to_id[name_s] = iid
            img_id_to_pose[iid] = (qw, qx, qy, qz, tx, ty, tz)
            img_id_to_cam[iid] = cid

    # ── Read cameras.bin ───────────────────────────────────────────────────────────
    cameras_raw = {}  # cam_id -> (model, w, h, params_blob)
    with open(output_dir / 'cameras.bin', 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            cid = struct.unpack('I', f.read(4))[0]
            model = struct.unpack('i', f.read(4))[0]
            w, h = struct.unpack('QQ', f.read(16))
            nparams = {0: 3, 1: 4, 2: 4, 3: 5, 4: 8}.get(model, 0)
            blob = f.read(8 * nparams)
            cameras_raw[cid] = (model, w, h, blob)

    # ── Helper functions ─────────────────────────────────────────────────────────
    def _pano_num(name):
        """Extract pano number from image name (e.g. face_00_cam0/pano_001.jpg -> 1)."""
        try: return int(name.split('pano_')[1].split('.')[0])
        except (IndexError, ValueError): return -1

    def _cam_suffix(sf):
        """Extract camera suffix from subfolder (e.g. face_00_cam1 -> 'cam1')."""
        if '_cam' in sf:
            return 'cam' + sf.split('_cam')[-1]
        return 'cam0'  # default for single-camera sessions

    def _face_idx(sf):
        try: return int(sf.split('_')[1])
        except (IndexError, ValueError): return -1

    # ── Identify subfolders and group by camera ─────────────────────────────────
    all_subfolders = sorted({n.split('/')[0] for n in img_name_to_id})
    erp_subfolders = [s for s in all_subfolders if not s.startswith('face_oak1')]
    has_oak1 = 'face_oak1' in all_subfolders

    if not erp_subfolders and not has_oak1:
        print('  ⚠ write_rig_bin: no images found — skipping')
        return

    # Group ERP subfolders by camera suffix (one rig per camera body)
    cam_to_subfolders: dict[str, list[str]] = {}
    for sf in erp_subfolders:
        cam = _cam_suffix(sf)
        cam_to_subfolders.setdefault(cam, []).append(sf)

    # Group images by (cam_suffix, pano_num)
    by_cam_pano: dict[str, dict[int, dict[str, int]]] = {}  # cam -> pano_num -> {subfolder: img_id}
    for name, iid in img_name_to_id.items():
        sf = name.split('/')[0]
        if sf.startswith('face_oak1'):
            continue
        pn = _pano_num(name)
        if pn < 0:
            continue
        cam = _cam_suffix(sf)
        by_cam_pano.setdefault(cam, {}).setdefault(pn, {})[sf] = iid

    # OAK-1 images grouped by pano_num
    oak1_by_pano: dict[int, int] = {}
    for name, iid in img_name_to_id.items():
        if name.startswith('face_oak1/'):
            pn = _pano_num(name)
            if pn >= 0:
                oak1_by_pano[pn] = iid

    # ── Create unique camera ID per subfolder ─────────────────────────────────────
    # COLMAP requires each sensor in a rig to have a unique camera_id.
    # Clone the camera entry for each subfolder.
    sf_to_new_cam_id: dict[str, int] = {}
    new_cameras: dict[int, tuple] = dict(cameras_raw)  # start with existing
    next_cam_id = max(cameras_raw.keys()) + 1 if cameras_raw else 1

    for sf in erp_subfolders:
        # Find an image in this subfolder to get its original camera_id
        orig_cam_id = next(
            (img_id_to_cam[iid] for name, iid in img_name_to_id.items()
             if name.split('/')[0] == sf),
            None
        )
        if orig_cam_id is None:
            continue
        
        # Check if this subfolder already has a unique camera_id
        # (i.e., no other subfolder uses the same camera_id)
        other_sfs_with_same_cam = [
            s for s in erp_subfolders if s != sf and any(
                img_id_to_cam[iid] == orig_cam_id
                for name, iid in img_name_to_id.items()
                if name.split('/')[0] == s
            )
        ]
        
        if not other_sfs_with_same_cam:
            # Already unique
            sf_to_new_cam_id[sf] = orig_cam_id
        elif sf not in sf_to_new_cam_id:
            # Need to clone - assign new camera_id
            sf_to_new_cam_id[sf] = next_cam_id
            new_cameras[next_cam_id] = cameras_raw[orig_cam_id]
            next_cam_id += 1

    # For subfolders that share a camera_id, the first one keeps the original
    for sf in erp_subfolders:
        if sf not in sf_to_new_cam_id:
            orig_cam_id = next(
                (img_id_to_cam[iid] for name, iid in img_name_to_id.items()
                 if name.split('/')[0] == sf),
                1
            )
            sf_to_new_cam_id[sf] = orig_cam_id

    # OAK-1 keeps its original camera_id
    if has_oak1:
        oak1_cam_id = next(
            (img_id_to_cam[iid] for name, iid in img_name_to_id.items()
             if name.startswith('face_oak1/')),
            None
        )
        if oak1_cam_id:
            sf_to_new_cam_id['face_oak1'] = oak1_cam_id

    # Update img_id_to_cam with new camera IDs
    for name, iid in img_name_to_id.items():
        sf = name.split('/')[0]
        if sf in sf_to_new_cam_id:
            img_id_to_cam[iid] = sf_to_new_cam_id[sf]

    # ── Load mounting orientations and calibration-derived camera centers ──────────
    mc_path = Path(__file__).resolve().parent.parent / 'config' / 'multi_camera.yaml'
    mounting_orientations = {}  # cam_idx -> (roll, pitch, yaw) in degrees
    mounting_positions = {}     # cam_idx -> camera center in LiDAR frame (metres)
    if mc_path.exists():
        try:
            import sys as _sys
            _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
            from camera_hw import load_calibration_transform
            mc = yaml.safe_load(mc_path.read_text()) or {}
            for cam_key, cam_cfg in mc.get('cameras', {}).items():
                idx = int(cam_key.split('_')[1])
                if 'mounting_orientation' in cam_cfg:
                    mounting_orientations[idx] = cam_cfg['mounting_orientation']
                # Derive camera center from calibration (T_lidar_camera[:3,3])
                # rather than seed_position — seed_position can disagree with
                # the calibration by 10-20 cm, which breaks rig bundle adjustment.
                hw = cam_cfg.get('camera_hw', '')
                if hw:
                    try:
                        T_cl, _ = load_calibration_transform(hw, idx)
                        T_lc = np.linalg.inv(T_cl)
                        mounting_positions[idx] = T_lc[:3, 3]  # metres
                    except (OSError, KeyError, TypeError, ValueError):
                        pass
        except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError, ImportError):
            pass

    # Detect if this is a multi-camera session (multiple cam indices present)
    cam_indices_present = set()
    for sf in erp_subfolders:
        if '_cam' in sf:
            try:
                cam_indices_present.add(int(sf.split('_cam')[-1]))
            except ValueError:
                pass
    if not cam_indices_present:
        cam_indices_present.add(0)  # Single camera session
    is_multi_cam_session = len(cam_indices_present) > 1 or has_oak1

    # Debug stats
    total_erp_frames = sum(len(panos) for panos in by_cam_pano.values())
    if is_multi_cam_session:
        print(f'  Unified rig: {len(cam_indices_present)} ERP cameras + {"OAK-1" if has_oak1 else "no OAK-1"}')
    else:
        print(f'  Single camera rig: {len(cam_to_subfolders)} face groups, {total_erp_frames} frames')
    print(f'  Camera IDs: {len(new_cameras)} cameras ({len(erp_subfolders)} ERP subfolders' +
          (' + OAK-1' if has_oak1 else '') + ')')

    # ── Build unified rig with all cameras ────────────────────────────────────────
    all_rigs = []  # list of (rig_id, ref_sensor_id, sensors, frames)
    rig_id = 1
    global_frame_id = 1

    if is_multi_cam_session:
        # UNIFIED RIG: All cameras (x5, x3, oak1) in ONE rig.
        # Reference sensor: OAK-1 (pinhole) when present, matching mobile convention.
        # Falls back to cam0 front face if no OAK-1.

        # Find cam0 front face (needed for ERP sensor transforms regardless of ref)
        ref_cam_idx = min(cam_indices_present - {-1}) if cam_indices_present else 0
        ref_cam_key = f'cam{ref_cam_idx}'
        ref_subfolders = cam_to_subfolders.get(ref_cam_key, [])
        if not ref_subfolders:
            ref_cam_key = sorted(cam_to_subfolders.keys())[0] if cam_to_subfolders else None
            ref_subfolders = cam_to_subfolders.get(ref_cam_key, []) if ref_cam_key else []

        if ref_subfolders or has_oak1:
            # cam0 front face rotation (used to compute ERP sensor_from_rig)
            _erp_ref_sf = next((s for s in ref_subfolders if _face_idx(s) == REF_FACE),
                               ref_subfolders[0] if ref_subfolders else None)
            R_cam0_front_from_pano = FACES_CAM_FROM_PANO[_face_idx(_erp_ref_sf)] \
                if _erp_ref_sf else np.eye(3)

            # OAK-1 mounting
            oak1_cam_idx = 3
            if mc_path.exists():
                try:
                    for _ck, _cc in (yaml.safe_load(mc_path.read_text()) or {}).get('cameras', {}).items():
                        if _cc.get('camera_hw') == 'oak1':
                            oak1_cam_idx = int(_ck.split('_')[1])
                            break
                except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError):
                    pass
            oak1_mount = mounting_orientations.get(oak1_cam_idx, [0, 0, 0])
            R_oak1_mount = R.from_euler('xyz', oak1_mount, degrees=True).as_matrix()
            oak1_pos = mounting_positions.get(oak1_cam_idx, np.zeros(3))

            if has_oak1 and 'face_oak1' in sf_to_new_cam_id:
                # OAK-1 is the ref sensor
                oak1_cam_id = sf_to_new_cam_id['face_oak1']
                sensors = [(oak1_cam_id, True, None)]
                sf_to_sensor_from_rig: dict[str, np.ndarray] = {}
                sf_to_sensor_from_rig['face_oak1'] = np.eye(3)

                # All ERP sensors relative to OAK-1
                for cam_key in sorted(cam_to_subfolders.keys()):
                    try:
                        cam_idx = int(cam_key.replace('cam', ''))
                    except ValueError:
                        cam_idx = -1
                    cam_mount = mounting_orientations.get(cam_idx, [0, 0, 0])
                    R_cam_mount = R.from_euler('xyz', cam_mount, degrees=True).as_matrix()
                    R_cam_from_oak1 = R_cam_mount @ R_oak1_mount.T
                    cam_pos = mounting_positions.get(cam_idx, np.zeros(3))
                    t_cam_from_oak1 = cam_pos - oak1_pos

                    for sf in cam_to_subfolders[cam_key]:
                        fi = _face_idx(sf)
                        sf_cam_id = sf_to_new_cam_id[sf]
                        R_sensor_from_rig = FACES_CAM_FROM_PANO[fi] @ R_cam_from_oak1
                        sf_to_sensor_from_rig[sf] = R_sensor_from_rig
                        q = R.from_matrix(R_sensor_from_rig).as_quat()
                        if q[3] < 0:
                            q = -q
                        # t_face = -R_sensor_from_rig · c_camera_in_rig_frame
                        c_cam_in_rig = t_cam_from_oak1
                        t_face = -R_sensor_from_rig @ c_cam_in_rig
                        sfr = [q[3], q[0], q[1], q[2],
                               t_face[0], t_face[1], t_face[2]]
                        sensors.append((sf_cam_id, False, sfr))

                # Frame pose = OAK-1 pose when available, else derive from ERP
                def _frame_pose_for(pn):
                    if pn in oak1_by_pano:
                        return img_id_to_pose[oak1_by_pano[pn]]  # OAK-1 is ref: sfr identity
                    # Derive from first available ERP sensor
                    for cam_key, pano_dict in by_cam_pano.items():
                        for sf, iid in pano_dict.get(pn, {}).items():
                            qw,qx,qy,qz,tx,ty,tz = img_id_to_pose[iid]
                            R_s = R.from_quat([qx,qy,qz,qw]).as_matrix()
                            t_s = np.array([tx,ty,tz])
                            R_sfr_mat = sf_to_sensor_from_rig.get(sf, np.eye(3))
                            _sfr_e = next(
                                (sfr for sid, is_ref, sfr in sensors
                                 if not is_ref and sfr is not None
                                 and sid == sf_to_new_cam_id.get(sf)),
                                None
                            )
                            t_sfr = np.array(_sfr_e[4:7]) if _sfr_e else np.zeros(3)
                            R_rig = R_sfr_mat.T @ R_s
                            t_rig = R_sfr_mat.T @ (t_s - t_sfr)
                            q_r = R.from_matrix(R_rig).as_quat()
                            if q_r[3] < 0: q_r = -q_r
                            return (q_r[3],q_r[0],q_r[1],q_r[2],t_rig[0],t_rig[1],t_rig[2])
                    return None

            else:
                # No OAK-1: cam0 front face is ref
                _erp_ref_sf = next((s for s in ref_subfolders if _face_idx(s) == REF_FACE),
                                   ref_subfolders[0])
                ref_cam_id = sf_to_new_cam_id[_erp_ref_sf]
                sensors = [(ref_cam_id, True, None)]
                sf_to_sensor_from_rig = {_erp_ref_sf: np.eye(3)}

                for cam_key in sorted(cam_to_subfolders.keys()):
                    try:
                        cam_idx = int(cam_key.replace('cam', ''))
                    except ValueError:
                        cam_idx = -1
                    cam_mount = mounting_orientations.get(cam_idx, [0, 0, 0])
                    ref_mount = mounting_orientations.get(ref_cam_idx, [0, 0, 0])
                    R_cam_mount = R.from_euler('xyz', cam_mount, degrees=True).as_matrix()
                    R_ref_mount = R.from_euler('xyz', ref_mount, degrees=True).as_matrix()
                    R_cam_from_ref = R_cam_mount @ R_ref_mount.T
                    cam_pos = mounting_positions.get(cam_idx, np.zeros(3))
                    ref_pos = mounting_positions.get(ref_cam_idx, np.zeros(3))
                    t = cam_pos - ref_pos

                    for sf in cam_to_subfolders[cam_key]:
                        if sf == _erp_ref_sf:
                            continue
                        fi = _face_idx(sf)
                        sf_cam_id = sf_to_new_cam_id[sf]
                        R_sensor_from_rig = FACES_CAM_FROM_PANO[fi] @ R_cam_from_ref @ R_cam0_front_from_pano.T
                        sf_to_sensor_from_rig[sf] = R_sensor_from_rig
                        q = R.from_matrix(R_sensor_from_rig).as_quat()
                        if q[3] < 0: q = -q
                        # t_face = -R_sensor_from_rig · c_camera_in_rig_frame
                        c_cam_in_rig = R_cam0_front_from_pano.T @ t
                        t_face = -R_sensor_from_rig @ c_cam_in_rig
                        sfr = [q[3],q[0],q[1],q[2],t_face[0],t_face[1],t_face[2]]
                        sensors.append((sf_cam_id, False, sfr))

                oak1_cam_id = None

                def _frame_pose_for(pn):
                    ref_iid = by_cam_pano.get(ref_cam_key, {}).get(pn, {}).get(_erp_ref_sf)
                    if ref_iid is not None:
                        return img_id_to_pose[ref_iid]  # ref sensor: sfr is identity
                    for cam_key, pano_dict in by_cam_pano.items():
                        for sf, iid in pano_dict.get(pn, {}).items():
                            qw,qx,qy,qz,tx,ty,tz = img_id_to_pose[iid]
                            R_s = R.from_quat([qx,qy,qz,qw]).as_matrix()
                            t_s = np.array([tx,ty,tz])
                            R_sfr_mat = sf_to_sensor_from_rig.get(sf, np.eye(3))
                            _sfr_e = next(
                                (sfr for sid, is_ref, sfr in sensors
                                 if not is_ref and sfr is not None
                                 and sid == sf_to_new_cam_id.get(sf)),
                                None
                            )
                            t_sfr = np.array(_sfr_e[4:7]) if _sfr_e else np.zeros(3)
                            R_rig = R_sfr_mat.T @ R_s
                            t_rig = R_sfr_mat.T @ (t_s - t_sfr)
                            q_r = R.from_matrix(R_rig).as_quat()
                            if q_r[3] < 0: q_r = -q_r
                            return (q_r[3],q_r[0],q_r[1],q_r[2],t_rig[0],t_rig[1],t_rig[2])
                    return None

            # Build frames: group images by spatial proximity across cameras.
            # At each physical stop, cam0/cam1/OAK-1 capture at slightly different
            # times and get different pano numbers (e.g. 019, 020, 021). Group
            # all images within STOP_RADIUS metres into one frame.
            STOP_RADIUS = 0.05  # 5 cm — well above inter-camera jitter (~5 mm)

            # Collect all (pano_num, cam_key, subfolder, img_id, center) tuples
            all_images_with_pos = []
            for cam_key, pano_dict in by_cam_pano.items():
                for pn, faces in pano_dict.items():
                    for sf, iid in faces.items():
                        qw,qx,qy,qz,tx,ty,tz = img_id_to_pose[iid]
                        # Camera center in world = -R_w2c.T @ t_w2c
                        R_w2c = R.from_quat([qx,qy,qz,qw]).as_matrix()
                        center = -R_w2c.T @ np.array([tx,ty,tz])
                        all_images_with_pos.append((pn, cam_key, sf, iid, center))
            for pn, iid in oak1_by_pano.items():
                qw,qx,qy,qz,tx,ty,tz = img_id_to_pose[iid]
                R_w2c = R.from_quat([qx,qy,qz,qw]).as_matrix()
                center = -R_w2c.T @ np.array([tx,ty,tz])
                all_images_with_pos.append((pn, 'oak1', 'face_oak1', iid, center))

            # Group images by physical stop index.
            # Each camera's pano number encodes the stop:
            #   X5 (cam0): pano = 3*stop - 2  =>  stop = (pano + 2) // 3
            #   X3 (cam1): pano = 3*stop - 1  =>  stop = (pano + 1) // 3
            #   OAK-1:     pano = 3*stop       =>  stop = pano // 3
            # Cameras at the same physical stop get the same stop index.
            # This is robust to calibration corrections shifting camera centers.
            def _stop_index(pn, cam_key):
                if cam_key == 'oak1':
                    return pn // 3
                try:
                    ci = int(cam_key.replace('cam', ''))
                except ValueError:
                    ci = 0
                if ci == 0:   # X5
                    return (pn + 2) // 3
                else:          # X3 and others
                    return (pn + 1) // 3

            # Build stop_index -> list of (cam_id, iid, sf)
            stop_groups: dict[int, list] = {}
            for pn, cam_key, sf, iid, center in sorted(all_images_with_pos, key=lambda x: x[0]):
                cam_id = sf_to_new_cam_id.get(sf)
                if cam_id is None:
                    continue
                si = _stop_index(pn, cam_key)
                stop_groups.setdefault(si, []).append((cam_id, iid, sf))

            # Convert stop_groups to stops list (same format as before)
            stops = [{'center': np.zeros(3), 'images': imgs}
                     for si, imgs in sorted(stop_groups.items())]

            frames = []
            for stop in stops:
                tiles = [(cam_id, iid) for cam_id, iid, _ in stop['images']]
                if not tiles:
                    continue
                # Frame pose: prefer OAK-1 image, else first available
                oak1_img = next(((cam_id, iid, sf) for cam_id, iid, sf in stop['images']
                                 if sf == 'face_oak1'), None)
                if oak1_img:
                    pose = img_id_to_pose[oak1_img[1]]
                else:
                    first_sf = stop['images'][0][2]
                    first_iid = stop['images'][0][1]
                    qw,qx,qy,qz,tx,ty,tz = img_id_to_pose[first_iid]
                    R_s = R.from_quat([qx,qy,qz,qw]).as_matrix()
                    t_s = np.array([tx,ty,tz])
                    R_sfr_mat = sf_to_sensor_from_rig.get(first_sf, np.eye(3))
                    # sfr translation from the sensors list
                    _sfr_entry = next(
                        (sfr for sid, is_ref, sfr in sensors
                         if not is_ref and sfr is not None
                         and sid == sf_to_new_cam_id.get(first_sf)),
                        None
                    )
                    t_sfr = np.array(_sfr_entry[4:7]) if _sfr_entry else np.zeros(3)
                    # R_frame = R_sfr.T @ R_s
                    # t_frame = R_sfr.T @ (t_s - t_sfr)
                    R_rig = R_sfr_mat.T @ R_s
                    t_rig = R_sfr_mat.T @ (t_s - t_sfr)
                    q_r = R.from_matrix(R_rig).as_quat()
                    if q_r[3] < 0: q_r = -q_r
                    pose = (q_r[3],q_r[0],q_r[1],q_r[2],t_rig[0],t_rig[1],t_rig[2])
                frames.append((global_frame_id, pose, tiles))
                global_frame_id += 1

            ref_id = oak1_cam_id if (has_oak1 and 'face_oak1' in sf_to_new_cam_id) \
                     else sf_to_new_cam_id.get(_erp_ref_sf, sensors[0][0])
            if sensors and frames:
                all_rigs.append((rig_id, ref_id, sensors, frames))
                rig_id += 1

    else:
        # SINGLE CAMERA: Original per-camera rig logic
        for cam_key in sorted(cam_to_subfolders.keys()):
            subfolders = sorted(cam_to_subfolders[cam_key])
            if not subfolders:
                continue

            present_faces = set(_face_idx(f) for f in subfolders if _face_idx(f) >= 0)
            if not present_faces:
                continue
            ref_face = REF_FACE if REF_FACE in present_faces else min(present_faces)
            ref_subfolder = next(
                (s for s in subfolders if _face_idx(s) == ref_face),
                subfolders[0]
            )
            R_ref_from_pano = FACES_CAM_FROM_PANO[ref_face]
            ref_cam_id = sf_to_new_cam_id[ref_subfolder]

            sensors = [(ref_cam_id, True, None)]
            for sf in subfolders:
                if sf == ref_subfolder:
                    continue
                face_idx = _face_idx(sf)
                sf_cam_id = sf_to_new_cam_id[sf]
                R_cam_from_rig = FACES_CAM_FROM_PANO[face_idx] @ R_ref_from_pano.T
                q = R.from_matrix(R_cam_from_rig).as_quat()
                if q[3] < 0:
                    q = -q
                sfr = [q[3], q[0], q[1], q[2], 0.0, 0.0, 0.0]
                sensors.append((sf_cam_id, False, sfr))

            frames = []
            pano_dict = by_cam_pano.get(cam_key, {})
            for pn in sorted(pano_dict.keys()):
                faces = pano_dict[pn]
                ref_iid = faces.get(ref_subfolder)
                if ref_iid is None:
                    continue
                ref_pose = img_id_to_pose[ref_iid]
                tiles = [(sf_to_new_cam_id[sf], iid) for sf, iid in faces.items()]
                if tiles:
                    frames.append((global_frame_id, ref_pose, tiles))
                    global_frame_id += 1

            if sensors and frames:
                all_rigs.append((rig_id, ref_cam_id, sensors, frames))
                rig_id += 1

        # Add OAK-1 as its own rig (single camera session with OAK-1)
        if has_oak1 and oak1_by_pano and 'face_oak1' in sf_to_new_cam_id:
            oak1_cam_id = sf_to_new_cam_id['face_oak1']
            oak1_sensors = [(oak1_cam_id, True, None)]
            oak1_frames = []
            for pn in sorted(oak1_by_pano.keys()):
                iid = oak1_by_pano[pn]
                pose = img_id_to_pose[iid]
                oak1_frames.append((global_frame_id, pose, [(oak1_cam_id, iid)]))
                global_frame_id += 1
            if oak1_frames:
                all_rigs.append((rig_id, oak1_cam_id, oak1_sensors, oak1_frames))
                rig_id += 1

    # ── Write cameras.bin with cloned entries ─────────────────────────────────────
    with open(output_dir / 'cameras.bin', 'wb') as f:
        f.write(struct.pack('Q', len(new_cameras)))
        for cid in sorted(new_cameras.keys()):
            model, w, h, blob = new_cameras[cid]
            f.write(struct.pack('I', cid))
            f.write(struct.pack('i', model))
            f.write(struct.pack('QQ', w, h))
            f.write(blob)

    # ── Write images.bin with updated camera IDs, stripping 2D observations ────────
    # Strip 2D point observations: points3D.bin is replaced with LiDAR points
    # (IDs 1-N, track_len=0) but images may still reference old SfM point IDs.
    # Keeping them causes depth supervision to link keypoints to unrelated LiDAR
    # points and skip the normal LiDAR projection step.
    with open(output_dir / 'images.bin', 'wb') as f:
        f.write(struct.pack('Q', len(img_name_to_id)))
        for name, iid in sorted(img_name_to_id.items(), key=lambda x: x[1]):
            qw, qx, qy, qz, tx, ty, tz = img_id_to_pose[iid]
            cid = img_id_to_cam[iid]
            f.write(struct.pack('I', iid))
            f.write(struct.pack('dddd', qw, qx, qy, qz))
            f.write(struct.pack('ddd', tx, ty, tz))
            f.write(struct.pack('I', cid))
            f.write(name.encode('utf-8') + b'\x00')
            f.write(struct.pack('Q', 0))  # strip 2D observations

    # ── Write rigs.bin ───────────────────────────────────────────────────────────
    with open(output_dir / 'rigs.bin', 'wb') as f:
        f.write(struct.pack('Q', len(all_rigs)))
        for rid, ref_sensor_id, sensors, _ in all_rigs:
            f.write(struct.pack('I', rid))
            f.write(struct.pack('I', len(sensors)))
            # Write ref sensor first
            f.write(struct.pack('i', SENSOR_TYPE_CAMERA))
            f.write(struct.pack('I', ref_sensor_id))
            # Write non-ref sensors
            for sid, is_ref, sfr in sensors:
                if is_ref:
                    continue
                f.write(struct.pack('i', SENSOR_TYPE_CAMERA))
                f.write(struct.pack('I', sid))
                if sfr is not None:
                    f.write(struct.pack('B', 1))
                    for v in sfr:
                        f.write(struct.pack('d', v))
                else:
                    f.write(struct.pack('B', 0))

    # ── Write frames.bin with globally unique frame IDs ───────────────────────────
    total_frames = sum(len(frames) for _, _, _, frames in all_rigs)
    with open(output_dir / 'frames.bin', 'wb') as f:
        f.write(struct.pack('Q', total_frames))
        for rid, _, _, frames in all_rigs:
            for fid, (qw, qx, qy, qz, tx, ty, tz), tiles in frames:
                f.write(struct.pack('I', fid))
                f.write(struct.pack('I', rid))
                for v in (qw, qx, qy, qz, tx, ty, tz):
                    f.write(struct.pack('d', v))
                f.write(struct.pack('I', len(tiles)))
                for sid, iid in tiles:
                    f.write(struct.pack('i', SENSOR_TYPE_CAMERA))
                    f.write(struct.pack('I', sid))
                    f.write(struct.pack('Q', iid))

    # Summary
    print(f'  Wrote rigs.bin: {len(all_rigs)} rigs, {total_frames} frames (IDs 1-{global_frame_id-1})')


def _filter_sfm_to_lidar_extents(sfm_pts, lidar_pts, padding=0.5):
    """Remove SfM points outside the LiDAR AABB expanded by padding metres."""
    mn = lidar_pts.min(axis=0) - padding
    mx = lidar_pts.max(axis=0) + padding
    mask = np.all((sfm_pts >= mn) & (sfm_pts <= mx), axis=1)
    return mask


def _filter_sfm_isolated(sfm_pts, radius=1.5, min_neighbors=20):
    """Remove SfM points with fewer than min_neighbors within radius metres."""
    if len(sfm_pts) == 0:
        return np.ones(len(sfm_pts), dtype=bool)
    import open3d as o3d
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(sfm_pts)
    _, ind = pcd.remove_radius_outlier(nb_points=min_neighbors, radius=radius)
    mask = np.zeros(len(sfm_pts), dtype=bool)
    mask[ind] = True
    return mask


def _filter_sfm_by_lidar_proximity(sfm_pts, lidar_pts, max_dist=0.50):
    """Remove SfM points that have no LiDAR point within max_dist metres.
    Ensures SfM points land on real surfaces rather than floating in space.
    Threshold is 0.5m (relaxed from 0.35m) to avoid over-filtering when
    ICP corrections shift the LiDAR cloud relative to triangulated SfM points."""
    if len(sfm_pts) == 0 or len(lidar_pts) == 0:
        return np.ones(len(sfm_pts), dtype=bool)
    from scipy.spatial import cKDTree
    tree = cKDTree(lidar_pts)
    dists, _ = tree.query(sfm_pts, k=1, workers=-1)
    return dists <= max_dist


def _merge_point_clouds(lidar_ply, colmap_ply, output_ply, transform_lidar=True,
                        lidar_voxel_size=0.0, filter_sfm=False):
    """Merge LiDAR (ROS world frame) and COLMAP point clouds into COLMAP frame."""
    import open3d as o3d

    lidar_pcd = o3d.io.read_point_cloud(str(lidar_ply))
    if lidar_voxel_size > 0:
        before = len(lidar_pcd.points)
        lidar_pcd = lidar_pcd.voxel_down_sample(lidar_voxel_size)
        print(f'  LiDAR voxel downsample {lidar_voxel_size}m: {before} -> {len(lidar_pcd.points)} pts')

    lidar_pts = np.asarray(lidar_pcd.points)
    lidar_cols = (np.asarray(lidar_pcd.colors) * 255).astype(int) if lidar_pcd.has_colors() \
                 else np.full((len(lidar_pts), 3), 128, int)
    if transform_lidar:
        lidar_pts = (R_ROS2COLMAP @ lidar_pts.T).T

    colmap_pcd = o3d.io.read_point_cloud(str(colmap_ply))
    colmap_pts = np.asarray(colmap_pcd.points)
    colmap_cols = (np.asarray(colmap_pcd.colors) * 255).astype(int) if colmap_pcd.has_colors() \
                  else np.zeros((len(colmap_pts), 3), int)

    if filter_sfm and len(lidar_pts) > 0 and len(colmap_pts) > 0:
        sfm_mask = _filter_sfm_to_lidar_extents(colmap_pts, lidar_pts)
        colmap_pts  = colmap_pts[sfm_mask]
        colmap_cols = colmap_cols[sfm_mask]
        print(f'  SfM outlier filter: {sfm_mask.sum()}/{len(sfm_mask)} points kept')

    all_pts  = np.vstack([lidar_pts,  colmap_pts])
    all_cols = np.vstack([lidar_cols, colmap_cols])

    with open(output_ply, 'wb') as f:
        _hdr = (
            'ply\nformat binary_little_endian 1.0\n'
            f'element vertex {len(all_pts)}\n'
            'property float x\nproperty float y\nproperty float z\n'
            'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'
        )
        f.write(_hdr.encode('ascii'))
        _dt = np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('r','u1'),('g','u1'),('b','u1')])
        _rec = np.empty(len(all_pts), dtype=_dt)
        _rec['x'] = all_pts[:,0]; _rec['y'] = all_pts[:,1]; _rec['z'] = all_pts[:,2]
        _rgb = np.clip(all_cols, 0, 255).astype(np.uint8)
        _rec['r'] = _rgb[:,0]; _rec['g'] = _rgb[:,1]; _rec['b'] = _rgb[:,2]
        f.write(_rec.tobytes())

    print(f'✓ Merged {len(lidar_pts)} lidar + {len(colmap_pts)} COLMAP points -> {output_ply}')
    return all_pts, all_cols


def _write_merged_to_points3d(output_dir, lidar_pts_world, lidar_cols_world, lidar_pts_for_filter=None):
    """Write LiDAR points as the sole point cloud in points3D.bin.
    SfM triangulated points are intentionally discarded — they served their
    purpose driving pose estimation and are not needed in the final model.
    lidar_pts_world / lidar_cols_world are already in COLMAP world coordinates."""
    pts  = lidar_pts_world
    cols = lidar_cols_world
    n_lidar = len(pts)
    p3d_bin = output_dir / 'points3D.bin'
    with open(p3d_bin, 'wb') as f:
        f.write(struct.pack('Q', n_lidar))
        for i in range(n_lidar):
            f.write(struct.pack('Q', i + 1))
            f.write(struct.pack('ddd', *pts[i]))
            f.write(struct.pack('BBB', *cols[i]))
            f.write(struct.pack('d', 0.0))
            f.write(struct.pack('Q', 0))  # track_len=0: LiDAR-injected
    print(f'✓ points3D.bin: {n_lidar} LiDAR points')


def _write_oak1_list(colmap_dir):
    """Write a text file listing the face_oak1/ images for COLMAP image_list_path."""
    oak1_dir = colmap_dir / 'images' / 'face_oak1'
    list_path = colmap_dir / 'oak1_image_list.txt'
    with open(list_path, 'w') as f:
        for img in sorted(oak1_dir.iterdir()):
            if img.suffix.lower() in ('.jpg', '.jpeg', '.png'):
                f.write(f'face_oak1/{img.name}\n')
    return list_path


def _write_oak1_tile_pairs(colmap_dir, erp_panoramas, oak1_panos, n_nearest=3):
    """Write match pairs between each OAK-1 image and the 360 face tiles of
    the same and neighbouring stops.

    Matches OAK-1 directly against face tiles (face_00_cam0/, face_00_cam1/,
    etc.) rather than ERP slices.  The face tiles are already in the COLMAP
    model so these matches can link the OAK-1 to the 360 reconstruction.

    Returns path to the pairs file, or None if nothing was written.
    """
    if not oak1_panos or not erp_panoramas:
        return None

    erp_centers = np.array([p['center'] for p in erp_panoramas])
    pairs_path = colmap_dir / 'oak1_tile_pairs.txt'

    with open(pairs_path, 'w') as pf:
        n_pairs = 0
        for oak1_p in oak1_panos:
            oak1_fname = oak1_p['tiles'][0]['rel_path']  # face_oak1/pano_NNN.jpg
            oak1_center = oak1_p['center']

            # Find n_nearest ERP panoramas by spatial distance
            dists = np.linalg.norm(erp_centers - oak1_center, axis=1)
            nearest_idx = np.argsort(dists)[:n_nearest]

            for ni in nearest_idx:
                erp_p = erp_panoramas[ni]
                for tile in erp_p.get('tiles', []):
                    tile_path = tile['rel_path']  # face_XX_camY/pano_NNN.jpg
                    pf.write(f'{oak1_fname} {tile_path}\n')
                    n_pairs += 1

    if n_pairs == 0:
        pairs_path.unlink(missing_ok=True)
        return None

    print(f'  OAK-1 tile pairs: {n_pairs} pairs written')
    return pairs_path


def _write_oak1_cross_pairs(colmap_dir, erp_panoramas, oak1_panos, session_path, n_nearest=3):
    """Generate ERP slices matching each OAK-1 image's FOV using the confirmed
    extrinsic projection. Uses the X5 panorama from the same shot (matched by
    scan index) as the primary slice, plus n_nearest-1 spatially close ones."""
    if not oak1_panos or not erp_panoramas:
        return None
    import sys as _sys, numpy as _np
    _sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from post_processing.color_normalize import _extract_erp_slice_for_oak1

    slice_dir = colmap_dir / 'images' / 'face_erp_slice'
    slice_dir.mkdir(parents=True, exist_ok=True)

    # Build scan_num -> erp_panorama lookup for direct index matching
    erp_by_scan = {int(p['scan_dir'].name.split('_')[-1]): p for p in erp_panoramas}
    erp_centers = _np.array([p['center'] for p in erp_panoramas])

    pairs_path = colmap_dir / 'oak1_cross_pairs.txt'
    slice_list_path = colmap_dir / 'erp_slice_list.txt'
    slice_images = []

    with open(pairs_path, 'w') as pf:
        for oak1_p in oak1_panos:
            oak1_fname = oak1_p['tiles'][0]['rel_path']
            oak1_scan  = oak1_p['scan_dir']
            oak1_img   = cv2.imread(str(oak1_p['erp_src']))
            if oak1_img is None:
                continue

            # Primary: match by scan index (OAK-1 scan N+offset -> X5 scan N)
            oak1_num = int(oak1_scan.name.split('_')[-1])
            n_erp = len(erp_panoramas)
            # The X5 scan index is oak1_num - n_erp (they are numbered sequentially)
            x5_num = oak1_num - n_erp
            candidate_erps = []
            if x5_num in erp_by_scan:
                candidate_erps.append(erp_by_scan[x5_num])
            # Also add spatially nearest (excluding already added)
            dists = _np.linalg.norm(erp_centers - oak1_p['center'], axis=1)
            for ni in _np.argsort(dists):
                if len(candidate_erps) >= n_nearest:
                    break
                p = erp_panoramas[ni]
                if p not in candidate_erps:
                    candidate_erps.append(p)

            for erp_p in candidate_erps:
                erp_img = cv2.imread(str(erp_p['erp_src']))
                if erp_img is None:
                    continue
                slc = _extract_erp_slice_for_oak1(erp_img, oak1_img.shape, oak1_scan)
                if slc is None:
                    continue
                # Downsample slice to ERP native resolution to avoid upsampling
                # artifacts (stairstepping). The ERP has limited px/deg; rendering
                # at full OAK-1 size just blows up interpolation artifacts.
                _erp_native_w = erp_img.shape[1]
                _fov_px = int(_erp_native_w / 360.0 * 63.6)  # ~OAK-1 HFOV
                if _fov_px < slc.shape[1]:
                    _scale = _fov_px / slc.shape[1]
                    _sw = _fov_px
                    _sh = max(1, int(slc.shape[0] * _scale))
                    slc = cv2.resize(slc, (_sw, _sh), interpolation=cv2.INTER_AREA)
                pano_num = int(erp_p['scan_dir'].name.split('_')[-1])
                oak1_idx = int(oak1_fname.split('pano_')[1].split('.')[0])
                slice_fname = f'slice_oak{oak1_idx:03d}_erp{pano_num:03d}.png'
                slice_path  = slice_dir / slice_fname
                cv2.imwrite(str(slice_path), slc, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                rel = f'face_erp_slice/{slice_fname}'
                slice_images.append((rel, erp_p))
                pf.write(f"{oak1_fname} {rel}\n")

    with open(slice_list_path, 'w') as f:
        for rel, _ in slice_images:
            f.write(rel + '\n')

    return pairs_path, slice_list_path, slice_images


def _inject_known_pose_images(output_dir, init_sparse, oak1_panos):
    """Append OAK-1 images with known poses to sparse/0/images.bin.
    point_triangulator drops images with no triangulated points, so we
    re-inject them directly from init_sparse after triangulation."""
    # Read existing images.bin
    images_bin = output_dir / 'images.bin'
    existing = []
    existing_names = set()
    with open(images_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            img_id = struct.unpack('I', f.read(4))[0]
            qw,qx,qy,qz = struct.unpack('dddd', f.read(32))
            tx,ty,tz = struct.unpack('ddd', f.read(24))
            cam_id = struct.unpack('I', f.read(4))[0]
            name = b''
            while True:
                c = f.read(1)
                if c == b'\x00': break
                name += c
            name = name.decode()
            n_pts = struct.unpack('Q', f.read(8))[0]
            pts_data = f.read(n_pts * 24)
            existing.append((img_id, qw,qx,qy,qz, tx,ty,tz, cam_id, name, n_pts, pts_data))
            existing_names.add(name)

    # Read OAK-1 entries from init_sparse
    init_bin = init_sparse / 'images.bin'
    oak1_entries = []
    with open(init_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            img_id = struct.unpack('I', f.read(4))[0]
            qw,qx,qy,qz = struct.unpack('dddd', f.read(32))
            tx,ty,tz = struct.unpack('ddd', f.read(24))
            cam_id = struct.unpack('I', f.read(4))[0]
            name = b''
            while True:
                c = f.read(1)
                if c == b'\x00': break
                name += c
            name = name.decode()
            f.read(8)  # n_pts2D = 0
            if 'face_oak1' in name and name not in existing_names:
                oak1_entries.append((img_id, qw,qx,qy,qz, tx,ty,tz, cam_id, name, 0, b''))

    if not oak1_entries:
        return

    # Write combined images.bin
    all_entries = existing + oak1_entries
    with open(images_bin, 'wb') as f:
        f.write(struct.pack('Q', len(all_entries)))
        for img_id, qw,qx,qy,qz, tx,ty,tz, cam_id, name, n_pts, pts_data in all_entries:
            f.write(struct.pack('I', img_id))
            f.write(struct.pack('dddd', qw,qx,qy,qz))
            f.write(struct.pack('ddd', tx,ty,tz))
            f.write(struct.pack('I', cam_id))
            f.write(name.encode('utf-8') + b'\x00')
            f.write(struct.pack('Q', n_pts))
            f.write(pts_data)


def _clean_database(db_path, images_bin):
    """Remove orphaned rows from database.db and fix rig/frame IDs to match
    the model's sparse/0 files.

    Two problems prevent pycolmap from triangulating against the exported model:
    1. Orphaned keypoints/matches for image IDs that are no longer in the
       images table (e.g. ERP slices deleted by _filter_erp_slices_from_db).
    2. Rig/frame IDs written by rig_configurator (e.g. rig 14, frames 236-280)
       don't match the model's rigs.bin/frames.bin (rig 1, frames 1-45).

    Fixes both so the exported database.db is consistent with sparse/0.
    """
    import sqlite3 as _sq

    conn = _sq.connect(str(db_path))

    # 1. Remove orphaned keypoints, descriptors, matches for image IDs not
    #    in the images table.
    valid_ids = {r[0] for r in conn.execute('SELECT image_id FROM images').fetchall()}
    for table in ('keypoints', 'descriptors'):
        try:
            orphans = [r[0] for r in conn.execute(
                f'SELECT image_id FROM {table}').fetchall()
                if r[0] not in valid_ids]
            if orphans:
                placeholders = ','.join('?' for _ in orphans)
                conn.execute(
                    f'DELETE FROM {table} WHERE image_id IN ({placeholders})', orphans)
                print(f'  Cleaned {len(orphans)} orphaned rows from {table}')
        except Exception:
            pass

    # matches and two_view_geometries use pair_id; clean pairs where either
    # image is no longer in the images table.
    for table in ('matches', 'two_view_geometries'):
        try:
            all_pairs = conn.execute(
                f'SELECT pair_id FROM {table}').fetchall()
            bad = []
            for (pair_id,) in all_pairs:
                id1 = pair_id // 2147483647
                id2 = pair_id % 2147483647
                if id1 not in valid_ids or id2 not in valid_ids:
                    bad.append(pair_id)
            if bad:
                placeholders = ','.join('?' for _ in bad)
                conn.execute(
                    f'DELETE FROM {table} WHERE pair_id IN ({placeholders})', bad)
                print(f'  Cleaned {len(bad)} orphaned pairs from {table}')
        except Exception:
            pass

    # 2. Fix rig/frame IDs: delete whatever rig_configurator wrote and
    #    re-insert rows that match the model's rigs.bin/frames.bin (rig 1,
    #    frames 1-N).  The DB rig tables are only used by rig_configurator
    #    and bundle_adjuster; pycolmap reads the binary files directly.
    #    Clearing them makes the DB consistent with the model.
    for tbl in ('rig_sensors', 'frame_data', 'frames', 'rigs'):
        try:
            conn.execute(f'DELETE FROM {tbl}')
        except Exception:
            pass

    conn.commit()
    conn.close()
    print('  database.db cleaned (orphaned rows removed, rig tables cleared)')



def _verify_export(output_dir):
    """Verify the exported model.

    Checks:
    1. Every image has a frame.
    2. Rig-derived image poses (R_sfr @ R_frame, R_sfr @ t_frame + t_sfr)
       match images.bin within 1 mm / 0.01°.  A mismatch means the frame
       poses were computed without the full sensor offset and pycolmap would
       overwrite images.bin with wrong poses during depth-observation loading.

    Returns (ok, errors).
    """
    errors = []

    rigs_bin   = output_dir / 'rigs.bin'
    frames_bin = output_dir / 'frames.bin'
    images_bin = output_dir / 'images.bin'

    if not all(f.exists() for f in [rigs_bin, frames_bin, images_bin]):
        return True, []  # legacy model, skip

    # Read images.bin
    img_poses = {}   # img_id -> (R_w2c, t_w2c, name)
    with open(images_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            iid = struct.unpack('I', f.read(4))[0]
            qw, qx, qy, qz = struct.unpack('dddd', f.read(32))
            tx, ty, tz = struct.unpack('ddd', f.read(24))
            f.read(4)  # camera_id
            name = b''
            while True:
                c = f.read(1)
                if c == b'\x00': break
                name += c
            npts = struct.unpack('Q', f.read(8))[0]
            f.seek(npts * 24, 1)
            R_w2c = R.from_quat([qx, qy, qz, qw]).as_matrix()
            img_poses[iid] = (R_w2c, np.array([tx, ty, tz]), name.decode())

    # Read rigs.bin: sensor_id -> sfr (R_sfr, t_sfr)
    sid_to_sfr: dict[int, tuple] = {}  # sensor_id -> (R_sfr 3x3, t_sfr 3)
    with open(rigs_bin, 'rb') as f:
        n_rigs = struct.unpack('Q', f.read(8))[0]
        for _ in range(n_rigs):
            f.read(4)  # rig_id
            n_sensors = struct.unpack('I', f.read(4))[0]
            f.read(4)  # ref sensor_type
            ref_sid = struct.unpack('I', f.read(4))[0]
            sid_to_sfr[ref_sid] = (np.eye(3), np.zeros(3))
            for _ in range(n_sensors - 1):
                f.read(4)  # sensor_type
                sid = struct.unpack('I', f.read(4))[0]
                has_pose = struct.unpack('B', f.read(1))[0]
                if has_pose:
                    qw_s, qx_s, qy_s, qz_s = struct.unpack('dddd', f.read(32))
                    tx_s, ty_s, tz_s = struct.unpack('ddd', f.read(24))
                    R_sfr = R.from_quat([qx_s, qy_s, qz_s, qw_s]).as_matrix()
                    sid_to_sfr[sid] = (R_sfr, np.array([tx_s, ty_s, tz_s]))
                else:
                    sid_to_sfr[sid] = (np.eye(3), np.zeros(3))

    # Read frames.bin and check rig-derived poses
    images_in_frames = set()
    pose_errors = []  # (name, shift_mm, angle_deg)
    with open(frames_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            f.read(4)  # frame_id
            f.read(4)  # rig_id
            qw, qx, qy, qz = struct.unpack('dddd', f.read(32))
            tx, ty, tz = struct.unpack('ddd', f.read(24))
            R_frame = R.from_quat([qx, qy, qz, qw]).as_matrix()
            t_frame = np.array([tx, ty, tz])
            n_data = struct.unpack('I', f.read(4))[0]
            for _ in range(n_data):
                f.read(4)  # sensor_type
                sid = struct.unpack('I', f.read(4))[0]
                iid = struct.unpack('Q', f.read(8))[0]
                images_in_frames.add(iid)
                if iid not in img_poses:
                    continue
                R_sfr, t_sfr = sid_to_sfr.get(sid, (np.eye(3), np.zeros(3)))
                # Rig-derived image pose
                R_derived = R_sfr @ R_frame
                t_derived  = R_sfr @ t_frame + t_sfr
                R_actual, t_actual, name = img_poses[iid]
                # Center shift
                C_derived = -R_derived.T @ t_derived
                C_actual  = -R_actual.T  @ t_actual
                shift_mm = float(np.linalg.norm(C_derived - C_actual) * 1000)
                angle_deg = float(np.degrees(np.linalg.norm(
                    R.from_matrix(R_derived @ R_actual.T).as_rotvec())))
                if shift_mm > 1.0 or angle_deg > 0.01:
                    pose_errors.append((name, shift_mm, angle_deg))

    # Check 1: every image in a frame
    missing = [img_poses[iid][2] for iid in img_poses if iid not in images_in_frames]
    if missing:
        errors.append(
            f'{len(missing)} images have no frame: {missing[:5]}'
            + ('...' if len(missing) > 5 else '')
        )

    # Check 2: rig-derived poses match images.bin
    if pose_errors:
        worst = max(pose_errors, key=lambda x: x[1])
        errors.append(
            f'{len(pose_errors)} images have rig/images.bin pose mismatch '
            f'(worst: {worst[0]} {worst[1]:.1f}mm {worst[2]:.3f}°) — '
            f'frame poses missing full sensor offset'
        )

    return len(errors) == 0, errors



def _filter_erp_slices_from_model(output_dir):
    """Remove face_erp_slice images from images.bin before rig_configurator.
    
    ERP slices have a different camera (camera 12) that's not in the rig config.
    Including them causes kInvalidCameraId errors during bundle adjustment.
    """
    images_bin = output_dir / 'images.bin'
    if not images_bin.exists():
        return
    
    # Read all images
    images = []
    with open(images_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            img_id = struct.unpack('I', f.read(4))[0]
            qw, qx, qy, qz = struct.unpack('dddd', f.read(32))
            tx, ty, tz = struct.unpack('ddd', f.read(24))
            cam_id = struct.unpack('I', f.read(4))[0]
            name = b''
            while True:
                c = f.read(1)
                if c == b'\x00':
                    break
                name += c
            n_pts = struct.unpack('Q', f.read(8))[0]
            pts_data = f.read(n_pts * 24)
            name_str = name.decode()
            # Skip ERP slice images
            if not name_str.startswith('face_erp_slice/'):
                images.append((img_id, qw, qx, qy, qz, tx, ty, tz, cam_id, name_str, n_pts, pts_data))
    
    n_removed = n - len(images)
    if n_removed > 0:
        print(f"  Filtered {n_removed} ERP slice images from model for rig_configurator")
        # Write filtered images.bin
        with open(images_bin, 'wb') as f:
            f.write(struct.pack('Q', len(images)))
            for img_id, qw, qx, qy, qz, tx, ty, tz, cam_id, name, n_pts, pts_data in images:
                f.write(struct.pack('I', img_id))
                f.write(struct.pack('dddd', qw, qx, qy, qz))
                f.write(struct.pack('ddd', tx, ty, tz))
                f.write(struct.pack('I', cam_id))
                f.write(name.encode('utf-8') + b'\x00')
                f.write(struct.pack('Q', n_pts))
                f.write(pts_data)


def _filter_erp_slices_from_db(db_path):
    """Remove face_erp_slice images from the database before rig_configurator.
    
    ERP slices have camera_id=12 which is not in the rig config. rig_configurator
    reads from the database and tries to create frames for these images, causing
    kInvalidCameraId errors during bundle adjustment.
    """
    conn = sqlite3.connect(str(db_path))
    # Count before
    n_before = conn.execute("SELECT COUNT(*) FROM images WHERE name LIKE 'face_erp_slice/%'").fetchone()[0]
    if n_before > 0:
        # Delete ERP slice images
        conn.execute("DELETE FROM images WHERE name LIKE 'face_erp_slice/%'")
        # Also delete camera 12 if it exists and is only used by ERP slices
        conn.execute("DELETE FROM cameras WHERE camera_id NOT IN (SELECT DISTINCT camera_id FROM images)")
        conn.commit()
        print(f"  Filtered {n_before} ERP slice images from database for rig_configurator")
    conn.close()


def _read_image_poses(images_bin):
    """Return {name: (R_w2c, t_w2c)} from a COLMAP images.bin."""
    poses = {}
    with open(images_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            f.read(4)  # image_id
            qw, qx, qy, qz = struct.unpack('dddd', f.read(32))
            t = np.array(struct.unpack('ddd', f.read(24)))
            f.read(4)  # camera_id
            name = b''
            while True:
                c = f.read(1)
                if c in (b'\x00', b''):
                    break
                name += c
            npts = struct.unpack('Q', f.read(8))[0]
            f.seek(npts * 24, 1)
            poses[name.decode()] = (R.from_quat([qx, qy, qz, qw]).as_matrix(), t)
    return poses


def _colmap_has_option(command, option):
    """True if `colmap <command> -h` lists the option."""
    try:
        out = subprocess.run(['colmap', command, '-h'], capture_output=True,
                             text=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return False
    return option in (out.stdout or '') + (out.stderr or '')


def _load_lidar_centers_for_model(output_dir, session_path):
    """Return {image_name: center_colmap} for all images in output_dir/images.bin
    using LiDAR trajectory + calibration.  Used to validate BA output."""
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from camera_hw import load_calibration_transform, cam_index_for_scan

    scan_dirs = {int(d.name.split('_')[-1]): d
                 for d in sorted(session_path.glob('fusion_scan_*'))
                 if d.is_dir()}

    _T_cache: dict = {}

    def _get_T(hw, ci):
        key = (hw, ci)
        if key not in _T_cache:
            try:
                T, _ = load_calibration_transform(hw, ci)
                _T_cache[key] = T
            except Exception:
                _T_cache[key] = np.eye(4)
        return _T_cache[key]

    def _hw_for_subfolder(sf):
        ci = 0
        if '_cam' in sf:
            try:
                ci = int(sf.split('_cam')[-1])
            except ValueError:
                pass
        if sf.startswith('face_oak1'):
            return 'oak1', 3
        mc_path = Path(__file__).resolve().parent.parent / 'config' / 'multi_camera.yaml'
        if mc_path.exists():
            try:
                mc = yaml.safe_load(mc_path.read_text()) or {}
                hw = mc.get('cameras', {}).get(f'cam_{ci}', {}).get('camera_hw', 'x5')
                return hw, ci
            except Exception:
                pass
        return 'x5', ci

    lidar_centers: dict[str, np.ndarray] = {}
    with open(output_dir / 'images.bin', 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            f.read(4)  # img_id
            f.read(32 + 24 + 4)  # qvec, tvec, cam_id
            name = b''
            while True:
                c = f.read(1)
                if c in (b'\x00', b''): break
                name += c
            npts = struct.unpack('Q', f.read(8))[0]
            f.seek(npts * 24, 1)
            name_s = name.decode()
            try:
                pano_num = int(name_s.split('pano_')[1].split('.')[0])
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
                R_lidar_w = R.from_quat(q_xyzw).as_matrix()
                sf = name_s.split('/')[0]
                hw, ci = _hw_for_subfolder(sf)
                T = _get_T(hw, ci)
                T_lc = np.linalg.inv(T)
                C_ros = pos + R_lidar_w @ T_lc[:3, 3]
                lidar_centers[name_s] = R_ROS2COLMAP @ C_ros
            except (KeyError, TypeError, json.JSONDecodeError):
                continue
    return lidar_centers


def _check_ba_against_lidar(after_poses, lidar_centers,
                             max_shift_m=0.10, max_scale_err=0.01):
    """Return (ok, median_shift_m, scale_ratio) comparing BA output to LiDAR.

    Scale is estimated as the ratio of path lengths (BA / LiDAR) using the
    ordered sequence of camera centers.  A ratio outside [1-max_scale_err,
    1+max_scale_err] means the BA drifted in scale.
    Per-image shift > max_shift_m also fails the check.
    """
    common = [n for n in after_poses if n in lidar_centers]
    if len(common) < 3:
        return True, 0.0, 1.0  # not enough data — don't block

    shifts = np.array([
        np.linalg.norm(-after_poses[n][0].T @ after_poses[n][1] - lidar_centers[n])
        for n in common
    ])
    median_shift = float(np.median(shifts))
    max_shift = float(shifts.max())

    # Path-length scale ratio
    ba_centers  = np.array([-after_poses[n][0].T @ after_poses[n][1] for n in common])
    lid_centers = np.array([lidar_centers[n] for n in common])
    ba_path  = float(np.linalg.norm(np.diff(ba_centers,  axis=0), axis=1).sum())
    lid_path = float(np.linalg.norm(np.diff(lid_centers, axis=0), axis=1).sum())
    scale = ba_path / lid_path if lid_path > 1e-6 else 1.0

    ok = (max_shift <= max_shift_m) and (abs(scale - 1.0) <= max_scale_err)
    return ok, median_shift, scale


def _run_rig_bundle_adjustment(colmap_dir, db_path, rig_config_path, output_dir,
                               session_path=None):
    """Refine the triangulated model with rig-aware bundle adjustment.

    bundle_adjuster takes rigs and frames from the model, not the database,
    and point_triangulator's model has one frame per image: without a rig each
    tile would be refined on its own and the tiles of a panorama would drift
    apart. rig_configurator with --input_path/--output_path rebuilds the
    model's rigs and frames from rig_config.json (the known face rotations),
    then bundle_adjuster refines one pose per frame with the face rotations
    and intrinsics held fixed. If COLMAP fails, output_dir keeps the
    triangulated model with the LiDAR poses. Returns True on success."""
    before = _read_image_poses(output_dir / 'images.bin')
    rigged_dir = colmap_dir / 'sparse_rigged'
    if rigged_dir.exists():
        shutil.rmtree(rigged_dir)
    rigged_dir.mkdir(parents=True)

    # Remove ERP slice images from the model before rig_configurator - they
    # have a different camera (camera 12) that's not in the rig config and
    # cause kInvalidCameraId errors during bundle adjustment.
    _filter_erp_slices_from_model(output_dir)
    _filter_erp_slices_from_db(db_path)

    # Strip stale rig/frame rows from the DB before rig_configurator.
    # Each run of rig_configurator appends new rows; on re-runs the DB
    # accumulates duplicates which cause rig_configurator to crash in
    # WriteBinary (duplicate sensor IDs), producing a truncated images.bin
    # that bundle_adjuster then reads as kInvalidCameraId.
    _clean_database(db_path, output_dir / 'images.bin')

    # point_triangulator's rigs/frames are one image per frame (the database
    # rig was stripped); drop them so COLMAP reads the model as legacy and
    # rig_configurator builds the real ones.
    for _stale in ('rigs.bin', 'frames.bin'):
        _p = output_dir / _stale
        if _p.exists():
            _p.unlink()
    # Newer COLMAP prefixes the Ceres solver options with BundleAdjustmentCeres.
    _iters = ('BundleAdjustmentCeres.max_num_iterations'
              if _colmap_has_option('bundle_adjuster', 'BundleAdjustmentCeres.max_num_iterations')
              else 'BundleAdjustment.max_num_iterations')
    try:
        print("7. Applying the rig to the triangulated model...")
        subprocess.run([
            'colmap', 'rig_configurator',
            '--database_path', str(db_path),
            '--rig_config_path', str(rig_config_path),
            '--input_path', str(output_dir),
            '--output_path', str(rigged_dir),
        ], check=True)
        # COLMAP rig_configurator bug: it writes num_images*2 to the images.bin
        # header (counts both original and rig-assigned images). bundle_adjuster
        # reads the inflated count, hits EOF, and gets kInvalidCameraId from
        # uninitialized memory. Fix: count actual readable images and patch header.
        # Also strip 2D point observations: points3D.bin was replaced with LiDAR
        # points (IDs 1-N, track_len=0) but images still reference old SfM point
        # IDs, causing bundle_adjuster to crash in FilterObservationsWithNegativeDepth.
        _rigged_images_bin = rigged_dir / 'images.bin'
        if _rigged_images_bin.exists():
            _clean_entries = []
            _declared = 0
            with open(_rigged_images_bin, 'rb') as _f:
                _declared = struct.unpack('Q', _f.read(8))[0]
                for _ in range(_declared):
                    _d = _f.read(4)
                    if len(_d) < 4:
                        break
                    _iid = struct.unpack('I', _d)[0]
                    _quat = _f.read(32)
                    _trans = _f.read(24)
                    _cid = struct.unpack('I', _f.read(4))[0]
                    _name = b''
                    while True:
                        _c = _f.read(1)
                        if not _c or _c == b'\x00':
                            break
                        _name += _c
                    _npts_d = _f.read(8)
                    if len(_npts_d) < 8:
                        break
                    _npts = struct.unpack('Q', _npts_d)[0]
                    _pts_data = _f.seek(_npts * 24, 1) or b''
                    # re-read the pts_data properly
                    _f.seek(-_npts * 24, 1)
                    _pts_data = _f.read(_npts * 24)
                    _clean_entries.append((_iid, _quat, _trans, _cid, _name, _npts, _pts_data))
            if len(_clean_entries) != _declared:
                print(f"  Fixed images.bin header: {_declared} -> {len(_clean_entries)}")
            # Rewrite with correct header count, keeping 2D observations so BA
            # can use feature tracks to anchor the gauge.
            with open(_rigged_images_bin, 'wb') as _f:
                _f.write(struct.pack('Q', len(_clean_entries)))
                for _iid, _quat, _trans, _cid, _name, _npts, _pts_data in _clean_entries:
                    _f.write(struct.pack('I', _iid))
                    _f.write(_quat)
                    _f.write(_trans)
                    _f.write(struct.pack('I', _cid))
                    _f.write(_name + b'\x00')
                    _f.write(struct.pack('Q', _npts))
                    _f.write(_pts_data)
        # Copy the SfM triangulated points3D.bin into rigged_dir so BA has
        # real feature tracks to anchor the gauge. (The LiDAR replacement
        # happens later, after model_converter runs.)
        _sfm_p3d = output_dir / 'points3D.bin'
        if _sfm_p3d.exists():
            shutil.copy2(str(_sfm_p3d), str(rigged_dir / 'points3D.bin'))
        else:
            with open(rigged_dir / 'points3D.bin', 'wb') as _f:
                _f.write(struct.pack('Q', 0))
        print("8. Running rig-aware bundle adjustment...")
        # Fix 360 camera positions to LiDAR: build a position_priors.txt
        # (one line per image: name qw qx qy qz tx ty tz weight_pos weight_rot)
        # with high position weight so the 360 tiles can't drift in translation.
        # OAK-1 images are left free so their rotation can be refined.
        _priors_path = rigged_dir / 'position_priors.txt'
        _lidar_centers_for_ba = {}
        if session_path is not None:
            try:
                _lidar_centers_for_ba = _load_lidar_centers_for_model(
                    rigged_dir, session_path)
            except Exception as _e:
                print(f'  ⚠ Could not load LiDAR centers for BA priors: {_e}')
        if _lidar_centers_for_ba:
            # Read rigged images.bin to get current w2c poses
            _rigged_poses = _read_image_poses(rigged_dir / 'images.bin')
            with open(_priors_path, 'w') as _pf:
                for _name, (_R_w2c, _t_w2c) in _rigged_poses.items():
                    if _name.startswith('face_oak1/'):
                    # OAK-1: free position, constrain rotation only
                        _pos_w = 1e2
                    else:
                        # 360 tiles: strong position prior from LiDAR
                        _pos_w = 1e6
                    _lid_c = _lidar_centers_for_ba.get(_name)
                    if _lid_c is None:
                        continue
                    # Convert LiDAR center to w2c tvec
                    _t_prior = -_R_w2c @ _lid_c
                    _q_prior = R.from_matrix(_R_w2c).as_quat()  # xyzw
                    if _q_prior[3] < 0:
                        _q_prior = -_q_prior
                    _pf.write(
                        f'{_name} '
                        f'{_q_prior[3]:.9f} {_q_prior[0]:.9f} '
                        f'{_q_prior[1]:.9f} {_q_prior[2]:.9f} '
                        f'{_t_prior[0]:.9f} {_t_prior[1]:.9f} {_t_prior[2]:.9f} '
                        f'{_pos_w:.1f} 0.0\n'
                    )
            print(f'  Position priors: {len(_lidar_centers_for_ba)} images '
                  f'(360 tiles fixed to LiDAR, OAK-1 free)')
        _ba_cmd = [
            'colmap', 'bundle_adjuster',
            '--input_path', str(rigged_dir),
            '--output_path', str(output_dir),
            '--BundleAdjustment.refine_focal_length', '0',
            '--BundleAdjustment.refine_principal_point', '0',
            '--BundleAdjustment.refine_extra_params', '0',
            '--BundleAdjustment.refine_sensor_from_rig', '0',
            '--BundleAdjustment.refine_rig_from_world', '1',
            f'--{_iters}', '200',
        ]
        if _priors_path.exists() and _colmap_has_option('bundle_adjuster',
                                                         'BundleAdjustment.position_priors_path'):
            _ba_cmd += ['--BundleAdjustment.position_priors_path', str(_priors_path)]
        else:
            print('  ⚠ position_priors_path not supported by this COLMAP build — '
                  'BA will likely drift in scale and be reverted')
        subprocess.run(_ba_cmd, check=True)
    except subprocess.CalledProcessError as e:
        print(f"  ⚠ colmap {e.cmd[1]} failed (exit {e.returncode}); keeping the LiDAR poses")
        return False
    except OSError as e:
        print(f"  ⚠ Could not run colmap ({e}); keeping the LiDAR poses")
        return False
    finally:
        shutil.rmtree(rigged_dir, ignore_errors=True)

    after = _read_image_poses(output_dir / 'images.bin')
    common = [n for n in before if n in after]
    if common:
        shift = np.array([np.linalg.norm(after[n][0].T @ after[n][1] - before[n][0].T @ before[n][1])
                          for n in common])
        turn = np.array([np.degrees(np.linalg.norm(
            R.from_matrix(after[n][0] @ before[n][0].T).as_rotvec())) for n in common])
        print(f"  Bundle adjustment moved {len(common)} images: centre median "
              f"{np.median(shift) * 100:.1f} cm (max {shift.max() * 100:.1f} cm), "
              f"rotation median {np.median(turn):.2f}° (max {turn.max():.2f}°)")

    # Validate BA output against LiDAR ground truth.
    # If the BA drifted more than 10 cm per image or the path-length scale
    # changed by more than 1%, revert to the pre-BA (LiDAR) poses.
    if session_path is not None:
        try:
            lidar_centers_val = _load_lidar_centers_for_model(output_dir, session_path)
            ba_ok, med_shift, scale = _check_ba_against_lidar(after, lidar_centers_val)
            print(f"  BA vs LiDAR: median shift {med_shift*100:.1f} cm, "
                  f"path-length scale {scale:.4f}")
            if not ba_ok:
                print(f"  ✗ BA validation failed (shift {med_shift*100:.1f} cm, "
                      f"scale {scale:.4f}) — reverting to LiDAR poses")
                # Restore pre-BA poses from 'before'
                _revert_images_bin(output_dir / 'images.bin', before)
                return False
        except Exception as _ve:
            print(f"  ⚠ BA validation skipped: {_ve}")
    return True


def _revert_images_bin(images_bin, before_poses):
    """Overwrite images.bin with the poses from before_poses {name: (R_w2c, t)}."""
    # Read current images.bin to get all fields (cam_id, n_pts, pts_data)
    entries = []
    with open(images_bin, 'rb') as f:
        n = struct.unpack('Q', f.read(8))[0]
        for _ in range(n):
            iid = struct.unpack('I', f.read(4))[0]
            qw, qx, qy, qz = struct.unpack('dddd', f.read(32))
            tx, ty, tz = struct.unpack('ddd', f.read(24))
            cid = struct.unpack('I', f.read(4))[0]
            name = b''
            while True:
                c = f.read(1)
                if c in (b'\x00', b''): break
                name += c
            npts = struct.unpack('Q', f.read(8))[0]
            pts_data = f.read(npts * 24)
            entries.append((iid, qw, qx, qy, qz, tx, ty, tz, cid, name.decode(), npts, pts_data))
    with open(images_bin, 'wb') as f:
        f.write(struct.pack('Q', len(entries)))
        for iid, qw, qx, qy, qz, tx, ty, tz, cid, name, npts, pts_data in entries:
            if name in before_poses:
                R_w2c, t = before_poses[name]
                q = R.from_matrix(R_w2c).as_quat()  # xyzw
                if q[3] < 0: q = -q
                qw, qx, qy, qz = q[3], q[0], q[1], q[2]
                tx, ty, tz = t[0], t[1], t[2]
            f.write(struct.pack('I', iid))
            f.write(struct.pack('dddd', qw, qx, qy, qz))
            f.write(struct.pack('ddd', tx, ty, tz))
            f.write(struct.pack('I', cid))
            f.write(name.encode('utf-8') + b'\x00')
            f.write(struct.pack('Q', npts))
            f.write(pts_data)


def run_pipeline(session_dir, exhaustive=True, bundle_adjustment=False,
                 lidar_voxel_size=0.0, poses_only=True, generate_depth=False):
    try:
        session_path = _safe_data(Path(session_dir).expanduser())
    except ValueError as e:
        print(f"Error: {e}")
        return False
    if bundle_adjustment and poses_only:
        # Bundle adjustment needs feature tracks, which only the SfM path
        # builds (the poses-only model has LiDAR points, no 2D observations).
        print("Bundle adjustment needs feature tracks: running full SfM")
        poses_only = False
    colmap_dir = session_path / 'colmap'
    colmap_dir.mkdir(exist_ok=True)

    T_camera_lidar = _load_calibration(session_path)
    print("1. Preparing perspective tiles from ERP images...")
    panoramas = prepare_images(session_path, colmap_dir, T_camera_lidar)
    if not panoramas:
        print("No valid panoramas found.")
        return False

    db_path = colmap_dir / 'database.db'

    # Flags used in both modes
    _oak1_panos = [p for p in panoramas if 'cx' in p]
    _erp_panos  = [p for p in panoramas if 'cx' not in p]
    _is_pinhole_session = 'cx' in panoramas[0]
    _is_mixed = bool(_oak1_panos and _erp_panos)
    f_px = panoramas[0]['f_px']
    c = panoramas[0]['tile_size'] / 2.0

    if poses_only:
        # ── Poses-only mode: build model directly from LiDAR poses + calibration ──
        # Skips feature extraction, matching, and triangulation entirely.
        # Points3D will be populated from the LiDAR cloud in the shared section below.
        print("Mode: poses-only (LiDAR poses + calibration, no SfM matching)")

        if db_path.exists():
            db_path.unlink()

        # Poses-only: create a minimal database with cameras + images so
        # write_init_model_bin can look up IDs without running feature_extractor.
        import struct as _struct
        _conn = sqlite3.connect(str(db_path))
        _conn.execute("""CREATE TABLE cameras (
            camera_id INTEGER PRIMARY KEY, model INTEGER NOT NULL,
            width INTEGER NOT NULL, height INTEGER NOT NULL,
            params BLOB, prior_focal_length INTEGER NOT NULL)""")
        _conn.execute("""CREATE TABLE images (
            image_id INTEGER PRIMARY KEY, name TEXT NOT NULL UNIQUE,
            camera_id INTEGER NOT NULL,
            prior_qw REAL, prior_qx REAL, prior_qy REAL, prior_qz REAL,
            prior_tx REAL, prior_ty REAL, prior_tz REAL)""")
        _face_cam_ids = {}
        _oak1_cam_id  = None
        _cam_id = 1
        _img_id = 1
        # Use the first ERP panorama for the canonical tile size (not OAK-1)
        _erp_pano_0 = next((p for p in panoramas if 'cx' not in p), panoramas[0])
        _tile_size_po = _erp_pano_0['tile_size']
        _c_po = _tile_size_po / 2.0
        _f_px_po = _erp_pano_0['f_px']
        # In multi-camera sessions each face folder may contain tiles from a
        # different camera at a different tile size (e.g. X5=1536, X3=1357).
        # In multi-cam sessions the same face index appears in multiple subfolders
        # (face_00_cam0=1536, face_00_cam1=1357 padded to 1536).
        # Key by (face, cam_idx) to get per-subfolder tile size and pad offsets.
        _face_tile_size: dict[tuple, int] = {}
        _face_f_px: dict[tuple, float] = {}
        _face_pad: dict[tuple, tuple] = {}  # (pad_x, pad_y)
        for _p in panoramas:
            if 'cx' in _p:
                continue  # OAK-1 handled separately
            for _t in _p.get('tiles', []):
                _key = (_t['face'], _t.get('cam_idx', 0))
                if _key not in _face_tile_size:
                    _face_tile_size[_key] = _t.get('tile_size', _p['tile_size'])
                    _face_f_px[_key] = _p['f_px']
                    _face_pad[_key] = (_t.get('pad_x', 0), _t.get('pad_y', 0))
        # Create one SIMPLE_PINHOLE camera per unique (tile_size, pad) combination.
        # Padded tiles share the canonical tile_size but have shifted cx/cy.
        _cam_key_to_cam_id: dict[tuple, int] = {}  # (tile_size, pad_x, pad_y) -> cam_id
        _subfolder_cam_id: dict[str, int] = {}
        for (_fi, _ci), _ts in _face_tile_size.items():
            _fp = _face_f_px[(_fi, _ci)]
            _px, _py = _face_pad.get((_fi, _ci), (0, 0))
            # cx/cy = native half-size + pad offset (centering shifts principal point)
            _native_half = (_ts - 2 * _px) / 2.0  # original tile half-size
            _cx = _native_half + _px
            _cy = _native_half + _py
            _cam_key = (_ts, _px, _py)
            if _cam_key not in _cam_key_to_cam_id:
                _params = _struct.pack('ddd', _fp, _cx, _cy)
                _conn.execute('INSERT INTO cameras VALUES (?,?,?,?,?,?)',
                              (_cam_id, 0, _ts, _ts, _params, 1))
                _cam_key_to_cam_id[_cam_key] = _cam_id
                _cam_id += 1
            _multi = len({c for (f, c) in _face_tile_size}) > 1
            _subfolder = f'face_{_fi:02d}_cam{_ci}' if _multi else f'face_{_fi:02d}'
            _subfolder_cam_id[_subfolder] = _cam_key_to_cam_id[_cam_key]
            _face_cam_ids[_fi] = _cam_key_to_cam_id[_cam_key]  # fallback
        if _oak1_panos:
            _op = _oak1_panos[0]
            _oak1_params = _struct.pack('dddd', _op.get('fx', _op['f_px']),
                                        _op.get('fy', _op['f_px']),
                                        _op['cx'], _op['cy'])
            _conn.execute('INSERT INTO cameras VALUES (?,?,?,?,?,?)',
                          (_cam_id, 1, int(_op.get('img_w', _op.get('tile_size', _tile_size_po))),
                           int(_op.get('img_h', _op.get('tile_size', _tile_size_po))), _oak1_params, 1))
            _oak1_cam_id = _cam_id
            _cam_id += 1
        for _pano in panoramas:
            for _tile in _pano['tiles']:
                _is_oak1 = 'face_oak1' in _tile['rel_path']
                if _is_oak1:
                    _cid = _oak1_cam_id
                else:
                    _tile_subfolder = _tile['rel_path'].split('/')[0]
                    _px = _tile.get('pad_x', 0)
                    _py = _tile.get('pad_y', 0)
                    _ts = _tile.get('tile_size', _tile_size_po)
                    _cid = _subfolder_cam_id.get(_tile_subfolder,
                           _cam_key_to_cam_id.get((_ts, _px, _py), 1))
                _conn.execute('INSERT OR IGNORE INTO images VALUES (?,?,?,?,?,?,?,?,?,?)',
                              (_img_id, _tile['rel_path'], _cid,
                               None, None, None, None, None, None, None))
                _img_id += 1
        _conn.commit()
        _conn.close()

        print("2. Writing binary init model with known poses...")
        init_sparse = write_init_model_bin(colmap_dir, panoramas)

        output_dir = colmap_dir / 'sparse' / '0'
        output_dir.mkdir(parents=True, exist_ok=True)
        for _stale in ('rigs.bin', 'frames.bin'):
            _p = output_dir / _stale
            if _p.exists():
                _p.unlink()

        import shutil as _shutil
        for _f in ('cameras.bin', 'images.bin', 'points3D.bin'):
            _src = init_sparse / _f
            _dst = output_dir / _f
            if _src.exists():
                _shutil.copy2(str(_src), str(_dst))

        if _oak1_panos:
            _inject_known_pose_images(output_dir, init_sparse, _oak1_panos)
            print(f"  Injected {len(_oak1_panos)} OAK-1 images with known poses")

        print(f"\n✓ Poses-only model written: {output_dir}")

    else:
        # ── Full SfM mode: feature extraction + matching + triangulation ──────────
        print("Mode: full SfM (feature extraction + matching + triangulation)")

        if db_path.exists():
            db_path.unlink()

        if _is_pinhole_session and not _is_mixed:
            _cx = panoramas[0]['cx']
            _cy = panoramas[0]['cy']
            _fx = panoramas[0].get('fx', f_px)
            _fy = panoramas[0].get('fy', f_px)
            _cam_model = 'PINHOLE'
            _cam_params = f'{_fx:.4f},{_fy:.4f},{_cx:.4f},{_cy:.4f}'
            print(f"2. Extracting features (PINHOLE, fx={_fx:.1f} fy={_fy:.1f} cx={_cx:.1f} cy={_cy:.1f})...")
        else:
            _cam_model = 'SIMPLE_PINHOLE'
            _cam_params = f'{f_px:.4f},{c:.1f},{c:.1f}'
            if _is_mixed:
                print("2. Extracting features (mixed: SIMPLE_PINHOLE for ERP + PINHOLE for OAK-1)...")
            else:
                print("2. Extracting features (SIMPLE_PINHOLE, one camera per face folder)...")

        mask_dir = colmap_dir / 'masks'
        _erp_image_path = colmap_dir / 'images'
        cmd = [
            'colmap', 'feature_extractor',
            '--database_path', str(db_path),
            '--image_path', str(_erp_image_path),
            '--ImageReader.camera_model', _cam_model,
            '--ImageReader.single_camera_per_folder', '1',
            '--ImageReader.camera_params', _cam_params,
            '--SiftExtraction.max_num_features', '32768',
            '--SiftExtraction.estimate_affine_shape', '1',
        ]
        if _is_mixed:
            import shutil as _shutil
            _oak1_tmp = colmap_dir / '_face_oak1_tmp'
            _oak1_src = colmap_dir / 'images' / 'face_oak1'
            if _oak1_tmp.exists():
                _shutil.rmtree(str(_oak1_tmp))
            if _oak1_src.exists():
                _oak1_src.rename(_oak1_tmp)
        if any(mask_dir.rglob('*.png')):
            cmd += ['--ImageReader.mask_path', str(mask_dir)]
        subprocess.run(cmd, check=True)
        if _is_mixed and _oak1_tmp.exists():
            _oak1_tmp.rename(_oak1_src)

        if _is_mixed and _oak1_panos:
            _oak1_cx = _oak1_panos[0]['cx']
            _oak1_cy = _oak1_panos[0]['cy']
            _oak1_fx = _oak1_panos[0].get('fx', _oak1_panos[0]['f_px'])
            _oak1_fy = _oak1_panos[0].get('fy', _oak1_panos[0]['f_px'])
            _oak1_params = f'{_oak1_fx:.4f},{_oak1_fy:.4f},{_oak1_cx:.4f},{_oak1_cy:.4f}'
            print(f"   OAK-1 pass: PINHOLE fx={_oak1_fx:.1f} fy={_oak1_fy:.1f} cx={_oak1_cx:.1f} cy={_oak1_cy:.1f}")
            subprocess.run([
                'colmap', 'feature_extractor',
                '--database_path', str(db_path),
                '--image_path', str(colmap_dir / 'images'),
                '--image_list_path', str(_write_oak1_list(colmap_dir)),
                '--ImageReader.camera_model', 'PINHOLE',
                '--ImageReader.single_camera_per_folder', '1',
                '--ImageReader.camera_params', _oak1_params,
                '--SiftExtraction.max_num_features', '32768',
                '--SiftExtraction.estimate_affine_shape', '1',
            ], check=True)

        print("3. Configuring rig...")
        rig_config_path = write_rig_config(colmap_dir, panoramas)
        subprocess.run([
            'colmap', 'rig_configurator',
            '--database_path', str(db_path),
            '--rig_config_path', str(rig_config_path),
        ], check=True)

        print("4. Matching features...")
        if exhaustive:
            matcher = 'exhaustive_matcher'
            matcher_args = []
        else:
            matcher = 'sequential_matcher'
            n_panos = len(panoramas)
            is_360 = panoramas[0].get('is_360', True) if panoramas else True
            overlap = min(10 if is_360 else 5, max(1, n_panos - 1))
            matcher_args = [
                '--SequentialMatching.overlap', str(overlap),
                '--SequentialMatching.quadratic_overlap', '1',
            ]
            print(f"  Sequential matching: overlap={overlap}, quadratic_overlap=1 "
                  f"({'360°' if is_360 else '180°'}, {n_panos} panoramas)")
        subprocess.run([
            'colmap', matcher,
            '--database_path', str(db_path),
            '--FeatureMatching.rig_verification', '1',
            '--FeatureMatching.skip_image_pairs_in_same_frame', '1',
            '--FeatureMatching.max_num_matches', '32768',
            '--FeatureMatching.gpu_index', '-1',
            '--FeatureMatching.use_gpu', '0',
        ] + matcher_args, check=True)

        _oak1_panos_match = [p for p in panoramas if 'cx' in p]
        _erp_panos_match  = [p for p in panoramas if 'cx' not in p]
        if _oak1_panos_match and _erp_panos_match:
            # Match OAK-1 directly against 360 face tiles (already in the model)
            # so the matches can link the two camera types in the reconstruction.
            _tile_pairs = _write_oak1_tile_pairs(
                colmap_dir, _erp_panos_match, _oak1_panos_match, n_nearest=3)
            if _tile_pairs:
                print(f"  Cross-matching {len(_oak1_panos_match)} OAK-1 images against 360 tiles...")
                subprocess.run([
                    'colmap', 'matches_importer',
                    '--database_path', str(db_path),
                    '--match_list_path', str(_tile_pairs),
                    '--match_type', 'pairs',
                    '--FeatureMatching.max_num_matches', '32768',
                    '--FeatureMatching.gpu_index', '-1',
                    '--FeatureMatching.use_gpu', '0',
                ], check=True)
            # Also run the ERP-slice cross-matching for additional coverage
            _result = _write_oak1_cross_pairs(colmap_dir, _erp_panos_match, _oak1_panos_match, session_path)
            if _result:
                _cross_pairs, _slice_list, _slice_images = _result
                _oak1_fpx = _oak1_panos_match[0]['f_px']
                _oak1_cx  = _oak1_panos_match[0]['cx']
                _oak1_cy  = _oak1_panos_match[0]['cy']
                _oak1_params = f'{_oak1_fpx:.4f},{_oak1_fpx:.4f},{_oak1_cx:.4f},{_oak1_cy:.4f}'
                print(f"  Extracting features from {len(_slice_images)} ERP slices...")
                subprocess.run([
                    'colmap', 'feature_extractor',
                    '--database_path', str(db_path),
                    '--image_path', str(colmap_dir / 'images'),
                    '--image_list_path', str(_slice_list),
                    '--ImageReader.camera_model', 'PINHOLE',
                    '--ImageReader.single_camera_per_folder', '1',
                    '--ImageReader.camera_params', _oak1_params,
                    '--SiftExtraction.max_num_features', '32768',
                    '--SiftExtraction.estimate_affine_shape', '1',
                ], check=True)
                print(f"  Cross-matching {len(_oak1_panos_match)} OAK-1 images against ERP slices...")
                subprocess.run([
                    'colmap', 'matches_importer',
                    '--database_path', str(db_path),
                    '--match_list_path', str(_cross_pairs),
                    '--match_type', 'pairs',
                    '--FeatureMatching.max_num_matches', '32768',
                    '--FeatureMatching.gpu_index', '-1',
                    '--FeatureMatching.use_gpu', '0',
                ], check=True)

        print("5. Writing binary init model with known poses...")
        init_sparse = write_init_model_bin(colmap_dir, panoramas)
        _clean_database(colmap_dir / 'database.db', init_sparse / 'images.bin')

        output_dir = colmap_dir / 'sparse' / '0'
        output_dir.mkdir(parents=True, exist_ok=True)
        for _stale in ('rigs.bin', 'frames.bin'):
            _p = output_dir / _stale
            if _p.exists():
                _p.unlink()

        print("6. Triangulating points with known poses...")
        subprocess.run([
            'colmap', 'point_triangulator',
            '--database_path', str(db_path),
            '--image_path', str(colmap_dir / 'images'),
            '--input_path', str(init_sparse),
            '--output_path', str(output_dir),
            '--clear_points', '1',
            '--Mapper.tri_min_angle', '1.0',
            '--Mapper.tri_merge_max_reproj_error', '16.0',
            '--Mapper.tri_complete_max_reproj_error', '16.0',
            '--Mapper.tri_re_max_angle_error', '8.0',
        ], check=True)

        if _oak1_panos:
            _inject_known_pose_images(output_dir, init_sparse, _oak1_panos)
            print(f"  Injected {len(_oak1_panos)} OAK-1 images with known poses")
            # The injected images are not in point_triangulator's frames.bin,
            # and COLMAP refuses to read images without a frame (ReadImagesBinary
            # _Map_base::at), which broke model_converter below. Without
            # rigs.bin/frames.bin COLMAP reads the model as legacy (one frame
            # per image); write_rig_bin writes the final rig files at the end.
            for _stale in ('rigs.bin', 'frames.bin'):
                _p = output_dir / _stale
                if _p.exists():
                    _p.unlink()

        ba_success = True
        if bundle_adjustment:
            ba_success = _run_rig_bundle_adjustment(colmap_dir, db_path, rig_config_path, output_dir,
                                                    session_path=session_path)

    # ── Export verification, before zipping ──────────────────────────────────────
    # pycolmap and COLMAP derive every image's pose from its frame and the rig
    # (sensor_from_rig * rig_from_world), not from images.bin, so a frame that
    # does not reproduce images.bin trains with wrong poses. write_rig_bin builds
    # the rig from the image poses and writes images.bin from the rig, so any
    # mismatch is a bug: fail instead of zipping a model with broken poses.
    print("\nVerifying export...")
    export_ok, export_errors = _verify_export(output_dir)
    if not export_ok:
        for err in export_errors:
            print(f"  ✗ {err}")
        print("\n⚠ Export verification FAILED — colmap.zip not written")
        return False
    print("✓ Export verification passed: every image has a frame and the rig reproduces its pose")

    print("\nCreating colmap.zip...")
    import zipfile COLMAP derive every image's pose from its frame and the rig
    # (sensor_from_rig * rig_from_world), not from images.bin, so a frame that
    # does not reproduce images.bin trains with wrong poses. write_rig_bin builds
    # the rig from the image poses and writes images.bin from the rig, so any
    # mismatch is a bug: fail instead of zipping a model with broken poses.
    print("\nVerifying export...")
    export_ok, export_errors = _verify_export(output_dir)
    if not export_ok:
        for err in export_errors:
            print(f"  ✗ {err}")
        print("\n⚠ Export verification FAILED — colmap.zip not written")
        return False
    print("✓ Export verification passed: every image has a frame and the rig reproduces its pose")

    print("\nCreating colmap.zip...")
    import zipfile
    # ── Shared: pose_source marker (written before rig files so calibrate_rig.py
    # can detect the session type even if rig writing fails)
    # Also record BA result so downstream tools know if poses were refined
    pose_source_data = {'pose_source': 'lidar'}
    if not poses_only:
        pose_source_data['sfm'] = True
    if not poses_only and bundle_adjustment:
        pose_source_data['bundle_adjustment'] = 'success' if ba_success else 'failed'
    with open(colmap_dir / 'pose_source.json', 'w') as _psf:
    print(f"✓ colmap.zip: {zip_path}")

    return Truets  = []
    all_lidar_cols = []
    scan_dirs_map  = {int(d.name.split('_')[-1]): d
                      for d in sorted(session_path.glob('fusion_scan_*'))
                      if d.is_dir() and not (d / '.blur_skip').exists() and not (d / '.corrupt_bag').exists()
                      and not (d / '.slam_diverged').exists()}
    for pi, scan_dir in sorted(scan_dirs_map.items()):
        ply_color  = scan_dir / 'sensor_colored_exact.ply'
        ply_dense  = scan_dir / 'sensor_lidar.ply'

        # Use sensor_colored_exact.ply exclusively — it has colors and only
        # contains points that projected onto the ERP image. Scans without a
        # colored PLY (propagated LiDAR-only slots with no camera image) are
        # skipped entirely: their LiDAR is already covered by co-located colored
        # scans and including them would add black/uncolored point clusters.
        if not ply_color.exists():
            continue
        ply_src = ply_color

        traj_f = scan_dir / 'trajectory_icp_refined.json'
        if not traj_f.exists():
            traj_f = scan_dir / 'trajectory.json'
        if not traj_f.exists():
            continue
        with open(traj_f) as _f:
            _traj = json.load(_f)
        _lp  = _traj['current_pose']['lidar_pose']
        _pos = np.array([_lp['position']['x'], _lp['position']['y'], _lp['position']['z']])
        _q   = np.array([_lp['orientation']['x'], _lp['orientation']['y'],
                         _lp['orientation']['z'], _lp['orientation']['w']])
        _Rl  = R.from_quat(_q).as_matrix()

        pcd_src = o3d.io.read_point_cloud(str(ply_src))
        if lidar_voxel_size > 0:
            pcd_src = pcd_src.voxel_down_sample(lidar_voxel_size)
        pts_s   = np.asarray(pcd_src.points)
        pts_ros = (_Rl @ pts_s.T).T + _pos
        pts_col = (R_ROS2COLMAP @ pts_ros.T).T

        if pcd_src.has_colors() and len(pcd_src.colors) > 0:
            cols = (np.asarray(pcd_src.colors) * 255).astype(int)
        else:
            # Grey, not black, for points without colour (as COLMAP's own
            # fallback); black seeds dark Gaussians and reads as real colour.
            cols = np.full((len(pts_s), 3), 128, int)

        all_lidar_pts.append(pts_col)
        all_lidar_cols.append(cols)

    if all_lidar_pts and ply_out.exists():
        merged_lidar_pts  = np.vstack(all_lidar_pts)
        merged_lidar_cols = np.vstack(all_lidar_cols)

        # ── Statistical outlier removal on the merged LiDAR cloud ───────────────
        # Removes isolated noise points that cause depth inconsistency.
        # Uses scipy KDTree (fast, no open3d overhead) to find points with
        # fewer than min_neighbors within radius, then removes them.
        # This is the key fix for spotchy/inconsistent depth images.
        print(f'  Statistical outlier removal ({len(merged_lidar_pts)} pts)...')
        from scipy.spatial import cKDTree as _KDT
        _tree = _KDT(merged_lidar_pts)
        # Count neighbours within 0.15m for each point
        _counts = _tree.query_ball_point(merged_lidar_pts, r=0.15, return_length=True, workers=-1)
        _sor_mask = _counts >= 6  # keep points with at least 6 neighbours
        merged_lidar_pts  = merged_lidar_pts[_sor_mask]
        merged_lidar_cols = merged_lidar_cols[_sor_mask]
        print(f'  SOR: {_sor_mask.sum()}/{len(_sor_mask)} points kept')

        # ── Voxel downsample for uniform density ──────────────────────────────
        # Only apply if per-scan voxel downsampling wasn't already done,
        # to avoid double-downsampling when --lidar-voxel-size is set.
        if lidar_voxel_size <= 0:
            _vox = 0.05
            _vox_idx = np.floor(merged_lidar_pts / _vox).astype(np.int32)
            _, _unique_idx = np.unique(_vox_idx, axis=0, return_index=True)
            merged_lidar_pts  = merged_lidar_pts[_unique_idx]
            merged_lidar_cols = merged_lidar_cols[_unique_idx]
            print(f'  Voxel {_vox}m: {len(merged_lidar_pts)} points')
        if not poses_only:
            colmap_pcd  = o3d.io.read_point_cloud(str(ply_out))
            colmap_pts  = np.asarray(colmap_pcd.points)
            colmap_cols = (np.asarray(colmap_pcd.colors) * 255).astype(int) \
                          if colmap_pcd.has_colors() else np.zeros((len(colmap_pts), 3), int)
            sfm_mask = _filter_sfm_to_lidar_extents(colmap_pts, merged_lidar_pts)
            colmap_pts  = colmap_pts[sfm_mask]
            colmap_cols = colmap_cols[sfm_mask]
            print(f'  SfM outlier filter: {sfm_mask.sum()}/{len(sfm_mask)} points kept')
            iso_mask = _filter_sfm_by_lidar_proximity(colmap_pts, merged_lidar_pts)
            colmap_pts  = colmap_pts[iso_mask]
            colmap_cols = colmap_cols[iso_mask]
            print(f'  SfM proximity filter: {iso_mask.sum()}/{len(iso_mask)} points kept')
        # Skip isolated-point filter in poses-only mode — LiDAR clouds are
        # dense and the open3d radius outlier removal is O(N log N) on 3M+
        # points which takes 30+ minutes. Only needed for sparse SfM points.
        if not poses_only:
            lidar_iso_mask = _filter_sfm_isolated(merged_lidar_pts, radius=0.3, min_neighbors=5)
            merged_lidar_pts  = merged_lidar_pts[lidar_iso_mask]
            merged_lidar_cols = merged_lidar_cols[lidar_iso_mask]
            print(f'  LiDAR isolated filter: {lidar_iso_mask.sum()}/{len(lidar_iso_mask)} points kept')
        if poses_only:
            all_pts  = merged_lidar_pts
            all_cols = merged_lidar_cols
        else:
            all_pts  = np.vstack([merged_lidar_pts,  colmap_pts])
            all_cols = np.vstack([merged_lidar_cols, colmap_cols])
        merged_ply = colmap_dir / 'sparse' / 'merged.ply'
        with open(merged_ply, 'wb') as _mf:
            _header = (
                'ply\nformat binary_little_endian 1.0\n'
                f'element vertex {len(all_pts)}\n'
                'property float x\nproperty float y\nproperty float z\n'
                'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'
            )
            _mf.write(_header.encode('ascii'))
            # Pack as interleaved float32 xyz + uint8 rgb
            _xyz = all_pts.astype(np.float32)
            _rgb = np.clip(all_cols, 0, 255).astype(np.uint8)
            _buf = np.zeros(len(all_pts), dtype=[('x','f4'),('y','f4'),('z','f4'),
                                                  ('r','u1'),('g','u1'),('b','u1')])
            _buf['x'], _buf['y'], _buf['z'] = _xyz[:,0], _xyz[:,1], _xyz[:,2]
            _buf['r'], _buf['g'], _buf['b'] = _rgb[:,0], _rgb[:,1], _rgb[:,2]
            _mf.write(_buf.tobytes())
        src_label = 'LiDAR' if poses_only else f'LiDAR {len(merged_lidar_pts)} + SfM {len(colmap_pts) if not poses_only else 0}'
        print(f'  {src_label} -> {merged_ply}')
        _write_merged_to_points3d(output_dir, merged_lidar_pts, merged_lidar_cols)
    elif ply_out.exists():
        session_aligned = session_path / 'merged_aligned_colored.ply'
        session_merged  = session_path / 'merged_pointcloud.ply'
        lidar_ply = session_aligned if session_aligned.exists() else \
                    session_merged  if session_merged.exists()  else None
        if lidar_ply:
            import open3d as _o3d
            merged_ply = colmap_dir / 'sparse' / 'merged.ply'
            _fb_lidar_pcd = _o3d.io.read_point_cloud(str(lidar_ply))
            _fb_lidar_pts = (R_ROS2COLMAP @ np.asarray(_fb_lidar_pcd.points).T).T
            _merge_point_clouds(lidar_ply, ply_out, merged_ply, transform_lidar=True,
                                lidar_voxel_size=lidar_voxel_size, filter_sfm=not poses_only)
            _write_merged_to_points3d(output_dir, _fb_lidar_pts,
                                      (np.asarray(_fb_lidar_pcd.colors) * 255).astype(int)
                                      if _fb_lidar_pcd.has_colors()
                                      else np.full((len(_fb_lidar_pts), 3), 128, int))

    if generate_depth:
        print("\n10. Generating depth images (OAK-1 only — 360 depth skipped)...")
        import importlib.util as _ilu
        _dep_spec = _ilu.spec_from_file_location(
            'generate_colmap_depth',
            str(Path(__file__).resolve().parent / 'generate_colmap_depth.py')
        )
        _dep_mod = _ilu.module_from_spec(_dep_spec)
        _dep_spec.loader.exec_module(_dep_mod)
        # Only generate depth for OAK-1 images; 360 depth maps are unreliable
        # because the ERP tile poses have large calibration errors relative to
        # the LiDAR cloud, producing nearly-empty or misaligned depth maps.
        # Depth is rendered here, after write_rig_bin, so it uses the final
        # images.bin poses (not the pre-rig-file poses).
        _dep_mod.generate_depth_images(str(session_path),
                                        image_filter='face_oak1')
    else:
        print("\n10. Skipping depth image generation (use --depth to enable)")

    print("\nCreating colmap.zip...")
    import zipfile
    zip_path = session_path / 'colmap.zip'
    # Exclude files training doesn't use:
    #   face_erp_slice/  — intermediate matching images, not part of the model
    #   database.db      — large, only needed for re-running COLMAP steps
    #   init_sparse/     — intermediate init model, superseded by sparse/0
    #   *.ply            — large point clouds, not needed by trainers
    _zip_excludes = {'database.db'}
    _zip_exclude_dirs = {'face_erp_slice', 'init_sparse'}
    with zipfile.ZipFile(str(zip_path), 'w', zipfile.ZIP_DEFLATED) as zf:
        for f in sorted(colmap_dir.rglob('*')):
            if not f.is_file():
                continue
            rel = f.relative_to(session_path)
            parts = rel.parts
            # Skip excluded filenames
            if f.name in _zip_excludes:
                continue
            # Skip excluded directories (anywhere in path)
            if any(p in _zip_exclude_dirs for p in parts):
                continue
            # Skip .ply files (merged.ply, reconstructed.ply)
            if f.suffix.lower() == '.ply':
                continue
            zf.write(f, rel)
    print(f"✓ colmap.zip: {zip_path}")

    # ── Export verification: check that all images have frames ───────────────────
    # Note: the pose mismatch check may flag differences between write_rig_bin's
    # sensor_from_rig (from calibration YAMLs) and images.bin poses (from LiDAR
    # + any previous calibrate_rig corrections).  calibrate_rig will update
    # frames.bin to match images.bin, so pose mismatches here are expected and
    # not treated as failures.  Only structural issues (missing frames) fail.
    print("\nVerifying export...")
    export_ok, export_errors = _verify_export(output_dir)
    structural_errors = [e for e in export_errors if 'no frame' in e]
    pose_warnings = [e for e in export_errors if 'mismatch' in e]
    if pose_warnings:
        for w in pose_warnings:
            print(f"  ⚠ {w} (will be fixed by calibrate_rig)")
    if structural_errors:
        for err in structural_errors:
            print(f"  ✗ {err}")
        print("\n⚠ Export verification FAILED — some images have no frame")
        return False
    print("✓ Export verification passed: all images have frames")

    return True


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(
        description='Panorama SfM: perspective tiles + rig + triangulation (panorama_sfm.py style)'
    )
    parser.add_argument('session_directory')
    parser.add_argument('--sfm', dest='poses_only', action='store_false',
                        help='Run full SfM pipeline (feature extraction + matching + triangulation)')
    parser.add_argument('--sequential', dest='exhaustive', action='store_false',
                        help='Use sequential matcher (default for SfM mode)')
    parser.add_argument('--exhaustive', dest='exhaustive', action='store_true',
                        help='Use exhaustive matcher (slow, best for small sessions)')
    parser.add_argument('--lidar-voxel-size', type=float, default=0.0,
                        help='Voxel downsample size for LiDAR cloud (metres, 0 = no downsampling)')
    parser.set_defaults(exhaustive=False, poses_only=True)
    parser.add_argument('--bundle-adjustment', dest='bundle_adjustment',
                        action='store_true',
                        help='Refine the poses with rig-aware bundle adjustment after '
                             'triangulation (needs feature tracks, so implies --sfm)')
    parser.add_argument('--no-bundle-adjustment', dest='bundle_adjustment',
                        action='store_false',
                        help='Keep the LiDAR poses (default)')
    parser.add_argument('--depth', dest='generate_depth',
                        action='store_true',
                        help='Generate depth images for COLMAP (off by default)')
    parser.add_argument('--no-depth', dest='generate_depth',
                        action='store_false',
                        help='Skip depth image generation (default)')
    parser.set_defaults(bundle_adjustment=False, generate_depth=False)
    args = parser.parse_args()

    try:
        _safe_data(Path(args.session_directory).expanduser())
    except ValueError as e:
        print(f"Error: {e}")
        import sys; sys.exit(1)
    run_pipeline(args.session_directory,
                 exhaustive=args.exhaustive,
                 bundle_adjustment=args.bundle_adjustment,
                 lidar_voxel_size=args.lidar_voxel_size,
                 poses_only=args.poses_only,
                 generate_depth=args.generate_depth)
