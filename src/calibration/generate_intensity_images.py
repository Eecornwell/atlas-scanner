#!/usr/bin/env python3

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Orion. All rights reserved.
#
# Description: Projects sensor-frame PLY point clouds onto a 2D intensity image for use as LiDAR input to the SuperGlue feature matcher during camera-LiDAR calibration.
import numpy as np
import cv2
import os
import sys
import yaml
import json
from pathlib import Path
from scipy.spatial.transform import Rotation

_ALLOWED_OUTPUT = Path(os.path.expanduser("~/atlas_ws/output")).resolve()
_ALLOWED_DATA   = Path(os.path.expanduser("~/atlas_ws/data")).resolve()


def _safe_output(p) -> Path:
    """Resolve p and raise ValueError if it escapes the allowed output root."""
    resolved = Path(p).resolve()
    if not resolved.is_relative_to(_ALLOWED_OUTPUT):
        raise ValueError(
            f"Path '{resolved}' is outside the allowed output root '{_ALLOWED_OUTPUT}'"
        )
    return resolved


def _safe_data(p) -> Path:
    """Resolve p and raise ValueError if it escapes the allowed data root."""
    resolved = Path(p).resolve()
    if not resolved.is_relative_to(_ALLOWED_DATA):
        raise ValueError(
            f"Path '{resolved}' is outside the allowed data root '{_ALLOWED_DATA}'"
        )
    return resolved

CAM_LEFT = (0, 960)      # camera content left strip (cols)
CAM_RIGHT = (2880, 3840) # camera content right strip (cols)

def remap_to_strips(image):
    """Zero out the black middle zone in the camera image."""
    out = image.copy()
    h, w = out.shape[:2]
    mid_start = w // 4
    mid_end = w * 3 // 4
    out[:, mid_start:mid_end] = 0
    return out

def remap_lidar_to_strips(image):
    """Lidar covers full ERP - no transformation needed."""
    return image

def _load_T_cam_lidar():
    """Load T_camera_lidar from the appropriate calibration file."""
    import glob as _g, os as _os, json as _j
    src_root = Path(__file__).parent.parent

    # Priority 0: explicit seed file override (won't be overwritten by calibration)
    _seed_file = _os.environ.get('ATLAS_CALIBRATION_SEED_FILE', '')
    if _seed_file and Path(_seed_file).exists():
        try:
            with open(_seed_file) as f:
                calib = yaml.safe_load(f)
            T = np.eye(4)
            T[:3, :3] = Rotation.from_euler('xyz', [
                calib['roll_offset'], calib['pitch_offset'], calib['yaw_offset']
            ]).as_matrix()
            T[:3, 3] = [calib['x_offset'], calib['y_offset'], calib['z_offset']]
            print(f'  Using seed file: {_seed_file}')
            return T
        except (OSError, yaml.YAMLError, KeyError, TypeError) as e:
            print(f'  Warning: could not load seed file {_seed_file}: {e}')

    # Detect camera_hw from output source JSONs first — this is the most reliable
    # source since it's written by combine_scans from session_config.json
    _source_jsons = sorted(_g.glob(str(Path.home() / 'atlas_ws/output/*_source.json')))
    _detected_hw = ''
    if _source_jsons:
        try:
            _src = _j.loads(Path(_source_jsons[0]).read_text())
            _detected_hw = _src.get('camera_hw', '')
            if not _detected_hw:
                _sess_cfg = Path(_src.get('scan_dir', '')) / '..' / 'session_config.json'
                if _sess_cfg.exists():
                    _detected_hw = _j.loads(_sess_cfg.read_text()).get('camera_hw', '')
        except (OSError, json.JSONDecodeError, KeyError, TypeError):
            pass

    # Priority 1: per-camera-slot from multi_camera.yaml
    # Only use this if the detected hw matches what multi_camera.yaml has for that slot
    _cam_idx = _os.environ.get('ATLAS_CALIBRATION_CAM_INDEX', '')
    if _cam_idx:
        try:
            import yaml as _y
            mc_path = src_root / 'config' / 'multi_camera.yaml'
            if mc_path.exists():
                mc = _y.safe_load(mc_path.read_text()) or {}
                cam_cfg = mc.get('cameras', {}).get(f'cam_{_cam_idx}', {})
                slot_hw = cam_cfg.get('camera_hw', '')
                # Skip if detected hw doesn't match this slot's hw
                if _detected_hw and slot_hw and _detected_hw != slot_hw:
                    pass  # fall through to hw-level calibration
                else:
                    calib_rel = cam_cfg.get('calibration', '')
                    if calib_rel:
                        slot_path = src_root / 'config' / calib_rel
                        
                        # Priority 1a: Check for seed file first (won't be overwritten)
                        # Derive seed path from slot path: calibrations/x3/right/fusion_calibration.yaml
                        # -> calibrations/x3/seeds/right_seed.yaml
                        slot_parts = calib_rel.split('/')
                        if len(slot_parts) >= 3:  # e.g. ['calibrations', 'x3', 'right', 'fusion_calibration.yaml']
                            hw_name = slot_parts[1]  # 'x3'
                            position = slot_parts[2]  # 'right' or 'left' or 'center'
                            seed_path = src_root / 'config' / 'calibrations' / hw_name / 'seeds' / f'{position}_seed.yaml'
                            if seed_path.exists():
                                try:
                                    with open(seed_path) as f:
                                        calib = yaml.safe_load(f)
                                    T = np.eye(4)
                                    T[:3, :3] = Rotation.from_euler('xyz', [
                                        calib['roll_offset'], calib['pitch_offset'], calib['yaw_offset']
                                    ]).as_matrix()
                                    T[:3, 3] = [calib['x_offset'], calib['y_offset'], calib['z_offset']]
                                    print(f'  Using seed file: {seed_path}')
                                    return T
                                except (OSError, yaml.YAMLError, KeyError, TypeError):
                                    pass
                        
                        # Priority 1b: Fall back to slot calibration file
                        if slot_path.exists():
                            with open(slot_path) as f:
                                calib = yaml.safe_load(f)
                            T = np.eye(4)
                            T[:3, :3] = Rotation.from_euler('xyz', [
                                calib['roll_offset'], calib['pitch_offset'], calib['yaw_offset']
                            ]).as_matrix()
                            T[:3, 3] = [calib['x_offset'], calib['y_offset'], calib['z_offset']]
                            return T
        except (OSError, yaml.YAMLError, KeyError, TypeError):
            pass

    # Priority 2: hw-level calibration
    # Only use this if the detected hw matches what multi_camera.yaml has for that slot
    _cam_idx = _os.environ.get('ATLAS_CALIBRATION_CAM_INDEX', '')
    if _cam_idx:
        try:
            import yaml as _y
            mc_path = src_root / 'config' / 'multi_camera.yaml'
            if mc_path.exists():
                mc = _y.safe_load(mc_path.read_text()) or {}
                cam_cfg = mc.get('cameras', {}).get(f'cam_{_cam_idx}', {})
                slot_hw = cam_cfg.get('camera_hw', '')
                # Skip if detected hw doesn't match this slot's hw
                if _detected_hw and slot_hw and _detected_hw != slot_hw:
                    pass  # fall through to hw-level calibration
                else:
                    calib_rel = cam_cfg.get('calibration', '')
                    if calib_rel:
                        slot_path = src_root / 'config' / calib_rel
                        if slot_path.exists():
                            with open(slot_path) as f:
                                calib = yaml.safe_load(f)
                            T = np.eye(4)
                            T[:3, :3] = Rotation.from_euler('xyz', [
                                calib['roll_offset'], calib['pitch_offset'], calib['yaw_offset']
                            ]).as_matrix()
                            T[:3, 3] = [calib['x_offset'], calib['y_offset'], calib['z_offset']]
                            return T
        except (OSError, yaml.YAMLError, KeyError, TypeError):
            pass

    # Priority 2: hw-level calibration
    calib_path = src_root / 'config' / 'fusion_calibration.yaml'
    if _detected_hw:
        _hw_path = src_root / 'config' / 'calibrations' / _detected_hw / 'fusion_calibration.yaml'
        if _hw_path.exists():
            calib_path = _hw_path
            print(f'  Using {_detected_hw} calibration: {_hw_path.name}')
    with open(calib_path) as f:
        calib = yaml.safe_load(f)
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('xyz', [
        calib['roll_offset'], calib['pitch_offset'], calib['yaw_offset']
    ]).as_matrix()
    T[:3, 3] = [calib['x_offset'], calib['y_offset'], calib['z_offset']]
    return T

def _load_trajectory_pose(scan_dir):
    """Return (origin, R_world_lidar) for a scan directory, or None if unavailable."""
    try:
        safe_dir = _safe_data(scan_dir)
    except ValueError:
        return None, None
    traj_file = safe_dir / 'trajectory.json'
    if not traj_file.exists():
        return None, None
    try:
        traj_file = _safe_data(traj_file)
    except ValueError:
        return None, None
    with open(traj_file) as f:
        traj = json.load(f)
    lp = traj.get('current_pose', {}).get('lidar_pose', {})
    pos = lp.get('position', {})
    ori = lp.get('orientation', {})
    origin = np.array([pos.get('x', 0), pos.get('y', 0), pos.get('z', 0)])
    R = Rotation.from_quat([
        ori.get('x', 0), ori.get('y', 0), ori.get('z', 0), ori.get('w', 1)
    ]).as_matrix()
    return origin, R

def generate_intensity_image(ply_file, output_image, point_indices_image, camera_image=None, width=3840, height=1920, scan_dir=None):
    # Auto-detect dimensions from the root PNG (matcher resolution, 640x320).
    # images/ holds the full-res copy; the root PNG is what SuperGlue actually reads.
    if camera_image is not None:
        try:
            probe_path = _safe_output(camera_image)
        except ValueError:
            probe_path = None
        if probe_path is not None:
            cam_probe = cv2.imread(str(probe_path))
            if cam_probe is not None:
                height, width = cam_probe.shape[:2]
    points = []
    intensities = []

    try:
        safe_ply = _safe_output(ply_file)
    except ValueError as e:
        print(f"Rejected PLY path: {e}")
        return False
    with open(safe_ply, 'rb') as f:
        header_lines = []
        while True:
            line = f.readline()
            header_lines.append(line.decode('ascii'))
            if line.strip() == b'end_header':
                break
        header = ''.join(header_lines)
        binary = 'binary_little_endian' in header
        n_verts = int(next(l.split()[-1] for l in header_lines if l.startswith('element vertex')))
        fields = [l.split()[-1].strip() for l in header_lines if l.startswith('property float')]
        has_intensity = 'intensity' in fields
        n_fields = len(fields)
        if binary:
            raw = np.frombuffer(f.read(n_verts * n_fields * 4), dtype=np.float32).reshape(n_verts, n_fields)
            points = raw[:, :3].tolist()
            intensities = raw[:, 3].tolist() if has_intensity and n_fields >= 4 else [0.5] * n_verts
        else:
            for line in f.read().decode('ascii').splitlines():
                parts = line.strip().split()
                if len(parts) >= 3:
                    try:
                        x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                        intensity = float(parts[3]) if has_intensity and len(parts) > 3 else 0.5
                        points.append([x, y, z])
                        intensities.append(intensity)
                    except ValueError:
                        continue

    points = np.array(points)
    intensities = np.array(intensities)

    if len(points) == 0:
        print(f"No points found in {ply_file}")
        return False

    x, y, z = points[:, 0], points[:, 1], points[:, 2]

    # Project lidar points into the camera ERP frame so the intensity image
    # always aligns with the gravity-stabilised camera ERP regardless of scanner yaw.
    #
    # Pipeline:
    #   world_lidar -> sensor_lidar (undo trajectory pose)
    #   sensor_lidar -> camera frame (apply T_camera_lidar)
    #   camera frame -> ERP (lon=arctan2(x,z), lat=arcsin(-y/r))
    #
    # Falls back to the original sensor-frame fixed-yaw projection if no
    # trajectory is available (e.g. standalone PLY without a scan directory).
    try:
        _safe_scan_dir = _safe_data(scan_dir) if scan_dir else None
    except ValueError:
        _safe_scan_dir = None
    use_camframe = _safe_scan_dir.is_dir() if _safe_scan_dir else False
    is_sdk_stitch = bool(_safe_scan_dir and list(_safe_scan_dir.glob('*.insp')))
    # OAK-1: pinhole camera — detected by presence of camera_info.yaml + oak1_*.png
    is_oak1 = bool(_safe_scan_dir and
                   list(_safe_scan_dir.glob('oak1_*.png')) and
                   (_safe_scan_dir / 'camera_info.yaml').exists())
    # Also detect via camera_hw in session_config.json or calib.json
    if not is_oak1 and _safe_scan_dir:
        try:
            _sess_cfg = _safe_scan_dir.parent / 'session_config.json'
            if _sess_cfg.exists():
                import json as _j2
                if _j2.loads(_sess_cfg.read_text()).get('camera_hw', '') == 'oak1':
                    is_oak1 = True
        except (OSError, ValueError, KeyError, TypeError):
            pass
    if not is_oak1:
        try:
            import json as _j3
            _calib_json = Path(os.path.expanduser('~/atlas_ws/output')) / 'calib.json'
            if _calib_json.exists():
                if _j3.loads(_calib_json.read_text()).get('camera', {}).get('camera_model') == 'plumb_bob':
                    is_oak1 = True
        except (OSError, ValueError, KeyError, TypeError):
            pass
    T_cam_lidar = _load_T_cam_lidar()
    # SDK stitch: full ERP, project at full resolution. Manual: halve to match strip content.
    # OAK-1: use the actual camera image size (auto-detected above from camera_image probe).
    out_w, out_h = (width, height) if (is_sdk_stitch or is_oak1) else (width // 2, height // 2)

    if use_camframe:
        # Read world_frame flag from sidecar to decide whether to undo trajectory pose.
        import json as _json
        is_world_frame = False
        if _safe_scan_dir:
            for sf in sorted(_safe_scan_dir.parent.parent.glob('*_source.json')):
                try:
                    sf = _safe_output(sf)
                    with open(sf) as _f:
                        _sd = _json.load(_f)
                    if _sd.get('scan_dir') == scan_dir:
                        is_world_frame = _sd.get('world_frame', False)
                        break
                except (OSError, json.JSONDecodeError, KeyError, AttributeError):
                    pass
        origin, R_world_lidar = _load_trajectory_pose(_safe_scan_dir)

        if is_oak1:
            # OAK-1 pinhole projection — use undistorted intrinsics so the
            # LiDAR projection aligns with the undistorted camera image.
            # camera_info.yaml has distorted intrinsics; the undistorted sidecar
            # YAML has the correct post-undistortion intrinsics.
            import yaml as _yaml
            _undist_yaml = next(_safe_scan_dir.glob('oak1_*_undistorted.yaml'), None)
            if _undist_yaml:
                _ci = _yaml.safe_load(_undist_yaml.read_text())
            else:
                _ci = _yaml.safe_load((_safe_scan_dir / 'camera_info.yaml').read_text())
            _sx = out_w / _ci['width']
            _sy = out_h / _ci['height']
            _fx = _ci['fx'] * _sx
            _fy = _ci['fy'] * _sy
            _cx = _ci['cx'] * _sx
            _cy = _ci['cy'] * _sy
            if origin is not None and R_world_lidar is not None and is_world_frame:
                pts_lidar = (R_world_lidar.T @ (points - origin).T).T
            else:
                pts_lidar = points
            T_cl = _load_T_cam_lidar()
            pts_cam = (T_cl[:3, :3] @ pts_lidar.T).T + T_cl[:3, 3]
            front = pts_cam[:, 2] > 0.1
            pts_f = pts_cam[front]
            norm_c = np.linalg.norm(pts_f, axis=1).clip(1e-6)
            # No distortion — camera image is already undistorted
            xn = pts_f[:, 0] / pts_f[:, 2]
            yn = pts_f[:, 1] / pts_f[:, 2]
            u = (_fx * xn + _cx).astype(int)
            v = (_fy * yn + _cy).astype(int)
            intensities = intensities[front]
            orig_indices = np.where(front)[0]
            norm_c = norm_c
        elif is_sdk_stitch:
            # SDK stitch: project lidar into camera ERP frame using the
            # current seed calibration. This coarsely aligns the intensity
            # image with the camera ERP so SuperGlue can find matches.
            # The compose_initial_guess.py step then accounts for the
            # pre-applied rotation when computing the final T_lidar_camera.
            if origin is not None and R_world_lidar is not None and is_world_frame:
                pts_lidar = (R_world_lidar.T @ (points - origin).T).T
            else:
                pts_lidar = points
            # Apply T_camera_lidar from current calibration
            T_cl = _load_T_cam_lidar()
            R_cl = T_cl[:3, :3]
            pts_cam = (R_cl @ pts_lidar.T).T
            norm_c = np.sqrt((pts_cam**2).sum(axis=1)).clip(1e-6)
            bearing = pts_cam / norm_c[:, None]
            orig_indices = np.arange(len(pts_cam))
            # Equirectangular projection matching equirectangular.hpp:
            #   lat = -asin(bearing[1]), lon = atan2(bearing[0], bearing[2])
            #   u = W*(0.5 + lon/(2*pi)), v = H*(0.5 - lat/pi)
            lat2 = -np.arcsin(np.clip(bearing[:, 1], -1, 1))
            lon2 = np.arctan2(bearing[:, 0], bearing[:, 2])
            u = (out_w * (0.5 + lon2 / (2 * np.pi))).astype(int) % out_w
            v = (out_h * (0.5 - lat2 / np.pi)).astype(int)
            v = np.clip(v, 0, out_h - 1)
        else:
            if origin is not None and R_world_lidar is not None and is_world_frame:
                # world_lidar.ply: undo full pose (rotation + translation) back to sensor frame
                pts_lidar = (R_world_lidar.T @ (points - origin).T).T
            else:
                pts_lidar = points
            pts_h   = np.hstack([pts_lidar, np.ones((len(pts_lidar), 1))])
            pts_cam = (T_cam_lidar @ pts_h.T).T[:, :3]
            norm_c = np.sqrt((pts_cam**2).sum(axis=1)).clip(1e-6)
            Xc = pts_cam[:, 0] / norm_c
            Yc = pts_cam[:, 1] / norm_c
            Zc = pts_cam[:, 2] / norm_c
            # Manual dual fisheye: content only in back hemisphere (Zc < 0)
            back = Zc < 0
            Xb =  Xc[back]
            Yb = -Yc[back]
            Zb =  Zc[back]
            intensities  = intensities[back]
            orig_indices = np.where(back)[0]
            norm_c       = norm_c[back]
            lon = np.arctan2(Xb, Zb)
            lat = np.arcsin(np.clip(Yb, -1, 1))
            u = (out_w * (0.5 + lon / (2 * np.pi))).astype(int) % out_w
            v = (out_h * (0.5 - lat / np.pi)).astype(int)
    else:
        # Fallback: sensor frame with fixed 90-deg yaw pre-rotation
        r = np.pi / 2
        x, y = x*np.cos(r) - y*np.sin(r), x*np.sin(r) + y*np.cos(r)
        norm = np.sqrt(x**2 + y**2 + z**2).clip(1e-6)
        lat = np.arcsin(np.clip(y / norm, -1, 1))
        lon = np.arctan2(z, -x)
        u = ((out_w * (0.5 + lon / (2 * np.pi))).astype(int) + out_w // 4) % out_w
        v = (out_h * (0.5 - lat / np.pi)).astype(int)

    valid = (u >= 0) & (u < out_w) & (v >= 0) & (v < out_h)
    if use_camframe or is_oak1:
        ranges = norm_c[valid]
        point_indices = orig_indices[valid]
    else:
        ranges = norm[valid]
        point_indices = np.where(valid)[0]
    u, v = u[valid], v[valid]
    intensities = intensities[valid]

    range_image = np.zeros((out_h, out_w), dtype=np.float32)
    indices_image = np.full((out_h, out_w), -1, dtype=np.int32)

    if len(intensities) == 0:
        print(f"No valid points after projection for {ply_file}")
        return False

    if intensities.max() > 1.0:
        intensities = intensities / 255.0

    valid2 = (u >= 0) & (u < out_w) & (v >= 0) & (v < out_h)
    u2, v2 = u[valid2], v[valid2]
    ranges2 = ranges[valid2]
    intensities2 = intensities[valid2]
    point_indices2 = point_indices[valid2]

    rmin, rmax = ranges2.min(), ranges2.max()
    range_norm = np.clip((1.0 - (ranges2 - rmin) / max(rmax - rmin, 1e-6)) * 255, 0, 255).astype(np.uint8)
    int_vals = np.clip(intensities2 * 255, 0, 255).astype(np.uint8)
    if int_vals.max() > int_vals.min():
        lo, hi = np.percentile(int_vals, 5), np.percentile(int_vals, 95)
        int_vals = np.clip((int_vals.astype(np.float32) - lo) / max(hi - lo, 1e-6) * 200, 0, 255).astype(np.uint8)
    # OAK-1: use intensity-only rendering. Range is anti-correlated with camera
    # brightness (close objects are bright in range but may be dark in camera),
    # so blending range in destroys the structural similarity SuperGlue needs.
    # OAK-1: blend range + intensity, same as ERP cameras.
    blended_vals = (0.5 * range_norm + 0.5 * int_vals).astype(np.uint8)

    blended = np.zeros((out_h, out_w), dtype=np.uint8)
    blended[v2, u2] = blended_vals
    range_image[v2, u2] = ranges2
    indices_image[v2, u2] = point_indices2

    # Dual ERP (2560 wide) has content across the full image.
    # For both sensor-frame and camera-frame paths the lidar projects into the
    # outer strips (|lon|>90deg); zero the middle zone to match the camera ERP.
    is_dual = (width == 2560)
    suppress_middle = False if is_oak1 else (not is_dual or is_sdk_stitch)
    mid_start, mid_end = out_w // 4, out_w * 3 // 4
    BOUNDARY_MARGIN = 12
    # Expand the suppressed zone by the boundary margin before inpainting
    # so inpainted content never reaches the final boundary edge
    mid_start_inpaint = max(0, mid_start - BOUNDARY_MARGIN)
    mid_end_inpaint   = min(out_w, mid_end + BOUNDARY_MARGIN)
    if suppress_middle:
        blended[:, mid_start_inpaint:mid_end_inpaint] = 0

    # 1. Dilate sparse points to connect adjacent scan lines
    # For OAK-1: use same dilation + inpainting as ERP cameras.
    # NID (used by calibrate) needs a dense smooth image to find a gradient.
    # SuperGlue is not used for OAK-1 so false-match concerns don't apply.
    # Scale dilation kernel to achieve ~33% coverage before inpainting.
    _n_pts = max(1, int(np.count_nonzero(blended)))
    _target_coverage = 0.33
    _r = np.sqrt(_target_coverage * out_w * out_h / (np.pi * _n_pts))
    _k = max(3, int(round(_r * 2)) | 1)
    if is_oak1:
        pt_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_k, _k))
    else:
        _k_erp = max(5, int(round(_r * 2.5)) | 1)
        pt_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_k_erp, _k_erp))
    blended_thick = cv2.dilate(blended, pt_kernel)
    if suppress_middle:
        blended_thick[:, mid_start_inpaint:mid_end_inpaint] = 0

    # 2. Inpaint holes — fills gaps between LiDAR scan lines to create
    # a dense image that NID can find a gradient in.
    oak1_fov_mask = None
    hole_mask = (blended_thick == 0).astype(np.uint8)
    if suppress_middle:
        hole_mask[:, mid_start_inpaint:mid_end_inpaint] = 0
    filled = cv2.inpaint(blended_thick, hole_mask, inpaintRadius=12, flags=cv2.INPAINT_TELEA)
    if suppress_middle:
        filled[:, mid_start_inpaint:mid_end_inpaint] = 0

    # 3. Erode slightly to pull back over-dilated edges (skip for OAK-1 — dots are already small)
    if not is_oak1:
        _k_erode = max(3, (_k_erp - 2) | 1)
        filled = cv2.erode(filled, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_k_erode, _k_erode)))
    if suppress_middle:
        filled[:, mid_start_inpaint:mid_end_inpaint] = 0

    # 4. Mild blur to smooth inpainting transitions
    filled = cv2.GaussianBlur(filled, (5, 5), 1.0)
    if suppress_middle:
        filled[:, mid_start_inpaint:mid_end_inpaint] = 0

    # 5. CLAHE for contrast enhancement
    clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
    intensity_image = clahe.apply(filled)
    if suppress_middle:
        intensity_image[:, mid_start_inpaint:mid_end_inpaint] = 0
        indices_image[:, mid_start_inpaint:mid_end_inpaint] = -1

    # OAK-1: zero everything outside the actual projected region after CLAHE.
    # CLAHE amplifies near-zero noise in empty regions to non-zero values.
    # Use a dilated version of the original sparse projection as the valid mask.
    if is_oak1 and oak1_fov_mask is not None:
        intensity_image[oak1_fov_mask == 0] = 0
        indices_image[oak1_fov_mask == 0] = -1
    # For OAK-1 with no fov_mask: keep the full inpainted image.
    # NID needs the full dense image to find a gradient.

    # Build a coverage mask from the actual projected points so that inpainted
    # regions outside the lidar FOV are zeroed. Currently unused (None).
    coverage_mask = None
    feather = None

    if coverage_mask is not None:
        intensity_image = (intensity_image.astype(np.float32) * feather).clip(0, 255).astype(np.uint8)
        indices_image[coverage_mask == 0] = -1

    # Process camera image first to determine valid row range for blind-spot filtering
    cam_valid_row_limit = out_h  # default: all rows valid
    if camera_image is not None:
        src_erp = None
        if _safe_scan_dir:
            scan_path = _safe_scan_dir
            candidates = sorted(scan_path.glob('equirect_*_masked.png')) or \
                         [f for f in sorted(scan_path.glob('equirect_*.jpg')) if '_masked' not in f.name]
            # OAK-1 fallback: prefer undistorted image since LiDAR is
            # projected using undistorted intrinsics — using the raw
            # distorted image causes pixel misalignment and zero SuperGlue matches.
            if not candidates:
                candidates = sorted(scan_path.glob('oak1_*_undistorted.png'))
            if not candidates:
                candidates = [f for f in sorted(scan_path.glob('oak1_*.png'))
                              if '_undistorted' not in f.name]
            if candidates:
                src_erp = str(candidates[0])
        cam_src = src_erp or camera_image
        cam = cv2.imread(cam_src, cv2.IMREAD_UNCHANGED)
        if cam is not None:
            cam_out = cam if (is_dual or is_oak1) else remap_to_strips(cam)
            cam_gray = cv2.cvtColor(cam_out, cv2.COLOR_BGR2GRAY) if cam_out.ndim == 3 else cam_out
            # OAK-1: apply the undistorted validity mask to exclude black corners
            # left by undistortion. These corners have no valid image data and
            # create false keypoints at their sharp edges.
            if is_oak1 and _safe_scan_dir:
                _undist_mask_path = next(
                    (_safe_scan_dir.glob('oak1_*_undistorted_mask.png')), None)
                if _undist_mask_path:
                    _undist_mask = cv2.imread(str(_undist_mask_path), cv2.IMREAD_GRAYSCALE)
                    if _undist_mask is not None:
                        _undist_mask = cv2.resize(_undist_mask,
                            (cam_gray.shape[1], cam_gray.shape[0]),
                            interpolation=cv2.INTER_NEAREST)
                        # Erode slightly to avoid keypoints on the mask boundary
                        _erode_px = max(4, cam_gray.shape[1] // 200)
                        _erode_k = cv2.getStructuringElement(
                            cv2.MORPH_ELLIPSE, (_erode_px*2+1, _erode_px*2+1))
                        _undist_mask = cv2.erode(_undist_mask, _erode_k)
                        cam_gray = cv2.bitwise_and(cam_gray, cam_gray, mask=_undist_mask)
            # Per-camera calibration mask override via environment variable
            # Applied regardless of is_dual when explicitly set for calibration
            _env_mask = os.environ.get('ATLAS_CALIBRATION_MASK', '')
            if _env_mask and os.path.isfile(_env_mask):
                _calib_lidar_mask = cv2.imread(_env_mask, cv2.IMREAD_GRAYSCALE)
                if _calib_lidar_mask is not None:
                    _calib_lidar_mask = cv2.resize(_calib_lidar_mask, (cam_gray.shape[1], cam_gray.shape[0]), interpolation=cv2.INTER_NEAREST)
                    # Erode mask boundary to suppress false keypoints at mask edges.
                    # Hard mask edges create strong gradients that SuperPoint detects
                    # as high-confidence keypoints — these are false features.
                    # Eroding by ~1% of image width removes a border zone wide enough
                    # to clear the edge artifacts from both camera and LiDAR images.
                    _erode_px = max(8, cam_gray.shape[1] // 100)
                    _erode_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_erode_px * 2 + 1, _erode_px * 2 + 1))
                    _calib_lidar_mask = cv2.erode(_calib_lidar_mask, _erode_k)
                    cam_gray = cv2.bitwise_and(cam_gray, cam_gray, mask=_calib_lidar_mask)
            elif not is_dual and not is_oak1:  # OAK-1 has no scanner body in view
                mask_path_src = 'onex2/lidar_mask_dual.png' if (is_sdk_stitch or width > 2560) else 'onex2/lidar_mask_single.png'
                mask_path = Path(__file__).parent.parent / 'config' / 'masks' / mask_path_src
                lidar_mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
                if lidar_mask is not None:
                    lidar_mask = cv2.resize(lidar_mask, (cam_gray.shape[1], cam_gray.shape[0]), interpolation=cv2.INTER_NEAREST)
                    cam_gray = cv2.bitwise_and(cam_gray, cam_gray, mask=lidar_mask)
            cam_gray = cv2.resize(cam_gray, (out_w, out_h), interpolation=cv2.INTER_AREA)
            # Zero middle zone for non-dual Insta360 (front lens has no lidar overlap).
            # OAK-1 is a perspective camera — no middle zone to suppress.
            if not is_dual and not is_oak1:
                mid_s_lr = out_w // 4
                mid_e_lr = out_w * 3 // 4
                cam_gray[:, max(0, mid_s_lr - BOUNDARY_MARGIN):min(out_w, mid_e_lr + BOUNDARY_MARGIN)] = 0
            # Find last valid row then zero from (limit - margin) downward
            cam_valid_rows = (cam_gray > 5).any(axis=1)
            if not cam_valid_rows.all():
                cam_valid_row_limit = int(np.argmin(cam_valid_rows))
            cam_gray[max(0, cam_valid_row_limit - BOUNDARY_MARGIN):, :] = 0
            if feather is not None:
                cam_gray = (cam_gray.astype(np.float32) * feather).clip(0, 255).astype(np.uint8)
            # Do NOT mask the camera image to the LiDAR projection region.
            # Masking creates holes with sharp edges that generate false keypoints
            # and destroys the continuous texture SuperGlue needs for matching.
            # Write processed camera gray to a sidecar for diagnostics only.
            # For OAK-1: also overwrite the root PNG with clean grayscale so
            # SuperGlue sees two grayscale images (it only works on grayscale).
            # Use the full-resolution undistorted grayscale with undistortion
            # mask applied — no other masking or resizing.
            try:
                cam_gray_path = str(_safe_output(
                    Path(camera_image).with_name(
                        Path(camera_image).stem + '_camera_gray.png')))
            except ValueError:
                cam_gray_path = None
            if cam_gray_path:
                cv2.imwrite(cam_gray_path, cam_gray)
            # Overwrite root PNG with masked grayscale so SuperGlue uses the masked image
            try:
                cv2.imwrite(str(_safe_output(camera_image)), cam_gray)
            except ValueError:
                pass

    # Zero lidar rows outside camera coverage (with same margin)
    intensity_image[max(0, cam_valid_row_limit - BOUNDARY_MARGIN):, :] = 0
    indices_image[max(0, cam_valid_row_limit - BOUNDARY_MARGIN):, :] = -1

    # Apply per-camera calibration mask to lidar intensity image as well.
    # This ensures SuperGlue only finds matches in the region where both
    # the camera and lidar have valid data for this specific camera position.
    _env_mask = os.environ.get('ATLAS_CALIBRATION_MASK', '')
    if _env_mask and os.path.isfile(_env_mask):
        _calib_mask = cv2.imread(_env_mask, cv2.IMREAD_GRAYSCALE)
        if _calib_mask is not None:
            _calib_mask = cv2.resize(_calib_mask, (out_w, out_h), interpolation=cv2.INTER_NEAREST)
            # Same erosion as applied to camera image — keeps boundary zones consistent
            _erode_px = max(8, out_w // 100)
            _erode_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_erode_px * 2 + 1, _erode_px * 2 + 1))
            _calib_mask = cv2.erode(_calib_mask, _erode_k)
            intensity_image[_calib_mask < 128] = 0
            indices_image[_calib_mask < 128] = -1

    # For OAK-1: apply CLAHE then edge enhancement to both LiDAR and camera
    # images. NID works on mutual information between image structures —
    # enhancing edges in both images maximizes the structural signal that
    # shifts predictably when the calibration changes.
    if is_oak1 and intensity_image.max() > 0:
        _clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
        intensity_image = _clahe.apply(intensity_image)
        if oak1_fov_mask is not None:
            intensity_image[oak1_fov_mask == 0] = 0
            indices_image[oak1_fov_mask == 0] = -1
        # Edge enhancement: unsharp mask boosts structural edges
        # so NID gradient is dominated by geometry, not absolute brightness
        _blur = cv2.GaussianBlur(intensity_image, (0, 0), 2.0)
        intensity_image = cv2.addWeighted(intensity_image, 1.5, _blur, -0.5, 0)
        # Also enhance the camera image the same way so both images
        # emphasize the same structural features for NID
        if camera_image is not None and os.path.exists(camera_image):
            _cam_enhanced = cv2.imread(camera_image, cv2.IMREAD_GRAYSCALE)
            if _cam_enhanced is not None:
                _cam_blur = cv2.GaussianBlur(_cam_enhanced, (0, 0), 2.0)
                _cam_enhanced = cv2.addWeighted(_cam_enhanced, 1.5, _cam_blur, -0.5, 0)
                try:
                    cv2.imwrite(str(_safe_output(camera_image)), _cam_enhanced)
                except ValueError:
                    pass
    cv2.imwrite(str(_safe_output(output_image)), intensity_image)

    # The indices image pixel (u,v) must map to the same 3D point as intensity pixel (u,v).
    indices_rgba = np.frombuffer(indices_image.astype(np.int32).tobytes(), dtype=np.uint8).reshape((out_h, out_w, 4))
    cv2.imwrite(str(_safe_output(point_indices_image)), indices_rgba)

    print(f"✓ Generated {output_image}")
    print(f"✓ Generated {point_indices_image}")
    return True

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: python3 generate_intensity_images.py <output_directory>")
        sys.exit(1)

    try:
        output_dir = _safe_output(sys.argv[1])
    except ValueError as e:
        print(f"Error: {e}")
        sys.exit(1)

    ply_files = sorted(output_dir.glob("*.ply"))
    if not ply_files:
        print(f"No PLY files found in {output_dir}")
        sys.exit(1)

    print(f"\nGenerating intensity images for {len(ply_files)} PLY files...")
    _mask_env = os.environ.get('ATLAS_CALIBRATION_MASK', '')
    if _mask_env:
        print(f"  Calibration mask: {os.path.basename(_mask_env)}")
    else:
        print(f"  No calibration mask set")

    for ply_file in ply_files:
        base_name = ply_file.stem
        output_image = str(_safe_output(output_dir / f"{base_name}_lidar_intensities.png"))
        point_indices_image = str(_safe_output(output_dir / f"{base_name}_lidar_indices.png"))
        # Read source scan_dir from sidecar written by combine_scans_for_calibration.py
        import json as _json
        sidecar = _safe_output(output_dir / f"{base_name}_source.json")
        src_scan_dir = None
        if sidecar.exists():
            with open(sidecar) as sf:
                src_scan_dir = _json.load(sf).get('scan_dir')
        generate_intensity_image(str(_safe_output(ply_file)), output_image, point_indices_image,
                                 str(_safe_output(output_dir / f"{base_name}.png")), scan_dir=src_scan_dir)

    print(f"\n✓ Generated {len(ply_files)} intensity images (remapped to matching strips)")
    print("Now you can run SuperGlue:")
    print(f"  cd ~/atlas_ws/install/direct_visual_lidar_calibration/lib/direct_visual_lidar_calibration")
    print(f"  python3 ./find_matches_superglue.py {output_dir} --superglue indoor")
    print(f"Then fix keypoint coordinates:")
    print(f"  python3 ~/atlas_ws/src/atlas-scanner/src/calibration/fix_matches.py {output_dir}")
