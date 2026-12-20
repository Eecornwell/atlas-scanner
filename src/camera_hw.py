#!/usr/bin/env python3

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Orion. All rights reserved.
#
# Description: Shared helper to load camera hardware profile (ERP resolution,
# mask filenames, calibration path) for a given session or camera_hw name.

import json
import yaml
from pathlib import Path

_SRC = Path(__file__).resolve().parent  # atlas-scanner/src/
_MODEL_DIR = _SRC / 'config' / 'camera_models'
_CALIB_DIR = _SRC / 'config' / 'calibrations'
_MASK_DIR = _SRC / 'config' / 'masks'

_DEFAULTS = {
    'onex2': {
        'erp_width':         5760,
        'erp_height':        2880,
        'lidar_mask_dual':   'onex2/lidar_mask_dual_sdk.png',
        'display_name':      'Insta360 One X2',
    },
    'x3': {
        'erp_width':         5760,
        'erp_height':        2880,
        'lidar_mask_dual':   'x3/lidar_mask_dual_x3_cam_left.png',
        'display_name':      'Insta360 X3',
    },
    'x5': {
        'erp_width':         7680,
        'erp_height':        3840,
        'lidar_mask_dual':   'x5/lidar_mask_dual_x5.png',
        'display_name':      'Insta360 X5',
    },
    'oak1': {
        'image_width':       4032,
        'image_height':      3040,
        'display_name':      'Luxonis OAK-1',
        'perspective':       True,   # pinhole camera — no ERP stitching
    },
}


def load_camera_profile(camera_hw: str) -> dict:
    """Return merged profile dict for camera_hw."""
    defaults = dict(_DEFAULTS.get(camera_hw, _DEFAULTS['onex2']))
    hw_yaml  = _MODEL_DIR / f'{camera_hw}.yaml'
    if hw_yaml.exists():
        try:
            overrides = yaml.safe_load(hw_yaml.read_text()) or {}
            defaults.update({k: v for k, v in overrides.items() if v is not None})
        except (OSError, yaml.YAMLError, KeyError, TypeError):
            pass
    defaults['camera_hw'] = camera_hw
    return defaults


def camera_hw_for_session(session_dir) -> str:
    """Read camera_hw from session_config.json, falling back to 'onex2'."""
    cfg = Path(session_dir) / 'session_config.json'
    if cfg.exists():
        try:
            return json.loads(cfg.read_text()).get('camera_hw', 'onex2')
        except (OSError, json.JSONDecodeError, KeyError, TypeError):
            pass
    return 'onex2'


def is_blur_skipped(scan_dir) -> bool:
    """Return True if this scan should be excluded from processing.
    Covers blur-filtered scans, corrupt rosbags, and SLAM-diverged poses."""
    p = Path(scan_dir)
    return (p / '.blur_skip').exists() or (p / '.corrupt_bag').exists() or (p / '.slam_diverged').exists()


def iter_scan_dirs(session_path) -> list:
    """Return sorted fusion_scan_* dirs that have not been blur-filtered, corrupt-bagged, or SLAM-diverged."""
    return sorted(
        d for d in Path(session_path).iterdir()
        if d.is_dir() and d.name.startswith('fusion_scan_')
        and not (d / '.blur_skip').exists()
        and not (d / '.corrupt_bag').exists()
        and not (d / '.slam_diverged').exists()
    )


def mask_path(profile: dict, camera_mode: str, sdk_stitch: bool = True) -> Path:
    """Return the absolute lidar dual mask path for the given camera profile.
    Returns None if the profile has no mask (e.g. oak1 pinhole camera).
    """
    if 'lidar_mask_dual' not in profile:
        return None
    name = profile.get('lidar_mask_dual', 'onex2/lidar_mask_dual_sdk.png')
    p = _MASK_DIR / name
    if p.exists():
        return p
    return _SRC / name  # legacy fallback


def calibration_path(camera_hw: str, cam_index: int = None) -> Path:
    """Return the calibration YAML for a camera.

    Resolution order:
    1. Per-camera slot path from multi_camera.yaml matched by BOTH cam_index
       AND camera_hw — prevents a single-camera session (cam_index=0) from
       picking up cam_0's slot when the connected camera is actually cam_1 or cam_2.
    2. Legacy per-hw/cam_N path: calibrations/<hw>/cam_<N>/fusion_calibration.yaml
    3. Per-hw path: calibrations/<hw>/fusion_calibration.yaml
    4. Active shared calibration: config/fusion_calibration.yaml
    """
    if cam_index is not None:
        mc_path = _SRC / 'config' / 'multi_camera.yaml'
        if mc_path.exists():
            try:
                mc = yaml.safe_load(mc_path.read_text()) or {}
                cameras = mc.get('cameras', {})

                # Priority 1a: exact match on both index AND hw
                cam_cfg = cameras.get(f'cam_{cam_index}', {})
                if cam_cfg.get('camera_hw', '') == camera_hw:
                    calib_rel = cam_cfg.get('calibration', '')
                    if calib_rel:
                        slot_path = (_SRC / 'config' / calib_rel).resolve()
                        if slot_path.is_relative_to(_SRC / 'config') and slot_path.exists():
                            return slot_path

                # Priority 1b: index matches but hw differs — find the slot
                # whose hw matches (handles single-camera sessions where the
                # SDK assigns index 0 regardless of physical slot position).
                for slot_key, slot_cfg in cameras.items():
                    if slot_cfg.get('camera_hw', '') == camera_hw:
                        calib_rel = slot_cfg.get('calibration', '')
                        if calib_rel:
                            slot_path = (_SRC / 'config' / calib_rel).resolve()
                            if slot_path.is_relative_to(_SRC / 'config') and slot_path.exists():
                                return slot_path
            except (OSError, yaml.YAMLError, KeyError, TypeError):
                pass
        # Priority 2: legacy per-hw/cam_N path
        p = _CALIB_DIR / camera_hw / f'cam_{cam_index}' / 'fusion_calibration.yaml'
        if p.exists():
            return p
    # Priority 3: per-hw path
    p = _CALIB_DIR / camera_hw / 'fusion_calibration.yaml'
    if p.exists():
        return p
    # Priority 4: active shared calibration
    return _SRC / 'config' / 'fusion_calibration.yaml'


def load_calibration_transform(camera_hw: str, cam_index: int = None):
    """Load T_camera_lidar as a 4x4 numpy array from the calibration YAML.

    Always applies manual_*_adjustment on top of *_offset so that tweaks
    made in tune_calibration.py are reflected everywhere — coloring,
    COLMAP export, depth generation, and trajectory recording.

    Returns (T_camera_lidar, calib_dict) where T_camera_lidar is (4,4) float64.
    """
    import numpy as np
    from scipy.spatial.transform import Rotation

    calib_path = calibration_path(camera_hw, cam_index)
    calib = yaml.safe_load(calib_path.read_text())

    roll  = calib['roll_offset']  + calib.get('manual_roll_adjustment',  0.0)
    pitch = calib['pitch_offset'] + calib.get('manual_pitch_adjustment', 0.0)
    yaw   = calib['yaw_offset']   + calib.get('manual_yaw_adjustment',   0.0)

    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('xyz', [roll, pitch, yaw]).as_matrix()
    T[:3, 3]  = [calib['x_offset'], calib['y_offset'], calib['z_offset']]
    return T, calib


def _to_plain(obj):
    """Recursively convert numpy scalars to plain Python types so yaml.dump
    produces safe YAML that yaml.safe_load can read back without errors."""
    if isinstance(obj, dict):
        return {k: _to_plain(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_to_plain(v) for v in obj]
    if hasattr(obj, 'item'):  # numpy scalar
        return obj.item()
    return obj


def safe_yaml_dump(data, **kwargs) -> str:
    """yaml.dump that converts numpy scalars to plain Python types first."""
    return yaml.dump(_to_plain(data), **kwargs)


def cam_index_for_scan(scan_dir) -> int:
    """Read .cam_index from a scan directory.

    New format (written by main_multi.cpp): "<sdk_index> <serial>"
    Old format: "<sdk_index>"

    When a serial is present, resolve the multi_camera.yaml slot by serial
    so the correct calibration is used regardless of USB enumeration order.
    Returns the slot index (0/1/2) that matches the serial, or the raw
    sdk_index as fallback.
    """
    ci_path = Path(scan_dir) / '.cam_index'
    if not ci_path.exists():
        return 0
    try:
        parts = ci_path.read_text().strip().split()
        sdk_index = int(parts[0])
        if len(parts) < 2:
            return sdk_index  # old format — no serial
        serial = parts[1]
        # Look up which multi_camera.yaml slot has this serial
        mc_path = _SRC / 'config' / 'multi_camera.yaml'
        if mc_path.exists():
            try:
                mc = yaml.safe_load(mc_path.read_text()) or {}
                for slot_key, cam_cfg in mc.get('cameras', {}).items():
                    if cam_cfg.get('serial', '') == serial:
                        return int(slot_key.split('_')[1])
            except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError):
                pass
        return sdk_index
    except (ValueError, OSError):
        return 0


def calibration_key_for_scan(scan_dir, session_path) -> tuple:
    """Return (camera_hw, cam_index) of the calibration a scan is posed with,
    i.e. calibration_path(camera_hw, cam_index).

    In a single-camera session (every scan has the same .cam_index, or none)
    the camera is the session's (session_config.json camera_hw). In a
    multi-camera session it is the camera of the multi_camera.yaml slot that
    the scan's .cam_index resolves to (by serial when it has one). The COLMAP
    export, calibrate_rig.py and the GUI calibration tab all use this rule.
    """
    hw = camera_hw_for_session(session_path)
    cam_idx = cam_index_for_scan(scan_dir)
    indices = set()
    for sd in Path(scan_dir).parent.glob('fusion_scan_*'):
        try:
            parts = (sd / '.cam_index').read_text().strip().split()
            if parts:
                indices.add(int(parts[0]))
        except (OSError, ValueError):
            continue
    if len(indices) > 1:
        try:
            mc = yaml.safe_load((_SRC / 'config' / 'multi_camera.yaml').read_text()) or {}
            slot_hw = mc.get('cameras', {}).get(f'cam_{cam_idx}', {}).get('camera_hw', '')
            if slot_hw:
                hw = slot_hw
        except (OSError, yaml.YAMLError, AttributeError, TypeError):
            pass
    return hw, cam_idx
