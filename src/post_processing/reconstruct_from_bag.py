#!/usr/bin/env python3

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Orion. All rights reserved.
#
# Description: Reconstructs a full scan session from a recorded rosbag by grouping LiDAR frames into time-windowed scans and matching each to the closest camera frame and odometry pose.
"""
Reconstruct scan sessions from a rosbag using ROS header timestamps.

Instead of interval-based live capture, this reads the bag after recording
and groups LiDAR frames into scans, then finds the temporally closest
fisheye image and odometry pose for each scan using header stamps.

Usage:
  python3 reconstruct_from_bag.py <session_dir> [--interval 3.0] [--lidar-window 2.0]
"""

import sys
import os
import json
import struct
import sqlite3
import argparse
import subprocess
import numpy as np
from pathlib import Path
from datetime import datetime
from scipy.spatial.transform import Rotation, Slerp

_ALLOWED_DATA = Path(os.path.expanduser("~/atlas_ws/data")).resolve()


def _safe_data(p) -> Path:
    resolved = Path(p).resolve()
    if not resolved.is_relative_to(_ALLOWED_DATA):
        raise ValueError(f"Path '{resolved}' is outside allowed root '{_ALLOWED_DATA}'")
    return resolved


import cv2

try:
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError:
    print("✗ rclpy not available — source your ROS workspace first")
    sys.exit(1)


# ---------------------------------------------------------------------------
# Bag reading helpers
# ---------------------------------------------------------------------------

def open_db3(bag_dir):
    bag_path = _safe_data(bag_dir)
    db3_files = sorted(bag_path.glob("*.db3"))
    if db3_files:
        return sqlite3.connect(str(_safe_data(db3_files[0])))
    zstd = sorted(bag_path.glob("*.db3.zstd"))
    if not zstd:
        raise FileNotFoundError(f"No .db3 file in {bag_dir}")
    safe_zstd = _safe_data(zstd[0])
    # Derive output path using Path operations to avoid string-replace path traversal
    out = safe_zstd.with_suffix('')  # removes .zstd, leaving .db3
    _safe_data(out)  # validate the derived path is still within allowed root
    print(f"  Decompressing {zstd[0].name}...")
    result = subprocess.run(["zstd", "-d", str(safe_zstd), "-o", str(out), "-f"],
                            capture_output=True)
    if result.returncode != 0 or not out.exists():
        raise RuntimeError(
            f"Bag is truncated/corrupt and cannot be recovered: {zstd[0].name}\n"
            f"The recording was likely interrupted during compression.\n"
            f"Future sessions use uncompressed recording to prevent this.")
    return sqlite3.connect(str(out))


def topic_map(con):
    return {r[0]: (r[1], r[2]) for r in con.execute("SELECT id, name, type FROM topics")}


def read_topic(con, topics, name_fragment):
    """Return list of (ros_stamp_sec, data_bytes) sorted by stamp, matched by name fragment."""
    tid = next((tid for tid, (n, _) in topics.items() if n == name_fragment), None)
    if tid is None:
        tid = next((tid for tid, (n, _) in topics.items() if name_fragment in n), None)
    if tid is None:
        return None, None
    msg_type_str = topics[tid][1]
    MsgType = get_message(msg_type_str)
    rows = con.execute(
        "SELECT data, timestamp FROM messages WHERE topic_id=? ORDER BY timestamp",
        (tid,),
    ).fetchall()
    msgs = []
    for data, bag_ts_ns in rows:
        msg = deserialize_message(bytes(data), MsgType)
        # Prefer header stamp when available.
        # For std_msgs/Float64 shutter_time messages use msg.data which contains
        # the host clock time of the count-increment detection — much closer to
        # the actual shutter time than bag_ts_ns (which adds publisher polling delay).
        if hasattr(msg, "header"):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        elif hasattr(msg, "data") and isinstance(msg.data, float) and msg.data > 1e9:
            stamp = msg.data
        else:
            stamp = bag_ts_ns / 1e9
        msgs.append((stamp, msg))
    msgs.sort(key=lambda x: x[0])
    return msgs, MsgType


# ---------------------------------------------------------------------------
# Point cloud helpers
# ---------------------------------------------------------------------------

def unpack_lidar(msg):
    points = []
    intensity_offset = next((f.offset for f in msg.fields if f.name == "intensity"), None)
    for i in range(0, len(msg.data), msg.point_step):
        if i + 12 > len(msg.data):
            break
        x, y, z = (struct.unpack("<f", msg.data[i + o: i + o + 4])[0] for o in (0, 4, 8))
        if not (abs(x) < 200 and abs(y) < 200 and abs(z) < 100):
            continue
        intensity = 0.5
        if intensity_offset and i + intensity_offset + 4 <= len(msg.data):
            try:
                intensity = max(0.0, min(1.0,
                    struct.unpack("<f", msg.data[i + intensity_offset: i + intensity_offset + 4])[0] / 255.0))
            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                pass
        points.append([x, y, z, intensity])
    return points


def save_ply(path, points, has_intensity=True):
    import numpy as _np
    pts = _np.array(points, dtype=_np.float32)
    n = len(pts)
    fields = 'property float x\nproperty float y\nproperty float z\n'
    if has_intensity:
        fields += 'property float intensity\n'
    header = f'ply\nformat binary_little_endian 1.0\nelement vertex {n}\n{fields}end_header\n'
    with open(path, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(pts.tobytes())


# ---------------------------------------------------------------------------
# Closest-message lookup
# ---------------------------------------------------------------------------

def closest(msgs, target_stamp):
    """Return the message whose stamp is closest to target_stamp."""
    return min(msgs, key=lambda x: abs(x[0] - target_stamp))


# ---------------------------------------------------------------------------
# Pose helpers
# ---------------------------------------------------------------------------

def pose_to_matrix(odom_msg):
    pos = odom_msg.pose.pose.position
    ori = odom_msg.pose.pose.orientation
    q = np.array([ori.x, ori.y, ori.z, ori.w])
    q /= np.linalg.norm(q)
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(q).as_matrix()
    T[:3, 3] = [pos.x, pos.y, pos.z]
    return T


def interp_pose(all_odom, target_stamp):
    """Return (t_interp, q_interp) interpolated at target_stamp."""
    times = np.array([ts for ts, _ in all_odom])
    idx = np.searchsorted(times, target_stamp)

    if idx == 0 or idx >= len(all_odom):
        _, odom_msg = all_odom[max(0, idx - 1)]
        pos = odom_msg.pose.pose.position
        ori = odom_msg.pose.pose.orientation
        q = np.array([ori.x, ori.y, ori.z, ori.w])
        q /= np.linalg.norm(q)
        return np.array([pos.x, pos.y, pos.z]), q

    ts0, om0 = all_odom[idx - 1]
    ts1, om1 = all_odom[idx]
    alpha = (target_stamp - ts0) / (ts1 - ts0) if ts1 != ts0 else 0.0

    p0, p1 = om0.pose.pose.position, om1.pose.pose.position
    t_interp = np.array([p0.x, p0.y, p0.z]) + alpha * (
        np.array([p1.x, p1.y, p1.z]) - np.array([p0.x, p0.y, p0.z]))

    o0, o1 = om0.pose.pose.orientation, om1.pose.pose.orientation
    q0 = np.array([o0.x, o0.y, o0.z, o0.w]); q0 /= np.linalg.norm(q0)
    q1 = np.array([o1.x, o1.y, o1.z, o1.w]); q1 /= np.linalg.norm(q1)
    q_interp = Slerp([0.0, 1.0], Rotation.from_quat([q0, q1]))(alpha).as_quat()
    return t_interp, q_interp


def imu_motion_score(imu_msgs):
    """Function t -> mean angular rate |w| (rad/s) of the Livox IMU over the
    0.5 s around t (Livox clock), or None without samples there. This is the
    trajectory.json scan_info.motion_score that filter_blurry_scans.py
    --max-motion compares; it was never filled in, so that filter did nothing."""
    if not imu_msgs:
        return lambda t, window=0.5: None
    ts = np.array([t for t, _ in imu_msgs], dtype=np.float64)
    w = np.array([(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
                  for _, m in imu_msgs], dtype=np.float64)
    rates = np.sqrt((w ** 2).sum(axis=1))
    order = np.argsort(ts, kind='stable')
    ts, rates = ts[order], rates[order]

    def score(t, window=0.5):
        i0 = np.searchsorted(ts, t - window / 2.0, side='left')
        i1 = np.searchsorted(ts, t + window / 2.0, side='right')
        return float(rates[i0:i1].mean()) if i1 > i0 else None
    return score


def record_motion_score(scan_dir, score):
    """Set scan_info.motion_score in an existing trajectory.json (the live
    recorder's has none). Returns True if written."""
    if score is None:
        return False
    traj_path = Path(scan_dir) / "trajectory.json"
    tmp_path = traj_path.with_name("trajectory.json.tmp")
    try:
        data = json.loads(traj_path.read_text())
        data.setdefault("scan_info", {})["motion_score"] = float(score)
        tmp_path.write_text(json.dumps(data, indent=2))
        os.replace(tmp_path, traj_path)
        return True
    except (OSError, ValueError, AttributeError) as e:
        print(f"  ⚠ Could not record motion score in {traj_path}: {e}")
        return False


def write_trajectory_json(scan_dir, scan_name, capture_stamp, all_odom, motion_score=None):
    """Interpolate odometry at capture_stamp and write trajectory.json."""
    t_interp, q_interp = interp_pose(all_odom, capture_stamp)

    lidar_pose = {
        "position": {"x": float(t_interp[0]), "y": float(t_interp[1]), "z": float(t_interp[2])},
        "orientation": {"x": float(q_interp[0]), "y": float(q_interp[1]),
                        "z": float(q_interp[2]), "w": float(q_interp[3])},
    }

    start_ts = all_odom[0][0]
    full_traj = []
    for ts, om in all_odom:
        op = om.pose.pose.position
        oo = om.pose.pose.orientation
        full_traj.append({
            "timestamp": ts,
            "relative_time": ts - start_ts,
            "position": {"x": op.x, "y": op.y, "z": op.z},
            "orientation": {"x": oo.x, "y": oo.y, "z": oo.z, "w": oo.w},
            "lidar_pose": {
                "position": {"x": op.x, "y": op.y, "z": op.z},
                "orientation": {"x": oo.x, "y": oo.y, "z": oo.z, "w": oo.w},
            },
        })

    data = {
        "scan_info": {
            "name": scan_name,
            "timestamp": datetime.now().isoformat(),
            "capture_time": capture_stamp,
            "scan_request_time": capture_stamp,
            "scan_pose_time": capture_stamp,
            "motion_score": float(motion_score) if motion_score is not None else None,
        },
        "current_pose": {
            "timestamp": capture_stamp,
            "relative_time": capture_stamp - start_ts,
            "lidar_pose": lidar_pose,
            "position": lidar_pose["position"],
            "orientation": lidar_pose["orientation"],
        },
        "full_trajectory": full_traj,
    }

    with open(os.path.join(scan_dir, "trajectory.json"), "w") as f:
        json.dump(data, f, indent=2)


# ---------------------------------------------------------------------------
# Fisheye decode — handles JPEG and H.264 CompressedImage
# ---------------------------------------------------------------------------

def _find_keyframes(image_msgs_raw):
    """Return sorted list of message indices that contain an IDR (keyframe) NAL unit."""
    keyframes = []
    for i, (_, msg) in enumerate(image_msgs_raw):
        raw = bytes(msg.data)
        j = 0
        while j < len(raw) - 4:
            if raw[j:j+4] == b'\x00\x00\x00\x01':
                if j + 4 < len(raw) and (raw[j+4] & 0x1f) == 5:  # IDR
                    keyframes.append(i)
                    break
                j += 4
            else:
                j += 1
    return keyframes


def _h264_frame_size(image_msgs_raw):
    """Decode a single frame to determine pixel dimensions."""
    raw = b''.join(bytes(m.data) for _, m in image_msgs_raw[:30])
    proc = subprocess.Popen(
        ['ffmpeg', '-f', 'h264', '-i', 'pipe:0', '-frames:v', '1',
         '-f', 'rawvideo', '-pix_fmt', 'bgr24', 'pipe:1'],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE
    )
    out, err = proc.communicate(input=raw)
    import re
    m = re.search(rb'(\d{3,4})x(\d{3,4})', err)
    if m:
        return int(m.group(2)), int(m.group(1))  # h, w
    return 1280, 2560


def decode_h264_frame(image_msgs_raw, target_idx, h, w, keyframes):
    """Decode a single H.264 frame by index, starting from the preceding keyframe."""
    kf = max((k for k in keyframes if k <= target_idx), default=0)
    raw = b''.join(bytes(m.data) for _, m in image_msgs_raw[kf: target_idx + 1])
    skip = target_idx - kf
    frame_bytes = h * w * 3
    proc = subprocess.Popen(
        ['ffmpeg', '-f', 'h264', '-i', 'pipe:0',
         '-vf', f'select=gte(n\\,{skip})', '-frames:v', '1',
         '-f', 'rawvideo', '-pix_fmt', 'bgr24', 'pipe:1'],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
    )
    out, _ = proc.communicate(input=raw)
    if len(out) < frame_bytes:
        return None
    return np.frombuffer(out[:frame_bytes], dtype=np.uint8).reshape(h, w, 3)


def closest_image_index(image_msgs_raw, target_stamp):
    """Return (index, stamp, msg) of the closest frame by stamp."""
    idx = min(range(len(image_msgs_raw)), key=lambda i: abs(image_msgs_raw[i][0] - target_stamp))
    return idx, image_msgs_raw[idx][0], image_msgs_raw[idx][1]


def decode_jpeg_frame(msg):
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def extract_back_fisheye(dual_img):
    back = dual_img[:, : dual_img.shape[1] // 2]
    return cv2.rotate(back, cv2.ROTATE_90_CLOCKWISE)


# ---------------------------------------------------------------------------
# Stationary mode: one bag per scan already in fusion_scan_* dirs
# ---------------------------------------------------------------------------

def _reconstruct_stationary(session_path, per_scan_bags, camera_mode, lidar_window=0.3):
    """Re-process per-scan bags that were recorded in stationary mode.
    Bags are processed in parallel (one subprocess per bag) then results
    are aggregated. Each bag is independent — different scan_dirs, no shared
    state except the session_path for PLY propagation which runs after all
    bags finish.
    """
    import concurrent.futures as _cf
    import os as _os

    script = str(Path(__file__).resolve())
    # Cap parallelism to avoid OOM when sessions have many bags.
    # Each worker decompresses a rosbag (~200-400MB) and runs reconstruction,
    # so uncapped parallelism on large sessions (25+ bags) can exhaust RAM.
    # Use at most 4 workers, or fewer if the CPU count is low.
    n_workers = min(len(per_scan_bags), 4, _os.cpu_count() or 4)

    def _run_one(bag_dir):
        try:
            _safe_data(bag_dir)
        except ValueError as e:
            print(f"  Skipping unsafe bag path: {e}")
            return False
        cmd = [
            sys.executable, script,
            str(session_path),
            "--single-bag", str(bag_dir),
            "--lidar-window", str(lidar_window),
            "--camera-mode", camera_mode,
        ]
        result = subprocess.run(cmd, capture_output=False)
        return result.returncode == 0

    print(f"Processing {len(per_scan_bags)} bags in parallel ({n_workers} workers)...")
    with _cf.ThreadPoolExecutor(max_workers=n_workers) as pool:
        results = list(pool.map(_run_one, per_scan_bags))

    scan_count = sum(1 for ok in results if ok)
    print(f"\n\u2713 Processed {scan_count} scans")

    # Colorization — stitch .insp files and run exact-match coloring
    pp = Path(__file__).resolve().parent
    sdk_stitch_bin = Path(__file__).resolve().parents[1] / 'capture' / 'sdk' / 'build' / 'insta360_stitch'
    _sess_cfg = session_path / 'session_config.json'
    _camera_hw = 'x5'
    try:
        import json as _j2
        _camera_hw = _j2.loads(_sess_cfg.read_text()).get('camera_hw', 'x5') if _sess_cfg.exists() else 'x5'
    except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
        pass

    if camera_mode == 'dual_fisheye':
        subprocess.run(
            [sys.executable, str(pp / 'regenerate_masked_images.py'), str(session_path),
             '--camera-mode', camera_mode, '--sdk-stitch', '--camera-hw', _camera_hw],
            check=False,
        )
        subprocess.run(
            [sys.executable, str(pp / 'post_process_coloring.py'), str(session_path), '--use-exact'],
            check=False,
        )
    else:
        # single_fisheye: stitch each .insp to ERP then run exact-match coloring
        if sdk_stitch_bin.exists():
            print('\nStitching .insp files to ERP...')
            import concurrent.futures as _cf2
            import os as _os2
            _stitch_env = os.environ.copy()

            def _stitch_one(scan_dir):
                insp = next(scan_dir.glob('*.insp'), None)
                if insp is None:
                    return
                erp = scan_dir / 'equirect_dual_fisheye.jpg'
                if erp.exists():
                    return
                # Load per-slot ERP dimensions
                try:
                    import yaml as _y, pathlib as _pl
                    _src = _pl.Path(__file__).resolve().parents[1]
                    _mc = _y.safe_load((_src / 'config' / 'multi_camera.yaml').read_text())
                    _ci_file = scan_dir / '.cam_index'
                    _ci = int(_ci_file.read_text().strip().split()[0]) if _ci_file.exists() else 0
                    _slot = _mc.get('cameras', {}).get(f'cam_{_ci}', {})
                    _hw = _slot.get('camera_hw', _camera_hw)
                    _hw_yaml = _src / 'config' / 'camera_models' / f'{_hw}.yaml'
                    _hw_cfg = _y.safe_load(_hw_yaml.read_text()) if _hw_yaml.exists() else {}
                    _erp_w = str(_hw_cfg.get('erp_width', 11520))
                    _erp_h = str(_hw_cfg.get('erp_height', 5760))
                except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                    _erp_w, _erp_h = '11520', '5760'
                _env = _stitch_env.copy()
                _env['INSTA360_ERP_WIDTH'] = _erp_w
                _env['INSTA360_ERP_HEIGHT'] = _erp_h
                _denoise = ['--denoise'] if _camera_hw == 'x3' else []
                subprocess.run(
                    [str(sdk_stitch_bin), str(insp), str(erp), '--single'] + _denoise,
                    env=_env, capture_output=True,
                )

            scan_dirs_with_insp = [sd for sd in sorted(session_path.glob('fusion_scan_*'))
                                   if sd.is_dir() and next(sd.glob('*.insp'), None)]
            if scan_dirs_with_insp:
                n_w = min(len(scan_dirs_with_insp), 4, _os2.cpu_count() or 4)
                with _cf2.ThreadPoolExecutor(max_workers=n_w) as pool:
                    list(pool.map(_stitch_one, scan_dirs_with_insp))
                print(f'  Stitched {len(scan_dirs_with_insp)} scans')

        # Generate masked images and run exact-match coloring
        subprocess.run(
            [sys.executable, str(pp / 'regenerate_masked_images.py'), str(session_path),
             '--camera-mode', camera_mode, '--sdk-stitch', '--camera-hw', _camera_hw],
            check=False,
        )
        subprocess.run(
            [sys.executable, str(pp / 'post_process_coloring.py'), str(session_path), '--use-exact'],
            check=False,
        )
    return scan_count


def _reconstruct_one_bag(session_path, bag_dir, camera_mode, lidar_window=0.3):
    """Process a single bag dir — called by _reconstruct_stationary workers."""
    pp = Path(__file__).resolve().parent
    session_path = Path(session_path)
    bag_dir = Path(bag_dir)
    scan_dir = bag_dir.parent
    scan_name = scan_dir.name
    print(f"\nProcessing {scan_name} from {bag_dir.name}...")

    try:
        con = open_db3(bag_dir)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as e:
        print(f"  ✗ Could not open bag: {e}")
        # Mark this scan and all co-located scans as corrupt so they are
        # excluded from merge, COLMAP, and ICP — the live-capture PLY left
        # behind is a wide-window uncompensated accumulation and will cause
        # misalignment if included.
        (scan_dir / '.corrupt_bag').write_text(str(e))
        print(f"  ✗ Marked {scan_dir.name} as corrupt (live-capture PLY is unusable)")
        # Propagate to co-located camera scans
        centre_host_corrupt = None
        for _ct_f in sorted(scan_dir.glob('*.insp.capture_time')):
            try:
                centre_host_corrupt = float(_ct_f.read_text().strip().split()[0])
                break
            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                pass
        if centre_host_corrupt is not None:
            for _other in sorted(session_path.glob('fusion_scan_*')):
                if _other == scan_dir or not _other.is_dir():
                    continue
                for _ct_f in sorted(_other.glob('*.insp.capture_time')):
                    try:
                        _other_ct = float(_ct_f.read_text().strip().split()[0])
                        if abs(_other_ct - centre_host_corrupt) <= 12.0:
                            (_other / '.corrupt_bag').write_text('co-located with corrupt bag')
                            print(f"  ✗ Marked {_other.name} as corrupt (co-located)")
                        break
                    except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                        pass
        return False

    topics = topic_map(con)
    print("  Topics:", ", ".join(n for _, (n, _) in topics.items()))

    lidar_msgs, _ = read_topic(con, topics, "/livox/lidar")
    image_msgs_raw, _ = read_topic(con, topics, "fisheye")
    odom_msgs, _ = read_topic(con, topics, "/rko_lio/odometry")
    # Per-scan bags record /livox/imu too (atlas_fusion_capture.sh).
    imu_msgs, _ = read_topic(con, topics, "/livox/imu")
    motion_score_of = imu_motion_score(imu_msgs)

    # Estimate host→Livox clock offset from this bag so the capture_time
    # sidecar (host clock) can be converted to Livox hardware time.
    # When livox_time_sync (or PTP) has synced the clocks, the measured
    # difference is just delivery latency and should NOT be applied.
    _host_to_livox_offset = 0.0
    try:
        _lid_tid = next((tid for tid, (n, _) in topics.items() if n == '/livox/lidar'), None)
        if _lid_tid:
            _rows = con.execute(
                'SELECT data, timestamp FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 100',
                (_lid_tid,)
            ).fetchall()
            _LidarType = get_message(topics[_lid_tid][1])
            _diffs = []
            for _data, _bag_ns in _rows:
                _msg = deserialize_message(bytes(_data), _LidarType)
                _hdr_t = _msg.header.stamp.sec + _msg.header.stamp.nanosec * 1e-9
                _diffs.append(_bag_ns / 1e9 - _hdr_t)
            if _diffs:
                _measured = float(np.median(_diffs))
                _delivery_latency = float(np.percentile(_diffs, 5))
                _clock_offset = _measured - _delivery_latency
                if abs(_clock_offset) < 0.005:
                    print(f"  Host\u2192Livox offset: {_measured*1000:+.1f}ms measured "
                          f"({_delivery_latency*1000:.1f}ms delivery, clocks aligned, not applied)")
                else:
                    _host_to_livox_offset = _clock_offset
                    print(f"  Host\u2192Livox offset: {_clock_offset*1000:+.1f}ms "
                          f"(measured={_measured*1000:+.1f}ms, delivery={_delivery_latency*1000:.1f}ms)")
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as _e:
        print(f"  ⚠ Could not estimate host→Livox offset: {_e}")

    con.close()

    if not lidar_msgs:
        print(f"  ✗ No LiDAR messages, skipping")
        return False

    # --- Scan centre: prefer .insp.capture_time sidecar over mid-bag ---
    # The capture_time sidecar contains the TakePhoto() return time in host
    # clock — the most accurate timestamp of the actual shutter moment.
    # Convert to Livox hardware clock for correct LiDAR window alignment.
    centre_host = None
    for _ct_f in sorted(scan_dir.glob("*.insp.capture_time")):
        try:
            centre_host = float(_ct_f.read_text().strip().split()[0])
            break
        except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
            pass

    # OAK-1: fall back to capture_0.shutter_event (written by oak1_capture.py)
    if centre_host is None:
        _se = scan_dir / 'capture_0.shutter_event'
        if _se.exists():
            try:
                centre_host = float(_se.read_text().strip().split()[0])
            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                pass

    if centre_host is not None:
        # .capture_time format (written by main_multi.cpp after timing fix):
        #   parts[0] = t_shutter_est = (t_before + t_after) / 2  (midpoint estimate)
        #   parts[1] = t_after  (TakePhoto() return, post-SD-write)
        #   parts[2] = cam_idx
        #   parts[3] = original_latency  (t_after - t_before, for diagnostics)
        # Use parts[0] directly as the shutter time estimate.
        centre = centre_host - _host_to_livox_offset
        print(f"  Scan centre: capture_time sidecar "
              f"({centre_host:.3f}s host, offset {_host_to_livox_offset*1000:+.1f}ms applied)")
    else:
        centre = lidar_msgs[len(lidar_msgs) // 2][0]  # fallback: mid-bag
        print(f"  Scan centre: mid-bag fallback (no .capture_time sidecar found)")

    ts_str = datetime.fromtimestamp(centre).strftime("%Y%m%d_%H%M%S")

    # --- LiDAR: accumulate frames within ±lidar_window/2 of shutter time
    # with per-frame motion compensation, same as continuous mode.
    # Always recompute — discard any PLY from buffered_camera_capture.py
    # which collected frames from a post-shutter window (wrong centre).
    half = lidar_window / 2.0
    window_lidar = [(ts, msg) for ts, msg in lidar_msgs if abs(ts - centre) <= half]
    if not window_lidar:
        # Fallback: use all frames if window is empty (e.g. bag covers shutter poorly)
        print(f"  ⚠ No LiDAR frames within ±{half:.2f}s of shutter — using all bag frames")
        window_lidar = lidar_msgs

    all_points = []
    world_points = []
    T_capture_inv = None
    if odom_msgs:
        try:
            t_cap, q_cap = interp_pose(odom_msgs, centre)
            R_cap = Rotation.from_quat(q_cap).as_matrix()
            T_cap = np.eye(4)
            T_cap[:3, :3] = R_cap
            T_cap[:3, 3] = t_cap
            T_capture_inv = np.linalg.inv(T_cap)
        except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
            pass

    seen = set()
    for frame_ts, msg in window_lidar:
        mid = id(msg)
        if mid in seen:
            return False
        seen.add(mid)
        pts = unpack_lidar(msg)
        if T_capture_inv is not None and odom_msgs:
            t_f, q_f = interp_pose(odom_msgs, frame_ts)
            R_f = Rotation.from_quat(q_f).as_matrix()
            T_f = np.eye(4)
            T_f[:3, :3] = R_f
            T_f[:3, 3] = t_f
            T_rel = T_capture_inv @ T_f
            for p in pts:
                p3 = T_rel[:3, :3] @ np.array(p[:3]) + T_rel[:3, 3]
                all_points.append(p3.tolist() + [p[3]])
                world_points.append((R_f @ np.array(p[:3]) + t_f).tolist() + [p[3]])
        else:
            all_points.extend(pts)

    if not all_points:
        print(f"  ✗ Zero valid points, skipping")
        return False

    # Always overwrite PLYs — buffered_camera_capture.py built them from
    # a post-shutter window; these are centred on the actual shutter time.
    sensor_ply = scan_dir / "sensor_lidar.ply"
    save_ply(str(sensor_ply), all_points)
    print(f"  Saved sensor_lidar.ply ({len(all_points)} pts, "
          f"{len(window_lidar)} frames in \u00b1{half:.2f}s window)")

    if world_points:
        world_ply = scan_dir / "world_lidar.ply"
        save_ply(str(world_ply), world_points)
        print(f"  Saved world_lidar.ply")

    # Propagate the motion-compensated PLY to all co-located camera scan dirs.
    # In multi-camera stationary mode, N cameras at the same physical position
    # produce N scan dirs (e.g. 001/002/003) sharing the same capture_time but
    # only the primary dir (cam_0) has a rosbag. The secondary dirs keep the
    # raw uncompensated copy from buffered_camera_capture.py (wrong point count,
    # no motion compensation) unless we overwrite them here.
    import shutil as _shutil
    for _other in sorted(session_path.glob("fusion_scan_*")):
        if _other == scan_dir or not _other.is_dir():
            continue
        _other_ct = None
        for _ct_f in sorted(_other.glob("*.insp.capture_time")):
            try:
                _other_ct = float(_ct_f.read_text().strip().split()[0])
                break
            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                pass
        if _other_ct is None or abs(_other_ct - centre_host) > 12.0:
            continue
        _shutil.copy2(str(sensor_ply), str(_other / "sensor_lidar.ply"))
        if world_points:
            _shutil.copy2(str(scan_dir / "world_lidar.ply"),
                          str(_other / "world_lidar.ply"))
        print(f"  Propagated sensor_lidar.ply -> {_other.name} (co-located)")

    # --- Camera: decode middle frame ---
    if image_msgs_raw:
        is_h264 = 'h264' in getattr(image_msgs_raw[0][1], 'format', '').lower()
        img_out = scan_dir / f"fisheye_{ts_str}.jpg"
        if not any(scan_dir.glob("fisheye_*.jpg")):
            if is_h264:
                img_h, img_w = _h264_frame_size(image_msgs_raw)
                keyframes = _find_keyframes(image_msgs_raw)
                mid_idx = len(image_msgs_raw) // 2
                bgr = decode_h264_frame(image_msgs_raw, mid_idx, img_h, img_w, keyframes)
            else:
                mid_idx = len(image_msgs_raw) // 2
                bgr = decode_jpeg_frame(image_msgs_raw[mid_idx][1])
            if bgr is not None:
                out_img = bgr if camera_mode == "dual_fisheye" else extract_back_fisheye(bgr)
                cv2.imwrite(str(img_out), out_img, [cv2.IMWRITE_JPEG_QUALITY, 100])
                print(f"  Saved {img_out.name}")
        else:
            print(f"  fisheye image already exists, skipping")

    # --- Odometry: write trajectory.json centred on shutter time ---
    _mscore = motion_score_of(centre)
    if odom_msgs and not (scan_dir / "trajectory.json").exists():
        write_trajectory_json(str(scan_dir), scan_name, centre, odom_msgs,
                              motion_score=_mscore)
        print(f"  Saved trajectory.json (centred on shutter time)")
    elif (scan_dir / "trajectory.json").exists() and record_motion_score(scan_dir, _mscore):
        print(f"  Motion score {_mscore:.3f} rad/s recorded in trajectory.json")
    if _mscore is None:
        print(f"  ⚠ No IMU samples near the shutter time — no motion score")

    # Co-located camera scans (same stop, no bag of their own, as above): the
    # motion at each one's own shutter time, if this bag covers it.
    if centre_host is not None:
        for _other in sorted(session_path.glob("fusion_scan_*")):
            if (_other == scan_dir or not _other.is_dir()
                    or any(_other.glob("rosbag_*"))
                    or not (_other / "trajectory.json").exists()):
                continue
            _ct_f = next(iter(sorted(_other.glob("*.insp.capture_time"))), None)
            if _ct_f is None:
                continue
            try:
                _other_ct = float(_ct_f.read_text().strip().split()[0])
            except (OSError, ValueError, IndexError):
                continue
            if abs(_other_ct - centre_host) <= 12.0:
                record_motion_score(
                    _other, motion_score_of(_other_ct - _host_to_livox_offset))

    return True



# ---------------------------------------------------------------------------
# Main reconstruction
# ---------------------------------------------------------------------------

def reconstruct(session_dir, interval=3.0, lidar_window=2.0, camera_mode="single_fisheye", max_gyro=0.3, trim_ends=2, sdk_stitch=False):
    try:
        session_path = _safe_data(session_dir)
    except ValueError as e:
        print(f"Error: {e}")
        sys.exit(1)

    # Continuous mode: single bag at session root
    bag_dirs = sorted(session_path.glob("rosbag_*"))

    # Stationary mode: per-scan bags inside fusion_scan_*/rosbag_*
    if not bag_dirs:
        per_scan_bags = sorted(
            p for p in session_path.glob("fusion_scan_*/rosbag_*")
            if not p.name.endswith('.log') and p.is_dir()
        )
        if per_scan_bags:
            return _reconstruct_stationary(session_path, per_scan_bags, camera_mode, lidar_window)
        print("✗ No rosbag_* directory found in session")
        sys.exit(1)

    bag_dir = bag_dirs[0]

    # SDK stitch mode: delete stale fusion_scan_* dirs before opening the bag
    # so the coloring pipeline always uses freshly reconstructed sensor_lidar.ply.
    # .insp files live in .sdk_shot_* dirs (authoritative) so no need to
    # preserve them from stale fusion_scan_* dirs — those may include OAK-1
    # dirs from a previous coloring pass which would corrupt the restoration.
    if sdk_stitch:
        import shutil as _shutil
        # Stash any .oak1_shot_* dirs — they are written live during capture
        # and must survive the stale fusion_scan_* cleanup below.
        # (fusion_scan_* dirs are wiped; .oak1_shot_* dirs are left untouched.)
        for _stale in sorted(session_path.glob('fusion_scan_*')):
            _shutil.rmtree(str(_stale), ignore_errors=True)
        # Remove corrupt .insp files from failed downloads in .sdk_shot_* dirs
        for _bad_insp in session_path.glob('.sdk_shot_*/*.insp'):
            if _bad_insp.stat().st_size < 100000:
                _bad_insp.unlink()
                print(f"  Removed corrupt .insp: {_bad_insp.name}")
        print("  Cleared stale scan dirs for fresh reconstruction")

    print(f"Reading bag: {bag_dir.name}")


    con = open_db3(bag_dir)
    topics = topic_map(con)

    print("  Topics in bag:")
    for tid, (name, typ) in topics.items():
        count = con.execute("SELECT COUNT(*) FROM messages WHERE topic_id=?", (tid,)).fetchone()[0]
        print(f"    {name}  ({count} msgs)")

    lidar_msgs, _ = read_topic(con, topics, "/livox/lidar")
    image_msgs_raw, _ = read_topic(con, topics, "fisheye")
    odom_msgs, _ = read_topic(con, topics, "/rko_lio/odometry")
    shutter_msgs, _ = read_topic(con, topics, "/camera/shutter_time")
    con.close()

    # Load Livox IMU for gyro-based motion detection.
    imu_msgs = None
    imu_bag_dirs = sorted(session_path.glob("rosbag_*_imu"))
    _imu_bag_dir = imu_bag_dirs[0] if imu_bag_dirs else bag_dir
    try:
        imu_con = open_db3(_imu_bag_dir)
        imu_topics = topic_map(imu_con)
        imu_msgs, _ = read_topic(imu_con, imu_topics, "/livox/imu")
        imu_con.close()
        if imu_msgs:
            print(f"  IMU: {len(imu_msgs)} samples from {_imu_bag_dir.name}  "
                  f"(~{len(imu_msgs)/(imu_msgs[-1][0]-imu_msgs[0][0]):.0f}Hz)")
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as e:
        print(f"  ⚠ Could not load IMU data: {e} — gyro filter disabled")
    motion_score_of = imu_motion_score(imu_msgs)

    # Load IMU-derived clock offset if available (produced by imu_sync.py).
    # Only applied when confidence >= 0.7 — below that the cross-correlation
    # peak is unreliable and applying a spurious offset makes alignment worse.
    # Note: the camera driver stamps frames with rclpy.clock() (same ROS system
    # clock as the Livox driver), so the true offset is typically <5ms and a
    # low-confidence estimate should never override that.
    _CONF_THRESHOLD = 0.7
    _sync_path = bag_dir / "sync_offset.json"
    _cam_dt = 0.0
    if _sync_path.exists():
        import json as _json
        _sync = _json.loads(_sync_path.read_text())
        _cam_dt = float(_sync.get("delta_t_s", 0.0))
        _conf   = float(_sync.get("confidence", 0.0))
        if _conf < _CONF_THRESHOLD:
            print(f"  IMU sync offset: {_cam_dt * 1000:+.2f} ms  (confidence={_conf:.3f}) "
                  f"— BELOW threshold ({_CONF_THRESHOLD}), not applied")
            _cam_dt = 0.0
        else:
            print(f"  IMU sync offset: {_cam_dt * 1000:+.2f} ms  (confidence={_conf:.3f}) — applied")
            if image_msgs_raw and _cam_dt != 0.0:
                image_msgs_raw = [(_t + _cam_dt, _m) for _t, _m in image_msgs_raw]
    else:
        print("  No sync_offset.json found — run imu_sync.py for sub-10ms accuracy")

    is_h264 = False
    img_h, img_w = 1280, 2560
    keyframes = []
    if image_msgs_raw:
        fmt = getattr(image_msgs_raw[0][1], 'format', 'unknown').lower()
        is_h264 = 'h264' in fmt or 'h.264' in fmt
        print(f"  Camera format: {fmt}  ({len(image_msgs_raw)} frames)")
        if is_h264:
            img_h, img_w = _h264_frame_size(image_msgs_raw)
            keyframes = _find_keyframes(image_msgs_raw)
            print(f"  Frame size: {img_w}x{img_h}, GOP size: ~{keyframes[1]-keyframes[0] if len(keyframes)>1 else 'N/A'}")

    if not lidar_msgs:
        print("✗ No LiDAR messages in bag")
        sys.exit(1)

    print(f"  LiDAR: {len(lidar_msgs)} frames  "
          f"({lidar_msgs[-1][0] - lidar_msgs[0][0]:.1f}s)")
    if image_msgs_raw:
        print(f"  Camera: {len(image_msgs_raw)} frames  "
              f"({image_msgs_raw[-1][0] - image_msgs_raw[0][0]:.1f}s)")
    if odom_msgs:
        print(f"  Odometry: {len(odom_msgs)} poses  "
              f"({odom_msgs[-1][0] - odom_msgs[0][0]:.1f}s)")

    # -----------------------------------------------------------------------
    # Build scan centres from camera frame timestamps so each scan's image
    # is the exact frame that drove the capture.  For H.264 we use keyframe
    # indices directly; for JPEG every frame is a candidate.
    # `interval` acts as a minimum gap between scans to avoid duplicates.
    # LiDAR points are then collected within `lidar_window` of each centre.
    # -----------------------------------------------------------------------
    t_start = lidar_msgs[0][0]
    t_end = lidar_msgs[-1][0]
    duration = t_end - t_start

    # -----------------------------------------------------------------------
    # Compute host→Livox clock offset.
    # LiDAR/odometry timestamps are in Livox hardware clock; shutter times
    # from t_before are in host system clock.
    # livox_time_sync syncs the MID360 clock to the host via RMC before each
    # session, so the measured offset should be within the sync threshold
    # (<100ms). If so we zero it out and log the confirmation.
    # Without sync the offset is ~50-60ms and must be applied.
    # -----------------------------------------------------------------------
    _host_to_livox_offset = 0.0
    _clocks_aligned = False
    try:
        _con_off = open_db3(bag_dir)
        _tmap_off = topic_map(_con_off)
        _lid_tid = next((tid for tid, (n, _) in _tmap_off.items() if n == '/livox/lidar'), None)
        if _lid_tid:
            _rows = _con_off.execute(
                'SELECT data, timestamp FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 200',
                (_lid_tid,)
            ).fetchall()
            _diffs = []
            _LidarType = get_message(_tmap_off[_lid_tid][1])
            for _data, _bag_ns in _rows:
                _msg = deserialize_message(bytes(_data), _LidarType)
                _hdr_t = _msg.header.stamp.sec + _msg.header.stamp.nanosec * 1e-9
                _bag_t = _bag_ns / 1e9
                _diffs.append(_bag_t - _hdr_t)
            if _diffs:
                _measured = float(np.median(_diffs))
                # bag_t - hdr_t = DDS_delivery_latency + clock_offset.
                # DDS delivery latency is consistent (~10-70ms) and appears
                # even when clocks are perfectly synced. We estimate it as
                # the minimum measured value (best-case delivery with zero
                # queuing delay), then subtract it to isolate the clock offset.
                # This avoids both hiding real offsets (old 100ms threshold)
                # and over-correcting by applying pure delivery latency as
                # a clock offset.
                _delivery_latency = float(np.percentile(_diffs, 5))  # 5th pct = min latency
                _clock_offset = _measured - _delivery_latency
                if abs(_clock_offset) < 0.005:  # < 5ms = clocks aligned
                    _clocks_aligned = True
                    print(f'  Host→Livox clock offset: {_measured*1000:+.1f}ms measured '
                          f'({_delivery_latency*1000:.1f}ms delivery latency, '
                          f'{_clock_offset*1000:+.1f}ms clock offset — clocks aligned, not applied)')
                else:
                    _host_to_livox_offset = _clock_offset
                    print(f'  Host→Livox clock offset: {_clock_offset*1000:+.1f}ms '
                          f'(measured={_measured*1000:+.1f}ms, '
                          f'delivery={_delivery_latency*1000:.1f}ms, '
                          f'from {len(_diffs)} LiDAR frames)')
        _con_off.close()
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as _e:
        print(f'  ⚠ Could not estimate host→Livox offset: {_e}')

    if image_msgs_raw and odom_msgs:
        # Select scan centres at low-motion moments using IMU gyroscope magnitude.
        # Falls back to odom-based motion detection if IMU is unavailable.

        def gyro_magnitude_at(t, window=0.5):
            if imu_msgs is None or len(imu_msgs) == 0:
                return None
            samples = [np.linalg.norm([m.angular_velocity.x,
                                       m.angular_velocity.y,
                                       m.angular_velocity.z])
                       for ts, m in imu_msgs
                       if abs(ts - t) <= window / 2.0]
            return float(np.mean(samples)) if samples else None

        odom_times = np.array([ts for ts, _ in odom_msgs])

        def motion_score_at(t):
            gyro = gyro_magnitude_at(t)
            if gyro is not None:
                return gyro
            # Fallback: odom-based
            w = 0.5
            idx0 = np.searchsorted(odom_times, t - w)
            idx1 = np.searchsorted(odom_times, t + w)
            if idx1 <= idx0:
                return float('inf')
            t0_p, q0 = interp_pose(odom_msgs, odom_times[idx0])
            t1_p, q1 = interp_pose(odom_msgs, odom_times[min(idx1, len(odom_msgs)-1)])
            d_pos = float(np.linalg.norm(t1_p - t0_p))
            dR = Rotation.from_quat(q0).inv() * Rotation.from_quat(q1)
            d_angle = float(np.degrees(np.linalg.norm(dR.as_rotvec())))
            return d_pos + d_angle * 0.01

        if is_h264:
            candidate_indices = keyframes if keyframes else list(range(len(image_msgs_raw)))
        else:
            candidate_indices = list(range(len(image_msgs_raw)))

        scored = []
        for ci in candidate_indices:
            t = image_msgs_raw[ci][0]
            if t < t_start or t > t_end:
                continue
            if not (odom_times[0] <= t <= odom_times[-1]):
                continue
            scored.append((motion_score_at(t), t, ci))
        scored.sort(key=lambda x: x[0])

        using_gyro = imu_msgs is not None and len(imu_msgs) > 0
        print(f"  Motion-gated scan selection using {'IMU gyro' if using_gyro else 'odom'}")

        centres = []
        for score, t, ci in scored:
            if using_gyro and score > max_gyro:
                continue
            if all(abs(t - tc) >= interval for tc, _ in centres):
                centres.append((t, ci))
        centres.sort(key=lambda x: x[0])

        if not centres:
            print(f"  ⚠ No frames below max_gyro={max_gyro:.2f} rad/s — using best available")
            for _, t, ci in scored:
                if all(abs(t - tc) >= interval for tc, _ in centres):
                    centres.append((t, ci))
            centres.sort(key=lambda x: x[0])

        for tc, _ in centres:
            score = motion_score_at(tc)
            label = f'{score:.3f} rad/s' if using_gyro else f'score={score:.4f}'
            print(f"    t+{tc - t_start:.1f}s: {label}")

    elif image_msgs_raw:
        if is_h264:
            candidate_indices = keyframes if keyframes else list(range(len(image_msgs_raw)))
        else:
            candidate_indices = list(range(len(image_msgs_raw)))
        centres = []
        last_t = -float('inf')
        for ci in candidate_indices:
            t = image_msgs_raw[ci][0]
            if t < t_start or t > t_end:
                continue
            if t - last_t >= interval:
                centres.append((t, ci))
                last_t = t
        if not centres:
            centres = [(image_msgs_raw[candidate_indices[0]][0], candidate_indices[0])]
    else:
        # No camera stream in bag.
        # SDK stitch mode: use .insp capture_time sidecars as scan centres so
        # the LiDAR window is centred on the camera capture time, ensuring the
        # sensor-frame LiDAR points and ERP image share the same scanner pose.
        centres = []
        _centres_cam_idx = []  # parallel list of cam_idx per centre (sdk_shot path only)
        if sdk_stitch:
            # Build shutter times from .insp filenames (camera RTC synced to host
            # clock via reset_clock).  RTC encodes the actual shutter moment to ±1s
            # with no SD-write jitter, making it more accurate than the count-
            # increment detection used in /camera/shutter_time messages.
            # Format: IMG_YYYYMMDD_HHMMSS_00_NNN.insp
            import calendar as _cal, datetime as _dt_mod, re as _re
            _rtc_centres = []
            for _insp in sorted(session_path.glob('fusion_scan_*/*.insp')):
                if _insp.stat().st_size < 100000:
                    continue
                _m = _re.match(r'IMG_(\d{8})_(\d{6})_', _insp.stem)
                if _m:
                    try:
                        _rtc_dt = _dt_mod.datetime.strptime(_m.group(1) + _m.group(2), '%Y%m%d%H%M%S')
                        # Camera RTC is in local time — use mktime() not timegm()
                        import time as _time_mod
                        _tm = _rtc_dt.timetuple()
                        _rtc_t = float(_time_mod.mktime(_tm))
                        # Prefer .capture_time (host clock) when it is within 2s of
                        # the RTC time — it has sub-second resolution the RTC lacks.
                        # capture_time is now the raw count-increment time; the
                        # difference (capture_time - rtc_time) is the SD write latency.
                        _ct_f = Path(str(_insp) + '.capture_time')
                        if _ct_f.exists():
                            try:
                                # Format: "t_before" (old) or "t_before t_after" (new).
                                # t_before is TakePhoto() call entry (shutter fires).
                                # t_after is post-SD-write; used only for latency diagnostics.
                                _parts = _ct_f.read_text().strip().split()
                                _host_t = float(_parts[0])  # t_shutter_est (midpoint)
                                # parts[3] = original latency (t_after - t_before); use it
                                # to detect whether this is the new format.
                                # parts[1] = t_after; SD write latency = t_after - t_shutter_est
                                _t_after = float(_parts[1]) if len(_parts) > 1 else _host_t
                                _sd_latency = _t_after - _host_t  # always >= 0
                                if _sd_latency >= 0.0:
                                    _rtc_t = _host_t - _host_to_livox_offset
                                elif abs(_host_t - _rtc_t) < 2.0:
                                    _rtc_t = _host_t - _host_to_livox_offset
                            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                                pass
                        else:
                            # No capture_time sidecar: RTC is host clock, convert to Livox clock
                            _rtc_t = _rtc_t - _host_to_livox_offset
                        if t_start <= _rtc_t <= t_end:
                            _rtc_centres.append((_rtc_t, None))
                    except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                        pass
            if _rtc_centres:
                _rtc_centres.sort(key=lambda x: x[0])
                # Deduplicate shots within 2s of each other (same physical shot)
                _deduped = [_rtc_centres[0]]
                for _c in _rtc_centres[1:]:
                    if abs(_c[0] - _deduped[-1][0]) >= 2.0:
                        _deduped.append(_c)
                centres = _deduped
                # Apply gyro filter
                if imu_msgs and centres:
                    _gyro_filtered = []
                    for _ct, _ci in centres:
                        _samples = [np.linalg.norm([m.angular_velocity.x,
                                                    m.angular_velocity.y,
                                                    m.angular_velocity.z])
                                    for _ts, m in imu_msgs if abs(_ts - _ct) <= 0.25]
                        _gyro = float(np.mean(_samples)) if _samples else 0.0
                        if _gyro <= max_gyro:
                            _gyro_filtered.append((_ct, _ci))
                        else:
                            print(f"    Dropped shutter at t+{_ct-t_start:.1f}s: gyro={_gyro:.3f} rad/s > {max_gyro}")
                    if _gyro_filtered:
                        centres = _gyro_filtered
                # Log measured SD write latencies for diagnostics
                _latencies = []
                for _insp in sorted(session_path.glob('fusion_scan_*/*.insp')):
                    _ct_f = Path(str(_insp) + '.capture_time')
                    _m2 = _re.match(r'IMG_(\d{8})_(\d{6})_', _insp.stem)
                    if _ct_f.exists() and _m2:
                        try:
                            _host_t2 = float(_ct_f.read_text().strip())
                            _rtc_dt2 = _dt_mod.datetime.strptime(_m2.group(1)+_m2.group(2), '%Y%m%d%H%M%S')
                            _rtc_t2 = float(_time_mod.mktime(_rtc_dt2.timetuple()))
                            _lat = _host_t2 - _rtc_t2
                            if 0.0 <= _lat < 3.0:
                                _latencies.append(_lat)
                        except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                            pass
                if _latencies:
                    _lat_arr = np.array(_latencies)
                    print(f"  SD write latency: mean={_lat_arr.mean()*1000:.0f}ms  "
                          f"std={_lat_arr.std()*1000:.0f}ms  "
                          f"range=[{_lat_arr.min()*1000:.0f},{_lat_arr.max()*1000:.0f}]ms")
                print(f"  SDK stitch: {len(centres)} shutter times from .insp RTC + capture_time "
                      f"(host\u2192Livox offset {_host_to_livox_offset*1000:+.1f}ms applied)")

            # Fallback 1: .sdk_shot_* capture_time files (one per camera per batch).
            # These are authoritative: written by the download worker with cam_idx,
            # and correctly represent each camera's individual shutter time.
            # The /camera/shutter_time bag topic only has one message per batch
            # (published by the shell script shot counter) so it cannot represent
            # per-camera centres in multi-camera sessions.
            if not centres:
                import re as _re2
                _shot_centres = []  # (livox_t, cam_idx)
                _sd_lats = []
                for _shot_dir in sorted(session_path.glob('.sdk_shot_*'),
                                        key=lambda p: int(p.name.split('_')[-1])):
                    for _ct_f in sorted(_shot_dir.glob('*.capture_time')):
                        try:
                            _ctp = _ct_f.read_text().strip().split()
                            _host_t = float(_ctp[0])
                            _t_after = float(_ctp[1]) if len(_ctp) > 1 else _host_t
                            _ci = int(_ctp[2]) if len(_ctp) > 2 else 0
                            _livox_t = _host_t - _host_to_livox_offset
                            if t_start <= _livox_t <= t_end:
                                _shot_centres.append((_livox_t, _ci))
                            _sd_lats.append(_t_after - _host_t)
                        except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                            pass
                if _sd_lats:
                    _lat_arr = np.array(_sd_lats)
                    print(f"  SD write latency: {int(np.median(_lat_arr)*1000)}ms "
                          f"(median of {len(_sd_lats)} shots)")
                if _shot_centres:
                    _shot_centres.sort(key=lambda x: x[0])
                    # Apply gyro filter
                    if imu_msgs:
                        _filtered = []
                        for _livox_t, _ci in _shot_centres:
                            _samples = [np.linalg.norm([m.angular_velocity.x,
                                                        m.angular_velocity.y,
                                                        m.angular_velocity.z])
                                        for _ts, m in imu_msgs if abs(_ts - _livox_t) <= 0.25]
                            _gyro = float(np.mean(_samples)) if _samples else 0.0
                            if _gyro <= max_gyro:
                                _filtered.append((_livox_t, _ci))
                            else:
                                print(f"    Dropped shutter at t+{_livox_t-t_start:.1f}s "
                                      f"cam{_ci}: gyro={_gyro:.3f} rad/s > {max_gyro}")
                        _shot_centres = _filtered
                    centres = [(t, None) for t, _ in _shot_centres]
                    # Store cam_idx alongside for .cam_index writing below
                    _centres_cam_idx = [ci for _, ci in _shot_centres]
                    print(f"  SDK stitch: {len(centres)} shutter times from .sdk_shot_* "
                          f"(host→Livox offset {_host_to_livox_offset*1000:+.1f}ms applied)")

            # Fallback 2: /camera/shutter_time bag messages (single-camera sessions only —
            # in multi-camera sessions this topic has one message per batch, not per camera).
            if not centres and shutter_msgs:
                seen_times = set()
                _sd_lats = []
                try:
                    _con2 = open_db3(bag_dir)
                    _tmap2 = topic_map(_con2)
                    _st_tid2 = next((t for t,(n,_) in _tmap2.items() if 'shutter' in n), None)
                    if _st_tid2:
                        _st_rows = _con2.execute(
                            'SELECT data, timestamp FROM messages WHERE topic_id=? ORDER BY timestamp',
                            (_st_tid2,)).fetchall()
                        for _d, _bt_ns in _st_rows:
                            try:
                                _val = struct.unpack_from('<d', bytes(_d), 4)[0]
                                if _val > 1e9:
                                    _sd_lats.append(_bt_ns/1e9 - _val)
                            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                                pass
                    _con2.close()
                except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                    pass
                if _sd_lats:
                    print(f"  SD write latency: {int(np.median(_sd_lats)*1000)}ms "
                          f"(median of {len(_sd_lats)} shots)")
                for _bag_ts, msg in shutter_msgs:
                    shutter_t = round(msg.data - _host_to_livox_offset, 4)
                    if any(abs(shutter_t - s) < 1.0 for s in seen_times):
                        continue
                    seen_times.add(shutter_t)
                    if t_start <= shutter_t <= t_end:
                        centres.append((shutter_t, None))
                if centres:
                    centres.sort(key=lambda x: x[0])
                    if imu_msgs:
                        _filtered = []
                        for _ct, _ci in centres:
                            _samples = [np.linalg.norm([m.angular_velocity.x,
                                                        m.angular_velocity.y,
                                                        m.angular_velocity.z])
                                        for _ts, m in imu_msgs if abs(_ts - _ct) <= 0.25]
                            _gyro = float(np.mean(_samples)) if _samples else 0.0
                            if _gyro <= max_gyro:
                                _filtered.append((_ct, _ci))
                            else:
                                print(f"    Dropped shutter at t+{_ct-t_start:.1f}s: gyro={_gyro:.3f} rad/s > {max_gyro}")
                        if _filtered:
                            centres = _filtered
                    print(f"  SDK stitch: {len(centres)} shutter times from bag "
                          f"(host→Livox offset {_host_to_livox_offset*1000:+.1f}ms applied)")
            # Fallback 2: .capture_time sidecars only (also host clock — apply offset)
            if not centres:
                for _ts_f in sorted(session_path.glob('fusion_scan_*/*.insp.capture_time')):
                    try:
                        _parts = _ts_f.read_text().strip().split()
                        _ct = float(_parts[0]) - _host_to_livox_offset  # t_before = shutter
                        if t_start <= _ct <= t_end:
                            centres.append((_ct, None))
                    except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                        pass
                if centres:
                    centres.sort(key=lambda x: x[0])
                    print(f"  SDK stitch: {len(centres)} .insp capture times as scan centres "
                          f"(host→Livox offset {_host_to_livox_offset*1000:+.1f}ms applied)")
                existing = sorted(session_path.glob('fusion_scan_*'))
                keep_count = len(centres)
                for stale in existing[keep_count:]:
                    import shutil as _shutil
                    _shutil.rmtree(str(stale), ignore_errors=True)
                    print(f"  Removed stale {stale.name}")
        if not centres:
            # OAK-1 fallback: use capture_0.shutter_event files written by oak1_capture.py.
            # These are the authoritative capture times for OAK-1 continuous mode —
            # only scans where the OAK-1 actually fired get a shutter_event, so
            # this correctly excludes scans after the OAK-1 quit.
            _oak1_centres = []
            for _se in sorted(session_path.glob('fusion_scan_*/capture_0.shutter_event')):
                try:
                    _host_t = float(_se.read_text().strip().split()[0])
                    _livox_t = _host_t - _host_to_livox_offset
                    if t_start <= _livox_t <= t_end:
                        _oak1_centres.append((_livox_t, None))
                except (OSError, ValueError):
                    pass
            if _oak1_centres:
                _oak1_centres.sort(key=lambda x: x[0])
                centres = _oak1_centres
                print(f"  OAK-1: {len(centres)} scan centres from capture_0.shutter_event "
                      f"(host\u2192Livox offset {_host_to_livox_offset*1000:+.1f}ms applied)")

        if not centres:
            # LiDAR-derived fallback
            t = t_start + lidar_window / 2.0
            while t < t_end - lidar_window / 2.0:
                centres.append((t, None))
                t += interval
        if not centres:
            centres = [((t_start + t_end) / 2.0, None)]

    # Restrict centres to the odometry window so every scan gets a properly
    # interpolated pose rather than a clamped boundary extrapolation.
    # Frames before odom starts (RKO-LIO init delay) are silently dropped.
    if odom_msgs:
        odom_t0 = odom_msgs[0][0]
        odom_t1 = odom_msgs[-1][0]
        filtered = [(t, i) for t, i in centres if odom_t0 <= t <= odom_t1]
        if len(filtered) < len(centres):
            dropped = len(centres) - len(filtered)
            print(f"  ⚠ Dropping {dropped} scan centre(s) outside odom window "
                  f"(odom starts {odom_t0 - lidar_msgs[0][0]:.2f}s after LiDAR)")
        centres = filtered if filtered else centres  # keep all if odom window is empty

    if trim_ends > 0 and len(centres) > trim_ends * 2:
        centres = centres[trim_ends:-trim_ends]
        print(f"  Trimmed {trim_ends} scan(s) from each end (SLAM startup/shutdown) — {len(centres)} remaining")
    elif trim_ends > 0:
        print(f"  ⚠ Not enough scans to trim {trim_ends} from each end — keeping all {len(centres)}")

    print(f"\n  Session duration: {duration:.1f}s  →  {len(centres)} scans "
          f"(camera-driven, min_gap={interval}s, lidar_window={lidar_window}s)")

    # -----------------------------------------------------------------------
    # Detect SLAM divergence windows from odometry velocity.
    # When RKO-LIO loses tracking (e.g. scanner bumped), the odometry jumps
    # at implausible speed. Mark any scan whose capture time falls within
    # a divergence window with .slam_diverged so merge/ICP skip it.
    # -----------------------------------------------------------------------
    _diverged_windows = []  # list of (t_start, t_end) in Livox clock
    if odom_msgs and len(odom_msgs) > 1:
        _MAX_PLAUSIBLE_SPEED = 3.0   # m/s — faster than any walking speed
        _DIVERGE_MARGIN     = 2.0   # seconds of buffer around the bad window
        _odom_arr = np.array([[ts, om.pose.pose.position.x,
                                   om.pose.pose.position.y,
                                   om.pose.pose.position.z]
                              for ts, om in odom_msgs])
        _speeds = []
        for _i in range(1, len(_odom_arr)):
            _dt = _odom_arr[_i, 0] - _odom_arr[_i-1, 0]
            _dp = np.linalg.norm(_odom_arr[_i, 1:] - _odom_arr[_i-1, 1:])
            _speeds.append(_dp / _dt if _dt > 0 else 0.0)
        _speeds = np.array(_speeds)
        _bad = np.where(_speeds > _MAX_PLAUSIBLE_SPEED)[0]
        if len(_bad):
            # Merge consecutive bad indices into windows
            _win_start = _odom_arr[_bad[0], 0] - _DIVERGE_MARGIN
            _win_end   = _odom_arr[_bad[0] + 1, 0] + _DIVERGE_MARGIN
            for _bi in _bad[1:]:
                _t = _odom_arr[_bi, 0]
                if _t - _win_end < 5.0:  # extend existing window
                    _win_end = _odom_arr[_bi + 1, 0] + _DIVERGE_MARGIN
                else:  # new window
                    _diverged_windows.append((_win_start, _win_end))
                    _win_start = _t - _DIVERGE_MARGIN
                    _win_end   = _odom_arr[_bi + 1, 0] + _DIVERGE_MARGIN
            _diverged_windows.append((_win_start, _win_end))
            for _ws, _we in _diverged_windows:
                print(f"  ⚠ SLAM divergence detected: t+{_ws-t_start:.1f}s to t+{_we-t_start:.1f}s "
                      f"(max speed {_speeds[_bad].max():.1f} m/s) — scans in this window will be marked")

    def _is_diverged(t):
        return any(_ws <= t <= _we for _ws, _we in _diverged_windows)

    scan_count = 0
    for idx, (centre, img_idx) in enumerate(centres):
        scan_num = idx + 1
        scan_name = f"fusion_scan_{scan_num:03d}"
        scan_dir = session_path / scan_name
        scan_dir.mkdir(exist_ok=True)

        ts_str = datetime.fromtimestamp(centre).strftime("%Y%m%d_%H%M%S")

        # --- LiDAR: per-frame motion compensation within the window ---
        # Each frame is transformed to world frame using its own interpolated pose,
        # eliminating motion blur from accumulating frames with a single pose.
        half = lidar_window / 2.0
        window_lidar = [(ts, msg) for ts, msg in lidar_msgs if abs(ts - centre) <= half]
        if not window_lidar:
            print(f"  ⚠ {scan_name}: no LiDAR frames in window, skipping")
            continue

        all_points = []       # sensor-frame (for sensor_lidar.ply)
        world_points = []     # motion-compensated world-frame (for world_lidar.ply)

        # SDK stitch mode: accumulate all LiDAR frames in the window and
        # motion-compensate them to the shutter time (centre), exactly like
        # the non-SDK path.
        if sdk_stitch:
            T_capture_inv = None
            if odom_msgs:
                try:
                    t_cap, q_cap = interp_pose(odom_msgs, centre)
                    R_cap = Rotation.from_quat(q_cap).as_matrix()
                    T_cap = np.eye(4)
                    T_cap[:3, :3] = R_cap
                    T_cap[:3, 3] = t_cap
                    T_capture_inv = np.linalg.inv(T_cap)
                except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                    pass
            seen = set()
            for frame_ts, msg in window_lidar:
                mid = id(msg)
                if mid in seen:
                    continue
                seen.add(mid)
                pts = unpack_lidar(msg)
                if T_capture_inv is not None and odom_msgs:
                    t_f, q_f = interp_pose(odom_msgs, frame_ts)
                    R_f = Rotation.from_quat(q_f).as_matrix()
                    T_f = np.eye(4)
                    T_f[:3, :3] = R_f
                    T_f[:3, 3] = t_f
                    T_rel = T_capture_inv @ T_f
                    for p in pts:
                        p3 = T_rel[:3, :3] @ np.array(p[:3]) + T_rel[:3, 3]
                        all_points.append(p3.tolist() + [p[3]])
                        world_points.append((R_f @ np.array(p[:3]) + t_f).tolist() + [p[3]])
                else:
                    all_points.extend(pts)
                    if odom_msgs:
                        t_f, q_f = interp_pose(odom_msgs, frame_ts)
                        R_f = Rotation.from_quat(q_f).as_matrix()
                        for p in pts:
                            world_points.append((R_f @ np.array(p[:3]) + t_f).tolist() + [p[3]])
        else:
            # Non-SDK mode: motion-compensate all frames in window to capture-time sensor frame
            T_capture_inv = None
            if odom_msgs:
                try:
                    t_cap, q_cap = interp_pose(odom_msgs, centre)
                    R_cap = Rotation.from_quat(q_cap).as_matrix()
                    T_cap = np.eye(4)
                    T_cap[:3, :3] = R_cap
                    T_cap[:3, 3] = t_cap
                    T_capture_inv = np.linalg.inv(T_cap)
                except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                    pass
            seen = set()
            for frame_ts, msg in window_lidar:
                mid = id(msg)
                if mid in seen:
                    continue
                seen.add(mid)
                pts = unpack_lidar(msg)
                if T_capture_inv is not None and odom_msgs:
                    t_f, q_f = interp_pose(odom_msgs, frame_ts)
                    R_f = Rotation.from_quat(q_f).as_matrix()
                    T_f = np.eye(4)
                    T_f[:3, :3] = R_f
                    T_f[:3, 3] = t_f
                    T_rel = T_capture_inv @ T_f
                    for p in pts:
                        p3 = T_rel[:3, :3] @ np.array(p[:3]) + T_rel[:3, 3]
                        all_points.append(p3.tolist() + [p[3]])
                        world_points.append((R_f @ np.array(p[:3]) + t_f).tolist() + [p[3]])
                else:
                    all_points.extend(pts)
                    if odom_msgs:
                        t_f, q_f = interp_pose(odom_msgs, frame_ts)
                        R_f = Rotation.from_quat(q_f).as_matrix()
                        for p in pts:
                            world_points.append((R_f @ np.array(p[:3]) + t_f).tolist() + [p[3]])

        if not all_points:
            print(f"  ⚠ {scan_name}: zero valid points, skipping")
            continue

        ply_path = scan_dir / "sensor_lidar.ply"
        save_ply(str(ply_path), all_points)

        # --- Camera: decode the exact frame whose timestamp is the centre ---
        fisheye_path = None
        dt_img = 0.0
        if image_msgs_raw and img_idx is not None:
            img_out = scan_dir / f"fisheye_{ts_str}.jpg"
            if is_h264:
                bgr = decode_h264_frame(image_msgs_raw, img_idx, img_h, img_w, keyframes)
            else:
                bgr = decode_jpeg_frame(image_msgs_raw[img_idx][1])
            if bgr is not None:
                out_img = bgr if camera_mode == "dual_fisheye" else extract_back_fisheye(bgr)
                cv2.imwrite(str(img_out), out_img, [cv2.IMWRITE_JPEG_QUALITY, 100])
                fisheye_path = str(img_out)
        elif image_msgs_raw and img_idx is None:
            # LiDAR-fallback path: find closest image
            img_idx_fb, img_stamp_fb, img_msg_fb = closest_image_index(image_msgs_raw, centre)
            dt_img = abs(img_stamp_fb - centre)
            if dt_img < interval:
                img_out = scan_dir / f"fisheye_{ts_str}.jpg"
                bgr = decode_jpeg_frame(img_msg_fb)
                if bgr is not None:
                    out_img = bgr if camera_mode == "dual_fisheye" else extract_back_fisheye(bgr)
                    cv2.imwrite(str(img_out), out_img, [cv2.IMWRITE_JPEG_QUALITY, 100])
                    fisheye_path = str(img_out)

        # --- Odometry: write trajectory.json at camera frame stamp; save motion-compensated world cloud ---
        dt_odom = float('inf')
        if odom_msgs:
            odom_stamp, odom_msg = closest(odom_msgs, centre)
            dt_odom = abs(odom_stamp - centre)
            if dt_odom < 5.0:
                # trajectory pose is interpolated at the shutter time (centre)
                # motion_score_at only exists for bags with a camera stream;
                # SDK-stitch bags have none, so use the IMU rate directly.
                _mscore = (motion_score_at(centre) if 'motion_score_at' in dir()
                           else motion_score_of(centre))
                write_trajectory_json(str(scan_dir), scan_name, centre, odom_msgs,
                                      motion_score=_mscore)
                if world_points:
                    save_ply(str(scan_dir / "world_lidar.ply"), world_points)
            else:
                print(f"    ⚠ {scan_name}: closest odom is {dt_odom:.2f}s away")

        # Re-write the shutter event so the coverage GUI can find it after
        # post-processing (reconstruct_from_bag clears fusion_scan_* dirs).
        # centre is in Livox clock; convert back to host clock for the event file.
        centre_host = centre + _host_to_livox_offset
        ev_path = scan_dir / f"capture_{idx}.shutter_event"
        with open(ev_path, 'w') as _ev:
            _ev.write(f"{centre_host:.6f}")

        # Propagate cam_index: prefer _centres_cam_idx (from .sdk_shot_* path, most reliable),
        # then fall back to .capture_time sidecar in the scan dir.
        # Always preserve the serial from the existing .cam_index when present so
        # exact_match_fusion.py can resolve the correct per-slot calibration.
        # Load serial map from .sdk_camera_map once for the whole session.
        _sdk_cam_map = {}
        _map_path = session_path / '.sdk_camera_map'
        if _map_path.exists():
            try:
                for _line in _map_path.read_text().strip().splitlines():
                    _parts = _line.split()
                    if len(_parts) >= 2:
                        _sdk_cam_map[int(_parts[0])] = _parts[1]
            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                pass

        def _read_existing_serial(sd):
            try:
                parts = (sd / '.cam_index').read_text().strip().split()
                return parts[1] if len(parts) >= 2 else ''
            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                return ''

        def _serial_for_idx(idx):
            """Return serial for cam index from .sdk_camera_map or existing .cam_index."""
            if idx in _sdk_cam_map:
                return _sdk_cam_map[idx]
            return _read_existing_serial(scan_dir)

        _cam_idx_written = False
        if _centres_cam_idx and idx < len(_centres_cam_idx):
            _ci = _centres_cam_idx[idx]
            _serial = _serial_for_idx(_ci)
            _entry = f"{_ci} {_serial}" if _serial else str(_ci)
            (scan_dir / '.cam_index').write_text(_entry)
            _cam_idx_written = True
        if not _cam_idx_written:
            for _ct in sorted(scan_dir.glob('*.capture_time')):
                try:
                    _ct_parts = _ct.read_text().strip().split()
                    if len(_ct_parts) >= 3:
                        _ci = int(_ct_parts[2])
                        _serial = _serial_for_idx(_ci)
                        _entry = f"{_ci} {_serial}" if _serial else str(_ci)
                        (scan_dir / '.cam_index').write_text(_entry)
                        _cam_idx_written = True
                        break
                except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                    pass
        if not _cam_idx_written and not (scan_dir / '.cam_index').exists():
            (scan_dir / '.cam_index').write_text('0')

        scan_count += 1
        # In SDK stitch mode, warn if the scanner was moving during TakePhoto().
        # The ERP is integrated over the full [t_before, t_after] window — if the
        # scanner rotates significantly during that time the ERP content won't match
        # the sensor_lidar.ply geometry (which is frozen to t_before via motion comp).
        motion_warn = ''
        if sdk_stitch and odom_msgs:
            # Read t_after from the capture_time sidecar to get the full TakePhoto() window.
            _t_after_host = None
            for _ct_f in sorted(scan_dir.glob('*.insp.capture_time')):
                try:
                    _parts = _ct_f.read_text().strip().split()
                    if len(_parts) >= 2:
                        _t_after_host = float(_parts[1])
                    break
                except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                    pass
            if _t_after_host is not None:
                _t_after_livox = _t_after_host - _host_to_livox_offset
                _odom_times = np.array([ts for ts, _ in odom_msgs])
                if centre >= _odom_times[0] and _t_after_livox <= _odom_times[-1]:
                    _ps, _qs = interp_pose(odom_msgs, centre)
                    _pe, _qe = interp_pose(odom_msgs, min(_t_after_livox, _odom_times[-1]))
                    _dpos = float(np.linalg.norm(_pe - _ps))
                    _dangle = float(np.degrees(np.linalg.norm(
                        (Rotation.from_quat(_qs).inv() * Rotation.from_quat(_qe)).as_rotvec())))
                    _latency = _t_after_host - (centre + _host_to_livox_offset)
                    if _dangle > 15.0:
                        motion_warn = (f'  ✗ MOVED DURING CAPTURE: {_dangle:.0f}deg / {_dpos:.2f}m'
                                       f' over {_latency:.1f}s — ERP will not match LiDAR')
                    elif _dangle > 5.0:
                        motion_warn = f'  ⚠ moved during capture: {_dangle:.0f}deg / {_dpos:.2f}m over {_latency:.1f}s'
        print(f"  ✓ {scan_name}: {len(all_points)} pts  "
              f"img_dt={dt_img:.3f}s  odom_dt={dt_odom:.3f}s{motion_warn}")
        # Mark scan as SLAM-diverged if its capture time falls in a bad window
        if _is_diverged(centre):
            (scan_dir / '.slam_diverged').write_text(
                f'SLAM divergence at t+{centre-t_start:.1f}s '
                f'(odometry velocity exceeded 3.0m/s near this scan)')
            print(f"  26a0 {scan_name}: marked .slam_diverged (unreliable pose 2014 excluded from merge)")

    print(f"\n✓ Reconstructed {scan_count} scans from bag")

    # Auto-mark scans with LIO divergence as corrupt.
    # The trajectory recorder writes lio_diverged=True into trajectory.json
    # when it detects a velocity jump > 30 m/s or Z jump > 2 m.
    # Also detect position jumps > 50 m between consecutive scans as a
    # fallback for sessions recorded before divergence detection was added.
    import math as _math
    _prev_pos = None
    _prev_name = None
    for _sd in sorted(session_path.glob('fusion_scan_*')):
        if not _sd.is_dir(): continue
        if (_sd / '.corrupt_bag').exists(): continue
        _tj = _sd / 'trajectory.json'
        if not _tj.exists(): continue
        try:
            _td = json.loads(_tj.read_text())
            if _td.get('scan_info', {}).get('lio_diverged', False):
                (_sd / '.corrupt_bag').write_text('lio_diverged')
                print(f"  ✗ {_sd.name}: marked corrupt (LIO divergence flag)")
                _prev_pos = None
                continue
            _p = _td['current_pose']['position']
            _cur = (_p['x'], _p['y'], _p['z'])
            if _prev_pos is not None:
                _dist = _math.sqrt(sum((_cur[i]-_prev_pos[i])**2 for i in range(3)))
                if _dist > 50.0:
                    (_sd / '.corrupt_bag').write_text(f'position_jump_{_dist:.0f}m_from_{_prev_name}')
                    print(f"  ✗ {_sd.name}: marked corrupt (position jump {_dist:.0f}m from {_prev_name})")
                    _prev_pos = None
                    continue
            _prev_pos = _cur
            _prev_name = _sd.name
        except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
            pass

    # --- Promote OAK-1 continuous shots to fusion_scan_* dirs ---
    # In continuous mode with a secondary OAK-1, main_multi.cpp writes each
    # OAK-1 capture to .oak1_shot_NNN/ in sync with the X5 shot.
    # Promote these to fusion_scan_* dirs numbered after the X5 scans,
    # copying LiDAR from the matching X5 scan.
    import shutil as _shutil
    _oak1_shots = sorted(session_path.glob('.oak1_shot_*'))
    if _oak1_shots:
        print(f"\n  Promoting {len(_oak1_shots)} OAK-1 shots to fusion_scan_* dirs...")
        for _oak1_dir in _oak1_shots:
            scan_count += 1
            _oak1_scan = session_path / f'fusion_scan_{scan_count:03d}'
            _oak1_scan.mkdir(exist_ok=True)
            for _f in list(_oak1_dir.iterdir()):
                _dst = _oak1_scan / _f.name
                if not _dst.exists():
                    _shutil.move(str(_f), str(_dst))
            try:
                _oak1_dir.rmdir()
            except OSError:
                pass
            # Remove any .insp files that ended up here from stale dir restoration
            # — OAK-1 scans never have .insp files
            for _insp in list(_oak1_scan.glob('*.insp')) + list(_oak1_scan.glob('*.insp.capture_time')):
                _insp.unlink(missing_ok=True)
            # Read the OAK-1 shutter timestamp from its capture_0.shutter_event
            # and use it to find the closest X5 scan (by timestamp) for LiDAR
            # propagation, and to interpolate a fresh trajectory.json.
            # Never copy trajectory from a scan dir by index — the shot counter
            # numbering does not map 1:1 to fusion_scan_NNN in multi-camera sessions.
            _oak1_shutter_t = None
            _se = _oak1_scan / 'capture_0.shutter_event'
            if _se.exists():
                try:
                    _oak1_shutter_t = float(_se.read_text().strip().split()[0])
                except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                    pass
            # Find closest X5 scan by shutter timestamp
            _best_x5 = None
            _best_dt = float('inf')
            if _oak1_shutter_t is not None:
                for _sd in sorted(session_path.glob('fusion_scan_*')):
                    if _sd == _oak1_scan:
                        continue
                    for _ct_f in sorted(_sd.glob('*.insp.capture_time')):
                        try:
                            _ct = float(_ct_f.read_text().strip().split()[0])
                            _dt = abs(_ct - _oak1_shutter_t)
                            if _dt < _best_dt:
                                _best_dt, _best_x5 = _dt, _sd
                        except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                            pass
                        break
            if _best_x5 is not None and _best_dt < 15.0:
                for _ply in list(_best_x5.glob('sensor_lidar*.ply')) + list(_best_x5.glob('world_lidar*.ply')):
                    _dst = _oak1_scan / _ply.name
                    if not _dst.exists():
                        _shutil.copy2(str(_ply), str(_dst))
            else:
                # No match yet — X5 scans may not exist yet if this is a
                # re-run where OAK-1 shots were promoted before bag reconstruction.
                # Record for a deferred retry after all X5 scans are built.
                if not hasattr(reconstruct, '_oak1_lidar_deferred'):
                    reconstruct._oak1_lidar_deferred = []
                reconstruct._oak1_lidar_deferred.append((_oak1_scan, _oak1_shutter_t))
            # Write trajectory.json interpolated at the OAK-1 shutter time
            if _oak1_shutter_t is not None and odom_msgs and not (_oak1_scan / 'trajectory.json').exists():
                _oak1_livox_t = _oak1_shutter_t - _host_to_livox_offset
                _odom_t0 = odom_msgs[0][0]
                _odom_t1 = odom_msgs[-1][0]
                if _odom_t0 <= _oak1_livox_t <= _odom_t1:
                    write_trajectory_json(str(_oak1_scan), _oak1_scan.name,
                                          _oak1_livox_t, odom_msgs,
                                          motion_score=motion_score_of(_oak1_livox_t))
            elif _best_x5 is not None:
                _traj = _best_x5 / 'trajectory.json'
                if _traj.exists() and not (_oak1_scan / 'trajectory.json').exists():
                    _shutil.copy2(str(_traj), str(_oak1_scan / 'trajectory.json'))
            print(f"    {_oak1_dir.name} -> {_oak1_scan.name}  (shutter_dt={_best_dt:.2f}s from {_best_x5.name if _best_x5 else 'none'})")
        print(f"  ✓ OAK-1 shots promoted")
    if sdk_stitch:
        (session_path / '.sdk_stitch_continuous').touch()
    # --- ERP conversion + colorization ---
    pp = Path(__file__).resolve().parent
    sdk_stitch_bin = Path(__file__).resolve().parents[1] / "capture" / "sdk" / "build" / "insta360_stitch"

    print("\nConverting fisheye \u2192 ERP and colorizing...")

    def _wb_correct(img_path):
        """Apply gray-world white balance to an ERP image in-place.
        Only applied when the blue/red ratio exceeds 1.3 (clear AWB failure)."""
        img = cv2.imread(str(img_path))
        if img is None:
            return
        mask = img.max(axis=2) > 20
        if not mask.any():
            return
        b_mean = float(img[:,:,0][mask].mean())
        g_mean = float(img[:,:,1][mask].mean())
        r_mean = float(img[:,:,2][mask].mean())
        if b_mean / max(r_mean, 1) < 1.3:
            return  # AWB looks reasonable, skip
        gray = (b_mean + g_mean + r_mean) / 3.0
        scale_b = gray / max(b_mean, 1)
        scale_g = gray / max(g_mean, 1)
        scale_r = gray / max(r_mean, 1)
        lut = np.arange(256, dtype=np.float32)
        img_f = img.astype(np.float32)
        img_f[:,:,0] = np.clip(img_f[:,:,0] * scale_b, 0, 255)
        img_f[:,:,1] = np.clip(img_f[:,:,1] * scale_g, 0, 255)
        img_f[:,:,2] = np.clip(img_f[:,:,2] * scale_r, 0, 255)
        cv2.imwrite(str(img_path), img_f.astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 100])
        print(f"    WB corrected: B/R {b_mean/r_mean:.2f}\u2192{scale_b/scale_r:.2f}  ({img_path.name})")

    if camera_mode == "dual_fisheye" or (sdk_stitch and sdk_stitch_bin.exists()):
        for scan_dir in sorted(session_path.glob("fusion_scan_*")):
            if not scan_dir.is_dir():
                continue
            erp_path = scan_dir / "equirect_dual_fisheye.jpg"
            if erp_path.exists():
                continue
            fisheye_jpg = next(scan_dir.glob("fisheye_*.jpg"), None)
            if fisheye_jpg is None and not (sdk_stitch and sdk_stitch_bin.exists()):
                continue
            if sdk_stitch and sdk_stitch_bin.exists():
                import json as _json
                _scan_centre = None
                _traj_file = scan_dir / "trajectory.json"
                if _traj_file.exists():
                    try:
                        _scan_centre = float(_json.loads(_traj_file.read_text()).get("scan_info", {}).get("capture_time", 0))
                    except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                        pass
                best_insp, best_dt = None, float("inf")
                # Search ALL .sdk_shot_* dirs and session-level .insp files for
                # the image whose capture_time is closest to this scan's centre.
                # Apply host→Livox offset since scan_centre is in Livox clock
                # but capture_time sidecars are in host clock.
                import calendar as _cal, datetime as _dt_mod
                _all_insps = {}  # path_str -> (host_clock_time, cam_idx_or_None)
                # From .sdk_shot_N directories
                for _shot_dir in sorted(session_path.glob('.sdk_shot_*')):
                    for _insp in sorted(_shot_dir.glob('*.insp')):
                        if _insp.stat().st_size < 100000:
                            continue
                        _ct_f = _shot_dir / (_insp.name + '.capture_time')
                        if _ct_f.exists():
                            try:
                                _ctp = _ct_f.read_text().strip().split()
                                _ci = int(_ctp[2]) if len(_ctp) >= 3 else None
                                _all_insps[str(_insp)] = (float(_ctp[0]), _ci)
                            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                                pass
                        else:
                            _parts = _insp.stem.split('_')
                            try:
                                _cam_dt = _dt_mod.datetime.strptime(_parts[1]+_parts[2], '%Y%m%d%H%M%S')
                                _all_insps[str(_insp)] = (float(_time_mod.mktime(_cam_dt.timetuple())), None)
                            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                                pass
                # From scan dirs (if previously promoted)
                for _sd in sorted(session_path.glob('fusion_scan_*')):
                    for _insp in sorted(_sd.glob('*.insp')):
                        if _insp.stat().st_size < 100000 or str(_insp) in _all_insps:
                            continue
                        _ct_f = _sd / (_insp.name + '.capture_time')
                        if _ct_f.exists():
                            try:
                                _ctp = _ct_f.read_text().strip().split()
                                _ci = int(_ctp[2]) if len(_ctp) >= 3 else None
                                _all_insps[str(_insp)] = (float(_ctp[0]), _ci)
                            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                                pass
                        else:
                            _parts = _insp.stem.split('_')
                            try:
                                _cam_dt = _dt_mod.datetime.strptime(_parts[1]+_parts[2], '%Y%m%d%H%M%S')
                                _all_insps[str(_insp)] = (float(_time_mod.mktime(_cam_dt.timetuple())), None)
                            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                                pass
                # Read this scan's cam_index for filtering
                _scan_cam_idx = None
                _cam_idx_f = scan_dir / '.cam_index'
                if _cam_idx_f.exists():
                    try:
                        _scan_cam_idx = int(_cam_idx_f.read_text().strip().split()[0])
                    except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                        pass
                # Match: scan_centre is in Livox clock, capture_time is in host clock
                # host_time = livox_time + host_to_livox_offset
                # When cam_idx is known, only consider .insp files from the same camera
                # to avoid batch-simultaneous shots stealing each other's .insp.
                _scan_centre_host = _scan_centre + _host_to_livox_offset if _scan_centre else None
                for _insp_path_str, (_ct_host, _insp_cam_idx) in _all_insps.items():
                    if _scan_cam_idx is not None and _insp_cam_idx is not None and _insp_cam_idx != _scan_cam_idx:
                        continue
                    _insp_p = Path(_insp_path_str)
                    _dt = abs(_ct_host - _scan_centre_host) if _scan_centre_host else 0.0
                    if _dt < best_dt:
                        best_dt, best_insp = _dt, _insp_p
                # If exactly one valid .insp is in this scan dir it was placed here
                # by the promotion logic and is correct regardless of capture_time
                # offset (which can lag bag_ts by several seconds on a full SD card).
                _insp_direct = [p for p in scan_dir.glob('*.insp') if p.stat().st_size > 100000]
                if len(_insp_direct) == 1:
                    best_insp, best_dt = _insp_direct[0], 0.0
                elif best_dt > (interval / 2.0 if interval else 1.5):
                    best_insp = None
                if best_insp is not None and best_insp.exists():
                    _stitch_cmd = [str(sdk_stitch_bin), str(best_insp), str(erp_path)]
                    if camera_mode == 'single_fisheye':
                        _stitch_cmd.append('--single')
                    _ai = os.environ.get('INSTA360_AI_STITCH', '0') == '1'
                    _model_dir = os.environ.get('INSTA360_MODEL_DIR', '')
                    if _ai and _model_dir:
                        _stitch_cmd += ['--ai', '--model-dir', _model_dir]
                    # Resolve per-slot ERP resolution from multi_camera.yaml so
                    # each camera stitches at its own native resolution rather
                    # than inheriting the primary camera's (session-level) dims.
                    _stitch_env = os.environ.copy()
                    try:
                        import sys as _sys_ch
                        _src_root = str(Path(__file__).resolve().parent.parent)
                        if _src_root not in _sys_ch.path:
                            _sys_ch.path.insert(0, _src_root)
                        from camera_hw import load_camera_profile, cam_index_for_scan
                        import yaml as _yaml2
                        _mc_path2 = str(Path(__file__).resolve().parents[1] / 'config' / 'multi_camera.yaml')
                        _slot_hw2 = None
                        if os.path.exists(_mc_path2):
                            _mc2 = _yaml2.safe_load(open(_mc_path2).read()) or {}
                            _ci2 = cam_index_for_scan(scan_dir)
                            _slot_hw2 = _mc2.get('cameras', {}).get(f'cam_{_ci2}', {}).get('camera_hw', '')
                        if _slot_hw2:
                            _prof2 = load_camera_profile(_slot_hw2)
                            _stitch_env['INSTA360_ERP_WIDTH']  = str(_prof2.get('erp_width',  5760))
                            _stitch_env['INSTA360_ERP_HEIGHT'] = str(_prof2.get('erp_height', 2880))
                            print(f"    stitch: cam_{_ci2} ({_slot_hw2}) "
                                  f"{_stitch_env['INSTA360_ERP_WIDTH']}x{_stitch_env['INSTA360_ERP_HEIGHT']}")
                            if _slot_hw2 == 'x3':
                                _stitch_cmd.append('--denoise')
                    except (OSError, ValueError, KeyError, TypeError, RuntimeError, ImportError) as _e:
                        pass  # fall back to inherited env
                    result = subprocess.run(
                        _stitch_cmd,
                        capture_output=True,
                        env=_stitch_env,
                    )
                    # Fallback: if SDK stitch failed, try Python fisheye-to-ERP
                    if result.returncode != 0 or not erp_path.exists():
                        _fisheye_script = Path(__file__).resolve().parents[1] / 'capture' / 'fisheye_to_erp.py'
                        if _fisheye_script.exists():
                            _fw = _stitch_env.get('INSTA360_ERP_WIDTH', '7680')
                            _fh = _stitch_env.get('INSTA360_ERP_HEIGHT', '3840')
                            _fb = subprocess.run(
                                [sys.executable, str(_fisheye_script),
                                 str(best_insp), str(erp_path), _fw, _fh],
                                capture_output=True, text=True
                            )
                            if _fb.returncode == 0:
                                print(f'  {_fb.stdout.strip()}')
                                result = type('R', (), {'returncode': 0})()
                    if result.returncode == 0 and erp_path.exists():
                        # Skip legacy WB correction in multi-camera sessions —
                        # color_normalize.py handles cross-camera matching properly.
                        # _wb_correct applies gray-world which can yellow X5 images.
                        if not any(session_path.glob('fusion_scan_*/.cam_index')):
                            _wb_correct(erp_path)
                        print(f"  \u2713 ERP saved: {erp_path} ({erp_path.stat().st_size // 1024}KB)  insp_dt={best_dt:.3f}s  scan={scan_dir.name}")
                        # Copy .insp and .capture_time into fusion_scan_NNN/ so the
                        # sync validator can find them after reconstruction.
                        _insp_dest = scan_dir / best_insp.name
                        if not _insp_dest.exists():
                            import shutil as _shu
                            _shu.copy2(str(best_insp), str(_insp_dest))
                        _ct_src = Path(str(best_insp) + '.capture_time')
                        _ct_dst = scan_dir / (best_insp.name + '.capture_time')
                        if _ct_src.exists() and not _ct_dst.exists():
                            import shutil as _shu
                            _shu.copy2(str(_ct_src), str(_ct_dst))
                        # Propagate cam_index from capture_time sidecar, preserving serial
                        _ct_for_cam = _ct_dst if _ct_dst.exists() else _ct_src
                        if _ct_for_cam.exists():
                            try:
                                _ctp = _ct_for_cam.read_text().strip().split()
                                if len(_ctp) >= 3:
                                    _ci_file = scan_dir / '.cam_index'
                                    _existing_serial = ''
                                    try:
                                        _ep = _ci_file.read_text().strip().split()
                                        _existing_serial = _ep[1] if len(_ep) >= 2 else ''
                                    except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                                        pass
                                    _entry = f"{_ctp[2]} {_existing_serial}" if _existing_serial else _ctp[2]
                                    _ci_file.write_text(_entry)
                            except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                                pass
                    else:
                        print(f"  \u26a0 SDK stitch failed for {scan_dir.name}")
                        if fisheye_jpg:
                            subprocess.run([sys.executable, str(pp / "fisheye_to_erp.py"), str(fisheye_jpg), str(erp_path), "--dual"], check=False)
                else:
                    print(f"  \u26a0 No .insp found for {scan_dir.name}")
                    if fisheye_jpg:
                        subprocess.run([sys.executable, str(pp / "fisheye_to_erp.py"), str(fisheye_jpg), str(erp_path), "--dual"], check=False)
            else:
                subprocess.run(
                    [sys.executable, str(pp / "fisheye_to_erp.py"), str(fisheye_jpg), str(erp_path), "--dual"],
                    check=False,
                )
        # Apply LiDAR mask to create _masked.png (removes scanner body + blank regions)
        # Read camera_hw from session_config.json if CAMERA_HW env var is not set
        _camera_hw = os.environ.get("CAMERA_HW", "")
        if not _camera_hw:
            _sess_cfg = session_path / "session_config.json"
            if _sess_cfg.exists():
                try:
                    import json as _j2
                    _camera_hw = _j2.loads(_sess_cfg.read_text()).get("camera_hw", "x5")
                except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                    _camera_hw = "x5"
            else:
                _camera_hw = "x5"
        # Apply per-camera color normalization before masking/coloring.
        # Only runs if color profiles exist (created by: color_normalize.py calibrate <session>)
        _color_norm = pp / "color_normalize.py"
        if _color_norm.exists() and any(session_path.glob('fusion_scan_*/.cam_index')):
            subprocess.run(
                [sys.executable, str(_color_norm), "normalize", str(session_path)],
                check=False,
            )
        subprocess.run(
            [sys.executable, str(pp / "regenerate_masked_images.py"), str(session_path),
             "--camera-mode", camera_mode, "--sdk-stitch",
             "--camera-hw", _camera_hw],
            check=False,
        )
        subprocess.run(
            [sys.executable, str(pp / "post_process_coloring.py"), str(session_path), "--use-exact"],
            check=False,
        )
    else:
        for scan_dir in sorted(session_path.glob("fusion_scan_*")):
            if not scan_dir.is_dir() or not sorted(scan_dir.glob("fisheye_*.jpg")):
                continue
            print(f"  Coloring {scan_dir.name}...")
            subprocess.run(
                [sys.executable, str(pp / "color_with_fisheye.py"), str(scan_dir)],
                check=False,
            )

    # Deferred LiDAR copy for OAK-1 scans that had no X5 match during promotion
    # (happens when OAK-1 shots were promoted before X5 scans were reconstructed).
    _deferred = getattr(reconstruct, '_oak1_lidar_deferred', [])
    if _deferred:
        import shutil as _shutil2
        print(f"  Retrying LiDAR copy for {len(_deferred)} deferred OAK-1 scans...")
        for _oak1_scan, _oak1_shutter_t in _deferred:
            _best_x5, _best_dt = None, float('inf')
            for _sd in sorted(session_path.glob('fusion_scan_*')):
                if _sd == _oak1_scan:
                    continue
                for _ct_f in sorted(_sd.glob('*.insp.capture_time')):
                    try:
                        _ct = float(_ct_f.read_text().strip().split()[0])
                        _dt = abs(_ct - _oak1_shutter_t)
                        if _dt < _best_dt:
                            _best_dt, _best_x5 = _dt, _sd
                    except (OSError, ValueError, KeyError, TypeError, struct.error, json.JSONDecodeError):
                        pass
                    break
            if _best_x5 is not None and _best_dt < 15.0:
                for _ply in list(_best_x5.glob('sensor_lidar*.ply')) + list(_best_x5.glob('world_lidar*.ply')):
                    _dst = _oak1_scan / _ply.name
                    if not _dst.exists():
                        _shutil2.copy2(str(_ply), str(_dst))
                print(f"    {_oak1_scan.name}: copied LiDAR from {_best_x5.name} (dt={_best_dt:.2f}s)")
            else:
                print(f"    {_oak1_scan.name}: no X5 match found (best_dt={_best_dt:.1f}s)")
        reconstruct._oak1_lidar_deferred = []

    return scan_count


# ---------------------------------------------------------------------------

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session_dir", help="Path to the session directory (contains rosbag_*)")
    parser.add_argument("--interval", type=float, default=3.0,
                        help="Seconds between scan centres (default: 3.0)")
    parser.add_argument("--lidar-window", type=float, default=2.0,
                        help="LiDAR accumulation window in seconds (default: 2.0)")
    parser.add_argument("--camera-mode", default="single_fisheye",
                        choices=["dual_fisheye", "single_fisheye"])
    parser.add_argument("--max-gyro", type=float, default=0.3,
                        help="Max gyro magnitude (rad/s) to accept a scan centre (default: 0.3)")
    parser.add_argument("--trim-ends", type=int, default=2,
                        help="Scans to drop from each end for SLAM startup/shutdown (default: 2)")
    parser.add_argument("--sdk-stitch", action="store_true",
                        help="Use .insp capture times as scan centres (SDK stitch continuous mode)")
    parser.add_argument("--single-bag", default=None,
                        help="Process a single bag dir (used internally for parallel stationary mode)")
    args = parser.parse_args()

    try:
        _safe_data(args.session_dir)
    except ValueError as e:
        print(f"Error: {e}")
        sys.exit(1)

    if args.single_bag:
        # Worker mode: process one bag and exit
        session_path = Path(args.session_dir).resolve()
        bag_dir = Path(args.single_bag).resolve()
        ok = _reconstruct_one_bag(session_path, bag_dir, args.camera_mode, args.lidar_window)
        sys.exit(0 if ok else 1)

    reconstruct(args.session_dir, args.interval, args.lidar_window, args.camera_mode, args.max_gyro, args.trim_ends, args.sdk_stitch)
