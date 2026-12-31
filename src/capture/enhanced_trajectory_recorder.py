#!/usr/bin/env python3

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Orion. All rights reserved.
#
# Description: ROS2 node that records odometry poses to a trajectory.json file throughout a scan session. Writes a trigger entry at each scan capture time for use in post-processing alignment.

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import json
import yaml
import numpy as np
from datetime import datetime
import os
from pathlib import Path
from scipy.spatial.transform import Rotation, Slerp
try:
    from tf2_ros import Buffer, TransformListener
    _TF2_AVAILABLE = True
except ImportError:
    _TF2_AVAILABLE = False

_ALLOWED_DATA = Path.home().resolve() / 'atlas_ws' / 'data'


def _safe_data(p) -> Path:
    resolved = Path(p).resolve()
    if not resolved.is_relative_to(_ALLOWED_DATA):
        raise ValueError(f"Path '{resolved}' is outside allowed root '{_ALLOWED_DATA}'")
    return resolved

CALIB_PATH = Path.home() / 'atlas_ws/src/atlas-scanner/src/config/fusion_calibration.yaml'

def _load_camera_lidar_transform(cam_index=None):
    """Load T_camera_lidar from fusion_calibration.yaml and return T_lidar_camera (4x4).

    Always applies manual_*_adjustment so tune_calibration.py tweaks affect
    trajectory recording.
    """
    sys_path = Path.home() / 'atlas_ws/src/atlas-scanner/src'
    sys.path.insert(0, str(sys_path))
    try:
        from camera_hw import load_calibration_transform, camera_hw_for_session
        hw = 'x5'  # default
        T_camera_lidar, _ = load_calibration_transform(hw, cam_index)
        return np.linalg.inv(T_camera_lidar)
    except (ImportError, OSError, Exception):
        pass
    # Fallback: read CALIB_PATH directly
    with open(CALIB_PATH) as f:
        calib = yaml.safe_load(f)
    roll  = calib['roll_offset']  + calib.get('manual_roll_adjustment',  0.0)
    pitch = calib['pitch_offset'] + calib.get('manual_pitch_adjustment', 0.0)
    yaw   = calib['yaw_offset']   + calib.get('manual_yaw_adjustment',   0.0)
    tx = calib['x_offset']
    ty = calib['y_offset']
    tz = calib['z_offset']
    T_camera_lidar = np.eye(4)
    T_camera_lidar[:3, :3] = Rotation.from_euler('xyz', [roll, pitch, yaw]).as_matrix()
    T_camera_lidar[:3, 3] = [tx, ty, tz]
    return np.linalg.inv(T_camera_lidar)

class EnhancedTrajectoryRecorder(Node):
    def __init__(self, output_dir):
        super().__init__('enhanced_trajectory_recorder')
        
        self.output_dir = output_dir
        self.trajectory = []
        self.start_time = None
        self.first_pose = None  # Store first pose as reference origin
        self.recording_started = True
        self._last_pose_t = None   # for velocity divergence detection
        self._last_pose_xyz = None
        self._diverged = False     # set True once divergence detected, stays True
        
        # Load camera-lidar transform from calibration file
        try:
            self._T_lidar_camera = _load_camera_lidar_transform()
            t = self._T_lidar_camera[:3, 3]
            self.camera_lidar_transform = {
                'translation': {'x': float(t[0]), 'y': float(t[1]), 'z': float(t[2])},
                'source': str(CALIB_PATH)
            }
            self.get_logger().info(f'Loaded camera-lidar calibration from {CALIB_PATH}')
        except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as e:
            self.get_logger().warn(f'Failed to load calibration ({e}), using identity')
            self._T_lidar_camera = np.eye(4)
            self.camera_lidar_transform = {'translation': {'x': 0.0, 'y': 0.0, 'z': 0.0}}
        
        self.subscription = self.create_subscription(
            Odometry,
            '/rko_lio/odometry',
            self.odometry_callback,
            10)
        
        # TF listener for map->odom correction from rko_slam loop closure
        self._tf_map_odom = np.eye(4)  # identity until rko_slam publishes
        if _TF2_AVAILABLE:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self.create_timer(0.5, self._update_map_odom_tf)
        
        # Timer to check for save requests
        self.timer = self.create_timer(0.1, self.check_save_requests)
        
        self.get_logger().info(f'Enhanced trajectory recording ready. Output: {output_dir}')
        self.get_logger().info('Recording trajectory data immediately...')
    
    def _update_map_odom_tf(self):
        """Poll TF for the map->odom transform published by rko_slam.
        Stored as a 4x4 matrix and applied on top of odom poses when saving.
        Falls back to identity (no correction) if rko_slam is not running."""
        if not _TF2_AVAILABLE:
            return
        try:
            tf = self._tf_buffer.lookup_transform('map', 'odom',
                rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.1))
            t = tf.transform.translation
            r = tf.transform.rotation
            T = np.eye(4)
            T[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
            T[:3, 3] = [t.x, t.y, t.z]
            if not np.allclose(T, self._tf_map_odom):
                self._tf_map_odom = T
                self.get_logger().info(
                    f'Loop closure correction updated: t=[{t.x:.3f},{t.y:.3f},{t.z:.3f}]')
        except Exception:
            pass  # rko_slam not running or map frame not yet published

    def _apply_map_correction(self, lidar_pose: dict) -> dict:
        """Apply map->odom TF to an odom-frame lidar_pose, returning map-frame pose.
        If rko_slam has not published a correction, returns the pose unchanged."""
        if np.allclose(self._tf_map_odom, np.eye(4)):
            return lidar_pose  # no correction available
        p = lidar_pose['position']
        o = lidar_pose['orientation']
        T_odom = np.eye(4)
        T_odom[:3, :3] = Rotation.from_quat([o['x'], o['y'], o['z'], o['w']]).as_matrix()
        T_odom[:3, 3] = [p['x'], p['y'], p['z']]
        T_map = self._tf_map_odom @ T_odom
        t = T_map[:3, 3]
        q = Rotation.from_matrix(T_map[:3, :3]).as_quat()
        return {
            'position': {'x': float(t[0]), 'y': float(t[1]), 'z': float(t[2])},
            'orientation': {'x': float(q[0]), 'y': float(q[1]),
                            'z': float(q[2]), 'w': float(q[3])},
        }

    def calculate_camera_pose(self, lidar_pose):
        """Calculate camera pose from LiDAR pose using calibrated T_lidar_camera."""
        pos = lidar_pose['position']
        ori = lidar_pose['orientation']
        
        q = np.array([ori['x'], ori['y'], ori['z'], ori['w']])
        q /= np.linalg.norm(q)
        R_lidar = Rotation.from_quat(q).as_matrix()
        
        # T_world_camera = T_world_lidar @ T_lidar_camera
        T_world_lidar = np.eye(4)
        T_world_lidar[:3, :3] = R_lidar
        T_world_lidar[:3, 3] = [pos['x'], pos['y'], pos['z']]
        
        T_world_camera = T_world_lidar @ self._T_lidar_camera
        
        cam_pos = T_world_camera[:3, 3]
        cam_quat = Rotation.from_matrix(T_world_camera[:3, :3]).as_quat()  # [x,y,z,w]
        
        return {
            'position': {'x': float(cam_pos[0]), 'y': float(cam_pos[1]), 'z': float(cam_pos[2])},
            'orientation': {'x': float(cam_quat[0]), 'y': float(cam_quat[1]),
                            'z': float(cam_quat[2]), 'w': float(cam_quat[3])}
        }
    
    def odometry_callback(self, msg):
        # Only start recording when first scan is requested
        if not self.recording_started:
            return
            
        if self.start_time is None:
            self.start_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.get_logger().info('Started trajectory recording with first scan')
        
        # Extract pose components
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        
        # Store LiDAR pose
        lidar_pose = {
            'position': {'x': pos.x, 'y': pos.y, 'z': pos.z},
            'orientation': {'x': ori.x, 'y': ori.y, 'z': ori.z, 'w': ori.w}
        }

        # Velocity-based divergence detection.
        # RKO-LIO publishes at ~20 Hz. A jump > 1.5 m between consecutive
        # messages (= 30 m/s) is physically impossible and indicates divergence.
        # Z jumps > 2 m/step are also a strong divergence signal outdoors.
        _now_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        _xyz = (pos.x, pos.y, pos.z)
        if self._last_pose_xyz is not None and self._last_pose_t is not None:
            _dt = _now_t - self._last_pose_t
            if 0 < _dt < 1.0:  # only check consecutive messages
                import math
                _dx = pos.x - self._last_pose_xyz[0]
                _dy = pos.y - self._last_pose_xyz[1]
                _dz = pos.z - self._last_pose_xyz[2]
                _dist = math.sqrt(_dx*_dx + _dy*_dy + _dz*_dz)
                _vel = _dist / _dt
                if (_vel > 30.0 or abs(_dz) > 2.0) and not self._diverged:
                    self._diverged = True
                    self.get_logger().error(
                        f'LIO DIVERGENCE DETECTED: vel={_vel:.1f} m/s dz={_dz:.2f} m '
                        f'at t={_now_t:.1f}s — writing .lio_diverged sentinel')
                    try:
                        sentinel = os.path.join(self.output_dir, '.lio_diverged')
                        with open(sentinel, 'w') as _f:
                            _f.write(f'{_now_t:.3f} vel={_vel:.1f} dz={_dz:.2f}')
                    except OSError:
                        pass
        self._last_pose_t = _now_t
        self._last_pose_xyz = _xyz
        
        # Calculate camera pose
        camera_pose = self.calculate_camera_pose(lidar_pose)
        
        # Convert quaternion to rotation matrix for CloudCompare
        x, y, z, w = ori.x, ori.y, ori.z, ori.w
        
        # ROS to CloudCompare transformation matrix (4x4)
        R_ros = np.array([
            [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
            [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
            [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]
        ])
        
        # Transform from ROS to CloudCompare coordinates
        T_ros_to_cc = np.array([
            [0, 1, 0, 0],  # ROS Y -> CC X
            [1, 0, 0, 0],  # ROS X -> CC Y  
            [0, 0, 1, 0],  # ROS Z -> CC Z
            [0, 0, 0, 1]
        ])
        
        # Create ROS pose matrix
        T_ros = np.eye(4)
        T_ros[0:3, 0:3] = R_ros
        T_ros[0:3, 3] = [pos.x, pos.y, pos.z]

        _pos_norm = (pos.x**2 + pos.y**2 + pos.z**2) ** 0.5

        # Store first pose as reference origin — but only once SLAM has produced
        # a non-zero pose. RKO-LIO publishes (0,0,0) for the first few seconds
        # while the map is being built; using that as first_pose causes all
        # subsequent relative poses to be wrong.
        if self.first_pose is None and _pos_norm > 0.05:
            self.first_pose = T_ros.copy()
            self.get_logger().info(f'First valid pose set (pos_norm={_pos_norm:.3f}m)')
        elif self.first_pose is None:
            # SLAM not yet converged — skip this message, don't record to trajectory
            return
        
        # Calculate relative pose from first scan
        T_relative = np.linalg.inv(self.first_pose) @ T_ros
        
        # Transform to CloudCompare coordinates (relative to first pose)
        T_cc_relative = T_ros_to_cc @ T_relative @ np.linalg.inv(T_ros_to_cc)
        
        # Also keep absolute pose for reference
        T_cc_absolute = T_ros_to_cc @ T_ros @ np.linalg.inv(T_ros_to_cc)
        
        # Convert matrices to space-separated strings
        matrix_str_relative = ' '.join([' '.join([f'{val:.6f}' for val in row]) for row in T_cc_relative])
        matrix_str_absolute = ' '.join([' '.join([f'{val:.6f}' for val in row]) for row in T_cc_absolute])
        
        # Store pose data with both LiDAR and camera poses
        pose_data = {
            'timestamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            'relative_time': (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9) - self.start_time,
            'lidar_pose': lidar_pose,
            'camera_pose': camera_pose,
            'position': lidar_pose['position'],  # Keep for backward compatibility
            'orientation': lidar_pose['orientation'],  # Keep for backward compatibility
            'transformation_matrix_cloudcompare': matrix_str_relative,
            'transformation_matrix_cloudcompare_absolute': matrix_str_absolute
        }
        
        self.trajectory.append(pose_data)
    
    def check_save_requests(self):
        """Check for trajectory save requests via trigger files"""
        try:
            for filename in os.listdir(self.output_dir):
                if filename.startswith('.save_trajectory_'):
                    trigger_file = os.path.join(self.output_dir, filename)
                    
                    try:
                        with open(trigger_file, 'r') as f:
                            request_data = json.load(f)
                        
                        scan_name = request_data['scan_name']
                        scan_dir = request_data['scan_dir']
                        
                        capture_time = request_data.get('capture_time') or request_data.get('scan_request_time')
                        current_pose_snapshot = self.get_pose_at_time(capture_time)
                        if current_pose_snapshot:
                            # Save trajectory for this scan with current pose
                            if self.save_scan_trajectory_to_dir(scan_name, scan_dir, current_pose_snapshot, capture_time):
                                self.get_logger().info(f'Saved trajectory for {scan_name} to {scan_dir}')
                            else:
                                self.get_logger().error(f'Failed to save trajectory for {scan_name}')
                        else:
                            self.get_logger().error(f'No current pose available for {scan_name}')
                        
                        # Remove trigger file
                        os.remove(trigger_file)
                        
                    except (OSError, json.JSONDecodeError, KeyError, TypeError) as e:
                        self.get_logger().error(f'Error processing trigger file {filename}: {e}')
                        try:
                            os.remove(trigger_file)
                        except OSError:
                            pass
        except FileNotFoundError:
            pass  # Directory doesn't exist yet
        except PermissionError as e:
            self.get_logger().warn(f'Permission error scanning trigger directory: {e}')
    
    def get_pose_at_time(self, capture_time=None):
        """Interpolate pose at capture_time using SLERP/lerp. Falls back to nearest."""
        if not self.trajectory:
            self.get_logger().error(
                'No odometry received - is /rko_lio/odometry publishing? '
                'Check RKO-LIO logs at /tmp/rko_lio.log')
            return None
        if capture_time is None:
            return self.trajectory[-1].copy()

        times = np.array([p['timestamp'] for p in self.trajectory])
        idx = np.searchsorted(times, capture_time)

        if idx == 0 or idx >= len(self.trajectory):
            return self.trajectory[max(0, idx - 1)].copy()

        p0, p1 = self.trajectory[idx - 1], self.trajectory[idx]
        t0, t1 = times[idx - 1], times[idx]
        dt = t1 - t0
        if dt < 1e-9:
            return p0.copy()
        alpha = (capture_time - t0) / dt

        pos0 = np.array([p0['position']['x'], p0['position']['y'], p0['position']['z']])
        pos1 = np.array([p1['position']['x'], p1['position']['y'], p1['position']['z']])
        t_interp = pos0 + alpha * (pos1 - pos0)

        q0 = [p0['orientation']['x'], p0['orientation']['y'],
              p0['orientation']['z'], p0['orientation']['w']]
        q1 = [p1['orientation']['x'], p1['orientation']['y'],
              p1['orientation']['z'], p1['orientation']['w']]
        r_interp = Slerp([0.0, 1.0], Rotation.from_quat([q0, q1]))(alpha)
        q_interp = r_interp.as_quat()  # [x,y,z,w]

        interp_lidar_pose = {
            'position': {'x': float(t_interp[0]), 'y': float(t_interp[1]), 'z': float(t_interp[2])},
            'orientation': {'x': float(q_interp[0]), 'y': float(q_interp[1]),
                            'z': float(q_interp[2]), 'w': float(q_interp[3])},
        }

        result = p0.copy()
        result['timestamp'] = capture_time
        result['relative_time'] = capture_time - (self.start_time or capture_time)
        result['position'] = interp_lidar_pose['position']
        result['orientation'] = interp_lidar_pose['orientation']
        result['lidar_pose'] = interp_lidar_pose
        result['camera_pose'] = self.calculate_camera_pose(interp_lidar_pose)
        # Apply map->odom loop closure correction if rko_slam is running
        corrected = self._apply_map_correction(interp_lidar_pose)
        result['lidar_pose'] = corrected
        result['position'] = corrected['position']
        result['orientation'] = corrected['orientation']
        result['camera_pose'] = self.calculate_camera_pose(corrected)
        self.get_logger().info(f'Interpolated pose at t={capture_time:.3f} (alpha={alpha:.3f})')
        return result
    
    def save_scan_trajectory_to_dir(self, scan_name, scan_dir, pose_snapshot, capture_time=None):
        """Save trajectory data for a specific scan to its directory"""
        if not pose_snapshot:
            return False
        
        # Get current timestamp for this specific scan
        scan_timestamp = datetime.now().isoformat()
        scan_request_time = self.get_clock().now().nanoseconds / 1e9
        
        scan_data = {
            'scan_info': {
                'name': scan_name,
                'timestamp': scan_timestamp,
                'capture_time': capture_time,
                'scan_request_time': scan_request_time,
                'scan_pose_time': pose_snapshot['timestamp'],
                'lio_diverged': self._diverged,
            },
            'coordinate_system': {
                'standard': 'ROS_REP_103',
                'frame': 'map' if not np.allclose(self._tf_map_odom, np.eye(4)) else 'odom',
                'loop_closure_applied': not np.allclose(self._tf_map_odom, np.eye(4)),
                'convention': 'X_forward_Y_left_Z_up',
                'units': {'position': 'meters', 'orientation': 'quaternion_xyzw'}
            },
            'current_pose': {
                'timestamp': pose_snapshot['timestamp'],
                'relative_time': pose_snapshot['relative_time'],
                'lidar_pose': pose_snapshot['lidar_pose'].copy(),
                'camera_pose': pose_snapshot['camera_pose'].copy(),
                'position': pose_snapshot['position'].copy(),  # LiDAR position for compatibility
                'orientation': pose_snapshot['orientation'].copy(),  # LiDAR orientation for compatibility
                'transformation_matrix_cloudcompare': pose_snapshot.get('transformation_matrix_cloudcompare', None),
                'transformation_matrix_cloudcompare_absolute': pose_snapshot.get('transformation_matrix_cloudcompare_absolute', None)
            },
            'calibration': {
                'camera_lidar_transform': self.camera_lidar_transform
            },
            'trajectory_summary': {
                'total_poses': len(self.trajectory),
                'start_time': self.start_time,
                'current_time': pose_snapshot['timestamp'],
                'duration': pose_snapshot['relative_time'],
                'distance_traveled': self.calculate_distance_traveled()
            },
            'full_trajectory': [pose.copy() for pose in self.trajectory]
        }
        
        # Save trajectory only to the individual scan directory
        try:
            safe_scan_dir = _safe_data(scan_dir)
        except ValueError as e:
            self.get_logger().error(f'Unsafe scan_dir rejected: {e}')
            return False
        scan_file = safe_scan_dir / 'trajectory.json'
        try:
            with open(scan_file, 'w') as f:
                json.dump(scan_data, f, indent=2)
            self.get_logger().info(f'Saved enhanced trajectory for {scan_name} to {scan_file}: {len(self.trajectory)} poses')
            return True
        except OSError as e:
            self.get_logger().error(f'Failed to save trajectory: {e}')
            return False
    
    def calculate_distance_traveled(self):
        """Calculate total distance traveled"""
        if len(self.trajectory) < 2:
            return 0.0
        
        total_distance = 0.0
        for i in range(1, len(self.trajectory)):
            prev_pos = self.trajectory[i-1]['position']
            curr_pos = self.trajectory[i]['position']
            
            dx = curr_pos['x'] - prev_pos['x']
            dy = curr_pos['y'] - prev_pos['y']
            dz = curr_pos['z'] - prev_pos['z']
            
            total_distance += np.sqrt(dx*dx + dy*dy + dz*dz)
        
        return total_distance

if __name__ == '__main__':
    import sys
    if len(sys.argv) != 2:
        print("Usage: python3 enhanced_trajectory_recorder.py <output_dir>")
        sys.exit(1)
    
    output_dir = sys.argv[1]
    os.makedirs(output_dir, exist_ok=True)
    
    rclpy.init()
    recorder = EnhancedTrajectoryRecorder(output_dir)
    
    try:
        rclpy.spin(recorder)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        recorder.destroy_node()
        try:
            rclpy.shutdown()
        except rclpy.exceptions.InvalidHandle:
            pass
        except (RuntimeError, rclpy.exceptions.InvalidHandle) as e:
            print(f'Warning: unexpected error during rclpy shutdown: {e}')