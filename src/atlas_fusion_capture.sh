#!/bin/bash

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Orion. All rights reserved.
#
# Description: Headless launcher for the ATLAS system. Sources the ROS2 workspace and runs
# atlas_fusion_capture.sh directly without a GUI, logging all output to the session directory.

# ATLAS Fusion Capture Script
# CAMERA_MODE: dual_fisheye | single_fisheye
# CAPTURE_MODE: stationary | continuous

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_WS_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd)"

# ─── User Configuration ────────────────────────────────────────────────────────
CAMERA_MODE="single_fisheye"        # dual_fisheye | single_fisheye
CAPTURE_MODE="stationary"         # stationary | continuous
CONTINUOUS_INTERVAL=3             # seconds to move between batch captures (continuous mode)
                                  # All cameras fire simultaneously, then you have this many
                                  # seconds to move before the next batch fires.
                                  # Capture time per batch: ~9s (slowest camera = OneX2 ~8-9s)
                                  # Total cycle: ~9s capture + CONTINUOUS_INTERVAL move window
STATIONARY_WAIT=false             # stationary only: wait 3s before starting rosbag (allows scanner to settle)
CAMERA_HW="x5"                    # Camera hardware model: onex2 | x5 | x3 | oak1    
NUM_CAMERAS=0                     # 0 = auto-detect all connected cameras (up to 3)
SCENE_MODE="indoor"               # indoor | outdoor — adjusts EV bias for ambient light level
                                  # 1-3 = use exactly N cameras

CLEAN_POINTCLOUD=false             # statistical outlier removal on merged cloud
DOWNSAMPLE_VOXEL_SIZE=0.03        # Merged point cloud voxel downsample in metres (0 = skip)
COLMAP_LIDAR_VOXEL_SIZE=0.05      # LiDAR downsample before COLMAP merge in metres (0 = skip)
FILTER_BLURRY_FRAMES=true         # remove bottom 20% of scans by sharpness before merge/ICP/COLMAP
CALIBRATE_RIG=false               # run calibrate_rig.py after COLMAP export to correct extrinsic error
COLMAP_BUNDLE_ADJUSTMENT=false    # refine COLMAP poses with rig-aware bundle adjustment (runs full SfM, slower)
USE_AI_STITCH=false                # use AIFLOW stitching (better seam quality, requires model); false = OPTFLOW (best seam quality, no model needed)

# Allow CLI overrides: atlas_fusion_capture.sh [--camera dual_fisheye|single_fisheye] [--capture stationary|continuous]
while [[ $# -gt 0 ]]; do
    case $1 in
        --camera) CAMERA_MODE="$2"; shift 2 ;;
        --capture) CAPTURE_MODE="$2"; shift 2 ;;
        --interval) CONTINUOUS_INTERVAL="$2"; shift 2 ;;
        --scene) SCENE_MODE="$2"; shift 2 ;;
        --bag-only) BAG_ONLY=true; shift ;;
        --no-sync-benchmark) RUN_SYNC_BENCHMARK=false; shift ;;
        --stationary-wait) STATIONARY_WAIT=true; shift ;;
        --no-stationary-wait) STATIONARY_WAIT=false; shift ;;
        --icp) ENABLE_ICP_ALIGNMENT=true; shift ;;
        --no-icp) ENABLE_ICP_ALIGNMENT=false; shift ;;
        --colmap) EXPORT_COLMAP=true; shift ;;
        --no-colmap) EXPORT_COLMAP=false; shift ;;
        --calibrate-rig) CALIBRATE_RIG=true; shift ;;
        --no-calibrate-rig) CALIBRATE_RIG=false; shift ;;
        --calibrate-rig-write-calib) CALIBRATE_RIG_WRITE_CALIB=true; shift ;;
        --bundle-adjustment) COLMAP_BUNDLE_ADJUSTMENT=true; shift ;;
        --no-bundle-adjustment) COLMAP_BUNDLE_ADJUSTMENT=false; shift ;;
        --sfm) COLMAP_SFM=true; shift ;;
        --no-sfm) COLMAP_SFM=false; shift ;;
        --lidar-voxel-size) COLMAP_LIDAR_VOXEL_SIZE="$2"; shift 2 ;;
        --camera-hw) CAMERA_HW="$2"; shift 2 ;;
        --num-cameras) NUM_CAMERAS="$2"; shift 2 ;;
        *) shift ;;
    esac
done
RUN_SYNC_BENCHMARK=true

ENABLE_POST_PROCESSING_BAGS=false
SKIP_LIVE_FUSION=true
AUTO_CREATE_COLORED=true

# ─── Camera hardware model config ─────────────────────────────────────────────
_CAM_MODEL_DIR="$SCRIPT_DIR/config/camera_models"
_CAM_CALIB_DIR="$SCRIPT_DIR/config/calibrations"
_VALID_HW="onex2 x3 x5 oak1"
if ! echo "$_VALID_HW" | grep -qw "$CAMERA_HW"; then
    echo "⚠ Unknown CAMERA_HW='$CAMERA_HW', defaulting to onex2"
    CAMERA_HW="onex2"
fi

# Load ERP resolution and mask filenames from camera model YAML
_hw_yaml="$_CAM_MODEL_DIR/${CAMERA_HW}.yaml"
if [ -f "$_hw_yaml" ]; then
    INSTA360_ERP_WIDTH=$(HW_YAML="$_hw_yaml" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['HW_YAML'])); print(d.get('erp_width',5760))")
    INSTA360_ERP_HEIGHT=$(HW_YAML="$_hw_yaml" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['HW_YAML'])); print(d.get('erp_height',2880))")
    _LIDAR_MASK_DUAL=$(HW_YAML="$_hw_yaml" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['HW_YAML'])); print(d.get('lidar_mask_dual','onex2/lidar_mask_dual_sdk.png'))")
    _LIDAR_MASK_SINGLE=$(HW_YAML="$_hw_yaml" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['HW_YAML'])); print(d.get('lidar_mask_single','onex2/lidar_mask_single.png'))")
    _HW_DISPLAY=$(HW_YAML="$_hw_yaml" CAMERA_HW="$CAMERA_HW" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['HW_YAML'])); print(d.get('display_name',os.environ['CAMERA_HW']))")
    INSTA360_PHOTO_SIZE=$(HW_YAML="$_hw_yaml" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['HW_YAML'])); v=d.get('photo_size_enum'); print(v if v is not None else '')")
    INSTA360_WB=$(HW_YAML="$_hw_yaml" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['HW_YAML'])); v=d.get('white_balance'); print(v if v is not None else '')")
    INSTA360_EXPOSURE_MODE=$(HW_YAML="$_hw_yaml" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['HW_YAML'])); v=d.get('exposure_mode'); print(v if v is not None else '')")
else
    echo "⚠ No camera model config at $_hw_yaml — using defaults"
    INSTA360_ERP_WIDTH=5760
    INSTA360_ERP_HEIGHT=2880
    _LIDAR_MASK_DUAL="onex2/lidar_mask_dual_sdk.png"
    _LIDAR_MASK_SINGLE="onex2/lidar_mask_single.png"
    _HW_DISPLAY="$CAMERA_HW"
fi
export INSTA360_ERP_WIDTH INSTA360_ERP_HEIGHT
# Build per-slot photo sizes and sub-modes from multi_camera.yaml.
# Always done when multi_camera.yaml exists — the SDK ignores settings
# for cameras that aren't connected.
if [ -f "$SCRIPT_DIR/config/multi_camera.yaml" ]; then
    _atlas_tmp=$(mktemp)
    _cam_photo_sizes=$(ATLAS_SRC="$SCRIPT_DIR" python3 -c "
import yaml, pathlib, os
src = os.environ['ATLAS_SRC']
d = yaml.safe_load(open(src + '/config/multi_camera.yaml'))
cams = d.get('cameras', {})
sizes = []; sizes_hdr = []; sub_modes = []; ev_biases_hdr = []
for i in range(3):
    c = cams.get(f'cam_{i}', {})
    hw = c.get('camera_hw', '')
    if not hw: break
    hw_yaml = pathlib.Path(src) / 'config' / 'camera_models' / f'{hw}.yaml'
    ps = -1
    ps_hdr = -1
    if hw_yaml.exists():
        hd = yaml.safe_load(hw_yaml.read_text())
        v = hd.get('photo_size_enum')
        if v is not None: ps = int(v)
        vh = hd.get('photo_size_enum_hdr')
        if vh is not None: ps_hdr = int(vh)
        vev = hd.get('ev_bias_hdr')
        if vev is not None: ev_biases_hdr.append(str(int(vev)))
        else: ev_biases_hdr.append('0')
    else:
        ev_biases_hdr.append('0')
    sizes.append(str(ps))
    sizes_hdr.append(str(ps_hdr))
    sub_modes.append(str(c.get('photo_sub_mode', 0)))
print(','.join(sizes))
import sys; print(','.join(sub_modes), file=sys.stderr); print(','.join(sizes_hdr), file=sys.stderr); print(','.join(ev_biases_hdr), file=sys.stderr)
" 2>"$_atlas_tmp")
    _cam_sub_modes=$(sed -n '1p' "$_atlas_tmp" 2>/dev/null)
    _cam_photo_sizes_hdr=$(sed -n '2p' "$_atlas_tmp" 2>/dev/null)
    _cam_ev_biases_hdr=$(sed -n '3p' "$_atlas_tmp" 2>/dev/null)
    rm -f "$_atlas_tmp"
    [ -n "$_cam_photo_sizes" ] && export INSTA360_CAMERA_PHOTO_SIZES="$_cam_photo_sizes"
    [ -n "$_cam_sub_modes" ] && export INSTA360_CAMERA_PHOTO_SUB_MODES="$_cam_sub_modes"
    [ -n "$_cam_photo_sizes_hdr" ] && export INSTA360_CAMERA_PHOTO_SIZES_HDR="$_cam_photo_sizes_hdr"
    [ -n "$_cam_ev_biases_hdr" ] && export INSTA360_CAMERA_EV_BIASES_HDR="$_cam_ev_biases_hdr"
    echo "Camera photo sizes: $_cam_photo_sizes  hdr_sizes: $_cam_photo_sizes_hdr  sub_modes: $_cam_sub_modes  ev_biases_hdr: $_cam_ev_biases_hdr"
fi
# In single-camera mode, disable HDR for X3 — HDR produces a single processed
# JPEG that the SDK stitcher cannot stitch (ErrorCode:11). HDR is only useful
# when paired with X5 to compensate for the sensor difference.
_detected_cams_early=$(lsusb -d 2e1a: 2>/dev/null | wc -l)
if [ "${_detected_cams_early:-1}" -le 1 ] && [ "$CAMERA_HW" = "x3" ]; then
    # Override the full sub_modes string to all zeros so every slot gets
    # sub_mode=0 regardless of what multi_camera.yaml says for cam_1.
    export INSTA360_CAMERA_PHOTO_SUB_MODES="0,0,0"
    export INSTA360_CAMERA_EV_BIASES_HDR="0,0,0"
    echo "X3 single-camera mode: HDR disabled (sub_mode forced to 0)"
fi
if [ "${NUM_CAMERAS:-0}" -le 1 ] 2>/dev/null && [ "${_detected_cams_early:-0}" -le 1 ] 2>/dev/null; then
    [ -n "$INSTA360_PHOTO_SIZE" ] && export INSTA360_PHOTO_SIZE_DEFAULT="$INSTA360_PHOTO_SIZE"
fi
[ -n "$INSTA360_WB" ] && export INSTA360_WB
[ -n "$INSTA360_EXPOSURE_MODE" ] && export INSTA360_EXPOSURE="$INSTA360_EXPOSURE_MODE"
[ "$USE_AI_STITCH" = "true" ] && export INSTA360_AI_STITCH=1 INSTA360_MODEL_DIR="$SCRIPT_DIR/capture/sdk/models"

# ─── Multi-camera shared settings override ─────────────────────────────────────
# When multiple cameras are detected, load shared settings from
# multi_camera.yaml to ensure all cameras use identical exposure/WB regardless
# of their individual camera_models/*.yaml defaults (e.g. X5 + X3 mixed).
_MULTI_CAM_YAML="$SCRIPT_DIR/config/multi_camera.yaml"
if [ -f "$_MULTI_CAM_YAML" ]; then
    _mc_exposure=$(MC_YAML="$_MULTI_CAM_YAML" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['MC_YAML'])); s=d.get('settings',{}); v=s.get('exposure_mode'); print(v if v is not None else '')" 2>/dev/null)
    _mc_wb=$(MC_YAML="$_MULTI_CAM_YAML" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['MC_YAML'])); s=d.get('settings',{}); v=s.get('white_balance'); print(v if v is not None else '')" 2>/dev/null)
    _mc_ev=$(MC_YAML="$_MULTI_CAM_YAML" python3 -c "import yaml,os; d=yaml.safe_load(open(os.environ['MC_YAML'])); s=d.get('settings',{}); v=s.get('ev_bias'); print(v if v is not None else '')" 2>/dev/null)
    _detected_cams=$(lsusb -d 2e1a: 2>/dev/null | wc -l)
    _effective_cams=${NUM_CAMERAS:-$_detected_cams}
    if [ "${_effective_cams:-1}" -gt 1 ]; then
        [ -n "$_mc_exposure" ] && export INSTA360_EXPOSURE="$_mc_exposure"
        [ -n "$_mc_wb" ] && export INSTA360_WB="$_mc_wb"
        [ -n "$_mc_ev" ] && export INSTA360_EV_BIAS="$_mc_ev"
        echo "Multi-camera: shared settings applied (exposure=$_mc_exposure wb=$_mc_wb ev=$_mc_ev)"
    fi
fi

# ─── Scene mode EV adjustment ─────────────────────────────────────────────────
# Outdoor scenes are much brighter than indoor — reduce EV bias to avoid
# overexposure on all Insta360 cameras. OAK-1 EV is handled in oak1_capture.py.
if [ "${SCENE_MODE:-indoor}" = "outdoor" ]; then
    export INSTA360_EV_BIAS="-2"
    echo "Scene mode: outdoor (EV bias=-2 applied to all Insta360 cameras)"
else
    echo "Scene mode: indoor"
fi

_SDK_BIN="$SCRIPT_DIR/capture/sdk/build"

# Point all tools at the per-model calibration file.
# For multi-camera sessions the active fusion_calibration.yaml is not used
# for coloring (each scan uses its slot path via multi_camera.yaml).
# For single-camera sessions, copy the slot calibration if it exists,
# otherwise fall back to the hw-level file.
_hw_calib="$_CAM_CALIB_DIR/${CAMERA_HW}/fusion_calibration.yaml"
_slot_calib=""
if [ -f "$_MULTI_CAM_YAML" ]; then
    _slot_calib=$(python3 -c "
import yaml, sys
d = yaml.safe_load(open('$_MULTI_CAM_YAML'))
cams = d.get('cameras', {})
for c in cams.values():
    if c.get('camera_hw','') == '$CAMERA_HW' and c.get('calibration',''):
        print('$SCRIPT_DIR/config/' + c['calibration'])
        break
" 2>/dev/null)
fi
if [ -n "$_slot_calib" ] && [ -f "$_slot_calib" ]; then
    cp "$_slot_calib" "$SCRIPT_DIR/config/fusion_calibration.yaml"
    echo "Loaded calibration: $_slot_calib"
elif [ -f "$_hw_calib" ]; then
    cp "$_hw_calib" "$SCRIPT_DIR/config/fusion_calibration.yaml"
    echo "Loaded calibration: $_hw_calib"
else
    echo "⚠ No per-model calibration at $_hw_calib — using existing fusion_calibration.yaml"
fi

cd "$ROS_WS_DIR"
export PATH=/home/orion/cmake-3.25/bin:$PATH
source install/setup.bash
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/orion:/usr/local/lib
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROS_WS_DIR/src/atlas-scanner/src/config/fastdds_atlas.xml"
export ROS_DISABLE_DAEMON=1
# Prevent ros2 CLI tools from hanging when no display is available (headless / SSH)
export QT_QPA_PLATFORM=offscreen

mkdir -p data/synchronized_scans
# Increase UDP receive buffer to prevent Livox MID360 packet drops under load.
# Default 208KB is insufficient for ~2-4MB/s point cloud UDP stream; 32MB gives
# enough headroom during rosbag compression bursts between scans.
# Increase UDP receive buffer to prevent packet drops on the lidar topic.
# Try sudo first; fall back to writing directly if we have permission.
if ! sudo sysctl -w net.core.rmem_max=33554432 net.core.rmem_default=33554432 > /dev/null 2>&1; then
    echo 33554432 | sudo tee /proc/sys/net/core/rmem_max > /dev/null 2>&1 || true
    echo 33554432 | sudo tee /proc/sys/net/core/rmem_default > /dev/null 2>&1 || true
fi
_cur_rmem=$(cat /proc/sys/net/core/rmem_max 2>/dev/null || echo 0)
if [ "$_cur_rmem" -lt 4194304 ]; then
    echo "⚠ UDP receive buffer is small ($_cur_rmem bytes) — lidar packets may be dropped between scans"
fi
SCAN_DIR="$(pwd)/data/synchronized_scans/sync_fusion_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SCAN_DIR"

# Tee all stdout+stderr to a session log
LOG_FILE="$SCAN_DIR/session.log"
exec > >(tee -a "$LOG_FILE") 2>&1
echo "=== Session log started: $(date) ==="
echo "=== ATLAS Fusion Capture | camera=$CAMERA_MODE capture=$CAPTURE_MODE hw=$CAMERA_HW ==="
# Write session metadata so post-processing tools know the camera hardware
CAMERA_MODE="$CAMERA_MODE" CAPTURE_MODE="$CAPTURE_MODE" CAMERA_HW="$CAMERA_HW" \
  INSTA360_ERP_WIDTH="$INSTA360_ERP_WIDTH" INSTA360_ERP_HEIGHT="$INSTA360_ERP_HEIGHT" \
  _USE_CAMERAS="${_USE_CAMERAS:-1}" SCAN_DIR="$SCAN_DIR" \
  python3 -c "
import json, os
data = {
    'camera_mode':  os.environ['CAMERA_MODE'],
    'capture_mode': os.environ['CAPTURE_MODE'],
    'camera_hw':    os.environ['CAMERA_HW'],
    'erp_width':    int(os.environ.get('INSTA360_ERP_WIDTH', 5760)),
    'erp_height':   int(os.environ.get('INSTA360_ERP_HEIGHT', 2880)),
    'num_cameras':  int(os.environ.get('_USE_CAMERAS', 1)),
}
with open(os.environ['SCAN_DIR'] + '/session_config.json', 'w') as f:
    json.dump(data, f)
"

PIDS=()
FUSION_READY="false"
LIO_ENABLED="false"
CLEANUP_DONE=false
TRAJECTORY_RECORDING=false
SCAN_COUNT=0

# ─── Cleanup / Post-processing ────────────────────────────────────────────────
cleanup() {
    [ "$CLEANUP_DONE" = "true" ] && return
    CLEANUP_DONE=true
    trap '' SIGINT SIGTERM
    echo "Shutting down..."

    # Shut down camera driver first with a long graceful wait so the SDK can
    # call StopLiveStreaming()+Close() cleanly. SIGKILL before this completes
    # leaves the firmware in streaming state for the next session.
    # Send SIGINT (not SIGTERM) to the ros2 launch process — ros2 launch handles
    # SIGINT gracefully by forwarding it to children, whereas SIGTERM causes it
    # to SIGKILL children immediately without giving the SDK time to shut down.
    for _cam_pid in $(pgrep -f "insta360_capture" 2>/dev/null); do
        kill -INT "$_cam_pid" 2>/dev/null
    done
    for _w in $(seq 1 150); do
        pgrep -f "insta360_capture" > /dev/null 2>&1 || break
        sleep 0.1
    done
    pgrep -f "insta360_capture" 2>/dev/null | xargs -r kill -KILL 2>/dev/null || true

    # Kill all other tracked processes
    for pid in "${PIDS[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -TERM "$pid" 2>/dev/null
            for _w in $(seq 1 20); do
                kill -0 "$pid" 2>/dev/null || break
                sleep 0.1
            done
            kill -0 "$pid" 2>/dev/null && kill -KILL "$pid" 2>/dev/null
        fi
    done

    TRAJ_PID_FILE="$SCAN_DIR/.trajectory_recorder.pid"
    if [ -f "$TRAJ_PID_FILE" ]; then
        TRAJ_PID=$(cat "$TRAJ_PID_FILE" 2>/dev/null)
        if [ -n "$TRAJ_PID" ] && kill -0 "$TRAJ_PID" 2>/dev/null; then
            for i in $(seq 1 30); do
                PENDING=$(ls "$SCAN_DIR"/.save_trajectory_* 2>/dev/null | wc -l)
                [ "$PENDING" -eq 0 ] && break
                sleep 0.2
            done
            kill -TERM "$TRAJ_PID" 2>/dev/null
            for _tw in $(seq 1 30); do
                kill -0 "$TRAJ_PID" 2>/dev/null || break
                sleep 0.1
            done
            kill -0 "$TRAJ_PID" 2>/dev/null && kill -KILL "$TRAJ_PID" 2>/dev/null || true
            wait "$TRAJ_PID" 2>/dev/null || true
        fi
        rm -f "$TRAJ_PID_FILE"
    fi

    _pkill "enhanced_trajectory_recorder"
    _pkill "buffered_odom_bridge"
    _pkill "coverage_tracker"
    _pkill "rviz2"
    _pkill "insta360_capture"
    _pkill "oak1_capture"
    # Kill secondary OAK-1 if it was launched alongside an Insta360 primary
    if [ -n "${OAK1_SECONDARY_PID:-}" ] && kill -0 "$OAK1_SECONDARY_PID" 2>/dev/null; then
        touch "$SCAN_DIR/.oak1_quit_trigger" 2>/dev/null || true
        sleep 1
        kill -0 "$OAK1_SECONDARY_PID" 2>/dev/null && kill -KILL "$OAK1_SECONDARY_PID" 2>/dev/null || true
        wait "$OAK1_SECONDARY_PID" 2>/dev/null || true
    fi
    _pkill "livox_ros_driver2"
    _pkill "rko_lio"
    _pkill "rko_slam"
    _pkill "static_transform_publisher"
    _pkill "ros2 bag record"
    _pkill "topic_tools"
    _pkill "continuous_trajectory_recorder"

    # Wait for the SDK capture daemon to call StopTimeLapse and exit cleanly.
    # It was deliberately excluded from PIDS so the loop above didn't kill it.
    if [ -n "${SDK_CAPTURE_PID:-}" ] && kill -0 "$SDK_CAPTURE_PID" 2>/dev/null; then
        if [ "${CAMERA_HW:-onex2}" = "oak1" ]; then
            # OAK-1: signal via trigger file first, then wait for current
            # capture to complete before killing (up to 10s).
            touch "$SCAN_DIR/.oak1_quit_trigger" 2>/dev/null || true
            for _w in $(seq 1 10); do
                kill -0 "$SDK_CAPTURE_PID" 2>/dev/null || break
                sleep 1
            done
            kill -0 "$SDK_CAPTURE_PID" 2>/dev/null && kill -KILL "$SDK_CAPTURE_PID" 2>/dev/null || true
            wait "$SDK_CAPTURE_PID" 2>/dev/null || true
        else
            echo "Waiting for SDK capture daemon to stop timelapse..."
            for _w in $(seq 1 300); do
                kill -0 "$SDK_CAPTURE_PID" 2>/dev/null || break
                sleep 1
            done
            kill -0 "$SDK_CAPTURE_PID" 2>/dev/null && kill -KILL "$SDK_CAPTURE_PID" 2>/dev/null || true
            wait "$SDK_CAPTURE_PID" 2>/dev/null || true
        fi
    fi
    # Clear the sentinel if the daemon exited cleanly — the firmware called
    # StopTimeLapse()+Close() and is no longer in a stuck state, so the next
    # session does not need a force USB reset.
    rm -f /tmp/.insta360_session_ran 2>/dev/null || true

    if [ "$BAG_ONLY" = "true" ]; then
        echo "Bag-only mode: skipping post-processing. Bag saved in: $SCAN_DIR"
        exit 0
    fi

    # Run all post-processing in a subshell with SIGINT ignored.
    # Children (Python scripts) inherit SIG_IGN and cannot be killed by Ctrl+C.
    (trap '' SIGINT SIGTERM

    # Continuous mode: reconstruct scans from the single session bag
    if [ "$CAPTURE_MODE" = "continuous" ]; then
        BAG_DIR=$(ls -d "$SCAN_DIR"/rosbag_* 2>/dev/null | grep -v '_imu$' | head -1)
        if [ -n "$BAG_DIR" ]; then
            if [ "$CAMERA_HW" = "oak1" ]; then
                # OAK-1 primary continuous mode: images and shutter events are
                # already in fusion_scan_* dirs. Just reconstruct LiDAR/trajectory
                # from the bag without wiping existing dirs.
                echo "Reconstructing LiDAR scans from bag (OAK-1 primary)..."
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/reconstruct_from_bag.py" \
                    "$SCAN_DIR" --interval "$CONTINUOUS_INTERVAL" --lidar-window 0.3 \
                    --camera-mode "$CAMERA_MODE" --max-gyro 0.3 --trim-ends 0
                # Color the OAK-1 scans using exact match fusion
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/color_normalize.py" normalize "$SCAN_DIR"
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/post_process_coloring.py" \
                    "$SCAN_DIR" --use-exact
            else
                echo "Estimating IMU clock offset..."
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/imu_sync.py" \
                    "$SCAN_DIR" --window 20.0 || echo "  ⚠ IMU sync failed — continuing without offset"
                echo "Reconstructing scans from bag using header timestamps..."
                _SDK_STITCH_ARG="--sdk-stitch"
                _TRIM_ENDS="0"  # scan centres are at precise shutter times, no SLAM trim needed
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/reconstruct_from_bag.py" \
                    "$SCAN_DIR" --interval "$CONTINUOUS_INTERVAL" --lidar-window 0.3 --camera-mode "$CAMERA_MODE" --max-gyro 0.3 --trim-ends "$_TRIM_ENDS" $_SDK_STITCH_ARG
                # reconstruct_from_bag.py handles .insp promotion, stitching, masked image
                # generation, and coloring internally when called with --sdk-stitch.
                # Nothing further needed here for continuous mode.
            fi
        fi
    fi

    SCAN_COUNT=$(ls -d "$SCAN_DIR"/fusion_scan_* 2>/dev/null | wc -l)

    if [ "$SCAN_COUNT" -gt 0 ]; then
        echo ""
        echo "=========================================="
        echo "SCANNING SESSION COMPLETE"
        echo "=========================================="
        echo "Total scans captured: $SCAN_COUNT"
        echo "Data saved in: $SCAN_DIR"
        echo ""

        # Coloring — stationary mode only.
        # Continuous mode coloring is handled entirely inside reconstruct_from_bag.py
        # (stitch → mask → color_normalize → post_process_coloring), so running it
        # again here would operate on already-processed dirs and produce no output.
        if [ "$CAPTURE_MODE" = "stationary" ] && [ "$SKIP_LIVE_FUSION" = "true" ] && [ "$AUTO_CREATE_COLORED" = "true" ]; then
            # Stationary mode: reconstruct each per-scan bag centred on the
            # .insp.capture_time sidecar (exact shutter time) with per-frame
            # motion compensation.  This overwrites the sensor_lidar.ply that
            # buffered_camera_capture.py built from a post-shutter window.
            if ls "$SCAN_DIR"/fusion_scan_*/rosbag_* > /dev/null 2>&1; then
                echo "Reconstructing stationary scans from per-scan bags..."
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/reconstruct_from_bag.py" \
                    "$SCAN_DIR" --lidar-window 0.3 --camera-mode "$CAMERA_MODE" \
                    || echo "  ⚠ reconstruct_from_bag failed — falling back to live-capture PLYs"
            fi
            # Promote .insp files into fusion_scan_NNN/ by capture order.
                # Source 1: .sdk_shot_N/ subdirectories (older capture method)
                _scan_idx=0
                for _shot_dir in $(ls -d "$SCAN_DIR"/.sdk_shot_* 2>/dev/null | sort -t_ -k2 -n); do
                    _scan_idx=$((_scan_idx + 1))
                    _target_scan="$SCAN_DIR/fusion_scan_$(printf '%03d' $_scan_idx)"
                    [ -d "$_target_scan" ] || continue
                    for _insp in "$_shot_dir"/*.insp; do
                        [ -f "$_insp" ] || continue
                        [ "$(stat -c%s "$_insp" 2>/dev/null)" -lt 100000 ] && continue
                        mv "$_insp" "$_target_scan/" 2>/dev/null
                        [ -f "${_insp}.capture_time" ] && mv "${_insp}.capture_time" "$_target_scan/" 2>/dev/null
                    done
                done
                # Source 2: .insp files directly at session root (current capture method)
                _root_insps=($(ls "$SCAN_DIR"/*.insp 2>/dev/null | sort))
                if [ ${#_root_insps[@]} -gt 0 ]; then
                    _scan_idx=0
                    for _insp in "${_root_insps[@]}"; do
                        [ -f "$_insp" ] || continue
                        [ "$(stat -c%s "$_insp" 2>/dev/null)" -lt 100000 ] && continue
                        _scan_idx=$((_scan_idx + 1))
                        _target_scan="$SCAN_DIR/fusion_scan_$(printf '%03d' $_scan_idx)"
                        [ -d "$_target_scan" ] || continue
                        mv "$_insp" "$_target_scan/" 2>/dev/null
                        [ -f "${_insp}.capture_time" ] && mv "${_insp}.capture_time" "$_target_scan/" 2>/dev/null
                    done
                fi

                # SDK stitching: run all scans in parallel (one job per CPU core)
                echo "Converting fisheye images to ERP (SDK stitcher, parallel)..."
                _stitch_args=""
                [ "$CAMERA_MODE" = "single_fisheye" ] && _stitch_args="--single"
                [ "$USE_AI_STITCH" = "true" ] && _stitch_args="$_stitch_args --ai --model-dir $SCRIPT_DIR/capture/sdk/models"
                [ "$USE_AI_STITCH" = "true" ] && _stitch_args="$_stitch_args --ai --model-dir $SCRIPT_DIR/capture/sdk/models"
                _stitch_jobs=()
                for scan_dir in "$SCAN_DIR"/fusion_scan_*; do
                    [ -d "$scan_dir" ] || continue
                    INSP_FILE=$(find "$scan_dir" -maxdepth 1 -name "*.insp" | head -1)
                    if [ -n "$INSP_FILE" ]; then
                        # Resolve per-slot ERP resolution from multi_camera.yaml
                        # so each camera stitches at its own native resolution.
                        _slot_w="$INSTA360_ERP_WIDTH"
                        _slot_h="$INSTA360_ERP_HEIGHT"
                        _slot_hw=""
                        if [ -f "$scan_dir/.cam_index" ] && [ -f "$_MULTI_CAM_YAML" ]; then
                            _ci=$(awk '{print $1}' "$scan_dir/.cam_index" 2>/dev/null | tr -d '[:space:]')
                            _slot_hw=$(python3 -c "
import yaml, sys
d = yaml.safe_load(open('$_MULTI_CAM_YAML'))
print(d.get('cameras',{}).get(f'cam_{sys.argv[1]}',{}).get('camera_hw',''))
" "$_ci" 2>/dev/null)
                            # In single-camera mode the SDK assigns index 0 regardless
                            # of which physical camera is connected. If multi_camera.yaml
                            # maps cam_0 to a different hw than CAMERA_HW, use CAMERA_HW.
                            if [ -n "$_slot_hw" ] && [ "$_slot_hw" != "$CAMERA_HW" ] && [ "$_USE_CAMERAS" -le 1 ] 2>/dev/null; then
                                _slot_hw="$CAMERA_HW"
                            fi
                            if [ -n "$_slot_hw" ] && [ -f "$_CAM_MODEL_DIR/${_slot_hw}.yaml" ]; then
                                _slot_w=$(python3 -c "import yaml; d=yaml.safe_load(open('$_CAM_MODEL_DIR/${_slot_hw}.yaml')); print(d.get('erp_width', $_slot_w))" 2>/dev/null || echo "$_slot_w")
                                _slot_h=$(python3 -c "import yaml; d=yaml.safe_load(open('$_CAM_MODEL_DIR/${_slot_hw}.yaml')); print(d.get('erp_height', $_slot_h))" 2>/dev/null || echo "$_slot_h")
                            fi
                        fi
                        _this_slot_hw="${_slot_hw:-}"
                        _this_slot_w="$_slot_w"
                        _this_slot_h="$_slot_h"
                        (
                            [ "${_this_slot_hw}" = "x3" ] && _denoise_arg="--denoise" || _denoise_arg=""
                            INSTA360_ERP_WIDTH="$_this_slot_w" INSTA360_ERP_HEIGHT="$_this_slot_h" \
                            "$_SDK_BIN/insta360_stitch" "$INSP_FILE" "$scan_dir/equirect_dual_fisheye.jpg" \
                                $_stitch_args $_denoise_arg \
                            || python3 "$SCRIPT_DIR/capture/fisheye_to_erp.py" \
                                "$INSP_FILE" "$scan_dir/equirect_dual_fisheye.jpg" \
                                "$_this_slot_w" "$_this_slot_h" \
                            || echo "  Warning: SDK stitch failed for $(basename $scan_dir)"
                        ) &
                        _stitch_jobs+=($!)
                        # Limit parallelism to nproc so we don't thrash memory
                        if [ ${#_stitch_jobs[@]} -ge "$(nproc)" ]; then
                            wait "${_stitch_jobs[0]}"
                            _stitch_jobs=("${_stitch_jobs[@]:1}")
                        fi
                    else
                        echo "  Warning: No .insp file for $(basename $scan_dir), skipping"
                    fi
                done
                # Wait for remaining stitch jobs
                [ ${#_stitch_jobs[@]} -gt 0 ] && wait "${_stitch_jobs[@]}"
                # SDK stitcher handles seam blending internally, no need for blend_erp_seams
                # Apply per-camera color normalization (if profiles exist)
                if ls "$SCAN_DIR"/fusion_scan_*/.cam_index > /dev/null 2>&1; then
                    python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/color_normalize.py" normalize "$SCAN_DIR"
                fi
                echo "Creating masked images..."
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/regenerate_masked_images.py" "$SCAN_DIR" --camera-mode "$CAMERA_MODE" --sdk-stitch --camera-hw "$CAMERA_HW"
                echo "Creating colored point clouds..."
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/post_process_coloring.py" "$SCAN_DIR" --use-exact
            echo "✓ Colored point clouds created"
        fi
        # continuous mode coloring is handled inside reconstruct_from_bag.py

        # Blur filter — mark bottom 20% of scans as blurry before any merge/ICP/COLMAP.
        # All downstream tools respect the .blur_skip sentinel and skip marked scans.
        if [ "$FILTER_BLURRY_FRAMES" = "true" ] && [ "$SCAN_COUNT" -ge 4 ]; then
            echo "Filtering blurry frames..."
            python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/filter_blurry_scans.py" "$SCAN_DIR" --max-motion 0.3
        fi

        MERGED_FILE=""

        if [ "$SCAN_COUNT" -gt 1 ]; then
            if [ "$ENABLE_ICP_ALIGNMENT" = "true" ] && [ "$CAMERA_MODE" = "dual_fisheye" ]; then
                echo "Skipping trajectory-based merge (ICP alignment will merge instead)..."
            else
                echo "Merging scans using trajectory poses..."
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/merge_with_trajectory.py" "$SCAN_DIR"
                [ -f "$SCAN_DIR/merged_pointcloud.ply" ] && MERGED_FILE="$SCAN_DIR/merged_pointcloud.ply"
                if [ "$SAVE_E57" = "true" ] && [ -f "$MERGED_FILE" ]; then
                    python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/ply_to_e57.py" "$MERGED_FILE" "${MERGED_FILE%.ply}.e57"
                fi
            fi
        elif [ "$SCAN_COUNT" -eq 1 ]; then
            FIRST_SCAN=$(ls -d "$SCAN_DIR"/fusion_scan_* | head -1)
            COLORED_PLY=$(ls "$FIRST_SCAN"/world_colored*.ply 2>/dev/null | head -1)
            if [ -n "$COLORED_PLY" ]; then
                cp "$COLORED_PLY" "$SCAN_DIR/merged_pointcloud.ply"
                MERGED_FILE="$SCAN_DIR/merged_pointcloud.ply"
                echo "✓ Single scan copied as merged"
                if [ "$SAVE_E57" = "true" ] && [ -f "$MERGED_FILE" ]; then
                    python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/ply_to_e57.py" "$MERGED_FILE" "${MERGED_FILE%.ply}.e57"
                fi
            fi
        fi

        if [ "$SCAN_COUNT" -gt 1 ] && [ "$ENABLE_ICP_ALIGNMENT" = "true" ]; then
            echo "Applying ICP alignment..."
        # Continuous mode: scan centres already gyro-filtered by reconstruct_from_bag,
        # so use a higher threshold here to avoid over-filtering.
        _POSEGRAPH_GYRO="99.0"  # scan centres are at shutter times, no gyro filter needed
        python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/align_scan_session_posegraph.py" "$SCAN_DIR" --max-gyro "$_POSEGRAPH_GYRO" --iterations 1
            if [ $? -eq 0 ] && [ -f "$SCAN_DIR/merged_aligned_colored.ply" ]; then
                MERGED_FILE="$SCAN_DIR/merged_aligned_colored.ply"
                if [ "$SAVE_E57" = "true" ]; then
                    python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/ply_to_e57.py" "$MERGED_FILE" "${MERGED_FILE%.ply}.e57"
                fi
            fi
        fi

        # Clean / downsample merged cloud
        if [ -n "$MERGED_FILE" ] && [ -f "$MERGED_FILE" ]; then
            if [ "$CLEAN_POINTCLOUD" = "true" ]; then
                CLEAN_ARGS="--nb-neighbors 20 --std-ratio 2.0"
            else
                CLEAN_ARGS="--nb-neighbors 0"
            fi
            CLEAN_ARGS="$CLEAN_ARGS --voxel ${DOWNSAMPLE_VOXEL_SIZE:-0}"
            if [ "$CLEAN_POINTCLOUD" = "true" ] || [ "${DOWNSAMPLE_VOXEL_SIZE:-0}" != "0" ]; then
                echo "Cleaning/downsampling point cloud..."
                CLEANED_NAME=$(python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/clean_pointcloud.py" \
                    "$MERGED_FILE" $CLEAN_ARGS | grep 'Saved:' | awk '{print $NF}')
                [ -n "$CLEANED_NAME" ] && MERGED_FILE="$(dirname "$MERGED_FILE")/$CLEANED_NAME"
            fi
        fi

        # Web viewer
        [ -z "$MERGED_FILE" ] && MERGED_FILE=$(find "$SCAN_DIR" -name "merged_pointcloud*.ply" | head -1)
        [ -z "$MERGED_FILE" ] && MERGED_FILE=$(find "$SCAN_DIR" -name "sensor_colored_exact.ply" | head -1)
        if [ -n "$MERGED_FILE" ] && [ -f "$MERGED_FILE" ]; then
            echo "Opening 3D viewer..."
            DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" \
                python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/web_3d_viewer.py" "$MERGED_FILE"
        fi

        if [ "$EXPORT_COLMAP" = "true" ]; then
            echo "Exporting session to COLMAP format (panorama SfM)..."
            _colmap_args=""
            [ "${COLMAP_LIDAR_VOXEL_SIZE:-0}" != "0" ] && _colmap_args="--lidar-voxel-size ${COLMAP_LIDAR_VOXEL_SIZE}"
            if [ "$COLMAP_BUNDLE_ADJUSTMENT" = "true" ]; then
                _colmap_args="$_colmap_args --bundle-adjustment"
            else
                _colmap_args="$_colmap_args --no-bundle-adjustment"
            fi
            if [ "${COLMAP_SFM:-false}" = "true" ] || [ "$COLMAP_BUNDLE_ADJUSTMENT" = "true" ]; then
                _colmap_args="$_colmap_args --sfm"
            fi
            if [ "${CALIBRATE_RIG:-false}" = "true" ] && [ "${COLMAP_SFM:-false}" != "true" ] && [ "$COLMAP_BUNDLE_ADJUSTMENT" != "true" ]; then
                # calibrate_rig needs SfM poses — force --sfm
                _colmap_args="$_colmap_args --sfm"
            fi
            # Rig calibration only on a fresh export: after a failed export,
            # colmap/ still holds the previous one.
            if python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/panorama_sfm_colmap.py" "$SCAN_DIR" $_colmap_args; then
                if [ "$CALIBRATE_RIG" = "true" ]; then
                    echo "Running rig calibration (LiDAR-referenced extrinsic correction)..."
                    _cal_args=""
                    [ "${CALIBRATE_RIG_WRITE_CALIB:-false}" = "true" ] && _cal_args="--write-calib"
                    python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/calibrate_rig.py" "$SCAN_DIR" $_cal_args
                fi
            else
                echo "⚠ COLMAP export failed — rig calibration skipped"
            fi
        fi

        echo "Complete. Scans saved in: $SCAN_DIR"

        if [ "$RUN_SYNC_BENCHMARK" = "true" ]; then
            echo "Running sync benchmark..."
            python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/sync_benchmark.py" \
                "$SCAN_DIR" --out "$SCAN_DIR/sync_benchmark.json"
        fi

        # SDK stitch continuous mode: validate LiDAR-camera timing
        if [ "$CAPTURE_MODE" = "continuous" ] && [ -f "$SCAN_DIR/.sdk_stitch_continuous" ]; then
            echo "Validating SDK shutter sync..."
            python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/sdk_sync_validator.py" \
                "$SCAN_DIR" --lidar-window 0.6 --walk-speed 0.5 \
                2>&1 || echo "  ⚠ SDK sync validation failed (non-fatal)"
        fi
    else
        if [ "$FUSION_READY" = "true" ]; then
            echo "Session ended with no scans captured (stopped before any scan was triggered)."
        else
            echo "Failed to initialize sensors. Check hardware connections."
        fi
    fi
    ) # end post-processing subshell    exit 0
}

trap cleanup SIGINT SIGTERM EXIT

# ─── Helpers ──────────────────────────────────────────────────────────────────
wait_for_topic() {
    local topic=$1 timeout=${2:-30} count=0
    echo "Waiting for topic $topic..."
    while [ $count -lt $timeout ]; do
        ros2 topic list 2>/dev/null | grep -q "$topic" && { echo "✓ Topic $topic is available"; return 0; }
        sleep 1; count=$((count + 1))
    done
    echo "✗ Timeout waiting for topic $topic"; return 1
}

wait_for_topic_data() {
    local topic=$1 timeout=${2:-15}
    echo "Waiting for data on $topic..."
    timeout "$timeout" ros2 topic echo "$topic" --once > /dev/null 2>&1
    if [ $? -eq 0 ]; then echo "✓ Topic $topic has data"; return 0
    else echo "✗ No data on topic $topic"; return 1; fi
}

# ─── Startup ──────────────────────────────────────────────────────────────────
#echo "=== ATLAS Fusion Capture | camera=$CAMERA_MODE capture=$CAPTURE_MODE ==="
echo "Scans will be saved to: $SCAN_DIR"

if [ "$SKIP_SUDO_CHECK" != "1" ]; then
    sudo -v || { echo "Failed to obtain sudo access"; exit 1; }
fi

if [ "$USE_EXISTING_CALIBRATION" = "true" ]; then
    python3 "$ROS_WS_DIR/src/atlas-scanner/src/calibration/coordinate_transform.py" "$ROS_WS_DIR/src/atlas-scanner/src" --use-existing --camera-hw "$CAMERA_HW"
else
    # Always use --use-existing at session startup.
    # coordinate_transform.py without --use-existing reads calib.json which may
    # contain a stale result from a different camera's calibration run, silently
    # overwriting the hw-level calibration file with the wrong values.
    # The slot calibrations (written by calibrate_camera.sh) are authoritative
    # and are never touched by coordinate_transform.py.
    python3 "$ROS_WS_DIR/src/atlas-scanner/src/calibration/coordinate_transform.py" "$ROS_WS_DIR/src/atlas-scanner/src" --use-existing --camera-hw "$CAMERA_HW"
fi

# Kill stale processes (use pgrep+kill to avoid pkill matching its own cmdline args)
# Sends SIGTERM first so C++ destructors (StopLiveStreaming/Close) can run cleanly,
# then SIGKILL only if the process is still alive after a short wait.
_pkill() {
    local pat="$1"
    local pids
    pids=$(pgrep -f "$pat" 2>/dev/null | grep -v "^$$\$")
    [ -z "$pids" ] && return 0
    echo $pids | xargs -r kill -INT 2>/dev/null || true
    # For the camera driver, allow up to 15s for StopLiveStreaming()+Close() to complete
    local _max=20
    echo "$pat" | grep -qE "insta360|dual_fisheye|bringup" && _max=150
    # Wait for all PIDs in parallel rather than sequentially
    local _wait_pids=()
    for _p in $pids; do
        (
            for _w in $(seq 1 $_max); do
                kill -0 "$_p" 2>/dev/null || exit 0
                sleep 0.1
            done
            kill -0 "$_p" 2>/dev/null && kill -KILL "$_p" 2>/dev/null || true
        ) &
        _wait_pids+=($!)
    done
    wait "${_wait_pids[@]}" 2>/dev/null || true
}

# Block until all insta360_capture processes have fully exited.
_wait_camera_dead() {
    if ! pgrep -f "insta360_capture" > /dev/null 2>&1; then
        return 0
    fi
    # In multi-camera mode, watch all serial-pinned device nodes.
    # Fall back to /dev/insta for single-camera sessions.
    _insta_devs=()
    for _serial in IAHEA26019RESN IAQEB26048TER3 IXSE46EN77TP9E; do
        [ -e "/dev/insta_${_serial}" ] && _insta_devs+=("/dev/insta_${_serial}")
    done
    [ ${#_insta_devs[@]} -eq 0 ] && [ -e /dev/insta ] && _insta_devs=("/dev/insta")
    if [ ${#_insta_devs[@]} -gt 0 ]; then
        for _i in $(seq 1 60); do
            _any_held=false
            for _dev in "${_insta_devs[@]}"; do
                fuser "$_dev" > /dev/null 2>&1 && _any_held=true && break
            done
            [ "$_any_held" = "false" ] && break
            sleep 0.5
        done
        _any_held=false
        for _dev in "${_insta_devs[@]}"; do
            if fuser "$_dev" > /dev/null 2>&1; then
                echo "  Force-killing holders of $_dev..."
                fuser "$_dev" 2>/dev/null | tr ' ' '\n' | grep -v '^$' | xargs -r kill -KILL 2>/dev/null || true
                _any_held=true
            fi
        done
        if [ "$_any_held" = "true" ]; then
            for _i in $(seq 1 20); do
                _still=false
                for _dev in "${_insta_devs[@]}"; do
                    fuser "$_dev" > /dev/null 2>&1 && _still=true && break
                done
                [ "$_still" = "false" ] && break
                sleep 0.5
            done
        fi
    else
        for _i in $(seq 1 20); do
            pgrep -f "insta360_capture" > /dev/null 2>&1 || break
            sleep 1
        done
        pgrep -f "insta360_capture" 2>/dev/null | xargs -r kill -KILL 2>/dev/null || true
    fi
    sleep 1
}

# After killing the driver, the Insta360 firmware may still be in streaming
# mode for up to ~30s. Poll a fresh driver instance to detect when the firmware
# has reset (sync succeeds) before handing control back to the caller.
_wait_firmware_ready() {
    # Clear sentinel if it predates the current boot
    if [ -f /tmp/.insta360_session_ran ]; then
        _boot_time=$(date -d "$(uptime -s)" +%s 2>/dev/null || echo 0)
        _sentinel_time=$(stat -c %Y /tmp/.insta360_session_ran 2>/dev/null || echo 0)
        [ "$_sentinel_time" -lt "$_boot_time" ] && rm -f /tmp/.insta360_session_ran
    fi
    [ ! -f /tmp/.insta360_session_ran ] && return 0
    echo "Previous SDK session detected — force-resetting camera to clear firmware state..."
    # A USB reset forces the firmware to restart its HTTP command server,
    # clearing any stuck timelapse or capture state from the previous session.
    _usb_force_reset_camera
    echo "✓ Camera firmware ready"
}

# USB-level reset — clears any firmware streaming state from an unclean shutdown.
# Only resets if the device is in a bad state (bConfigurationValue=0/empty),
# because USBDEVFS_RESET on a configured ONE X2 causes it to shut down rather
# than re-enumerate, requiring a physical button press.
_usb_reset_camera() {
    [ -e /dev/insta ] || return 0
    local _dev _busdev _cfg
    _dev=$(readlink -f /dev/insta 2>/dev/null) || return 0
    _busdev=$(udevadm info --query=path --name="$_dev" 2>/dev/null \
        | grep -oP '[0-9]+-[0-9.]+$')
    _cfg=$(cat /sys/bus/usb/devices/$_busdev/bConfigurationValue 2>/dev/null | tr -d '[:space:]')
    if [ -n "$_cfg" ] && [ "$_cfg" != "0" ]; then
        echo "✓ Camera USB device already configured (bConfigurationValue=$_cfg), skipping reset"
        return 0
    fi
    echo "Resetting USB device ($_busdev)..."
    sudo python3 -c "
import fcntl, struct, sys
USBDEVFS_RESET = 0x5514
try:
    with open('$_dev', 'wb') as f:
        fcntl.ioctl(f, USBDEVFS_RESET, 0)
except Exception as e:
    sys.exit(1)
" 2>/dev/null || true
    for _i in $(seq 1 15); do
        [ -e /dev/insta ] || { sleep 1; continue; }
        [ -d "/sys/bus/usb/devices/$_busdev" ] || { sleep 1; continue; }
        _cfg=$(cat /sys/bus/usb/devices/$_busdev/bConfigurationValue 2>/dev/null | tr -d '[:space:]')
        [ -n "$_cfg" ] && [ "$_cfg" != "0" ] && break
        sleep 1
    done
    _cfg=$(cat /sys/bus/usb/devices/$_busdev/bConfigurationValue 2>/dev/null | tr -d '[:space:]')
    if [ -n "$_cfg" ] && [ "$_cfg" != "0" ]; then
        sleep 2
        return 0
    fi
    echo "  ⚠ USB reset could not enumerate device (bConfigurationValue='$_cfg') — driver may fail to connect"
}

# Force USB reset regardless of bConfigurationValue — used when the firmware's
# HTTP command server is unresponsive (stuck in timelapse state from a previous
# session). Unlike _usb_reset_camera, does not skip when configured=1.
_usb_force_reset_camera() {
    [ -e /dev/insta ] || return 0
    local _dev _busdev _cfg
    _dev=$(readlink -f /dev/insta 2>/dev/null) || return 0
    _busdev=$(udevadm info --query=path --name="$_dev" 2>/dev/null \
        | grep -oP '[0-9]+-[0-9.]+$')
    echo "Force-resetting camera USB device ($_busdev) to clear firmware state..."
    sudo python3 -c "
import fcntl, struct, sys
USBDEVFS_RESET = 0x5514
try:
    with open('$_dev', 'wb') as f:
        fcntl.ioctl(f, USBDEVFS_RESET, 0)
except Exception as e:
    sys.exit(1)
" 2>/dev/null || true
    for _i in $(seq 1 20); do
        [ -e /dev/insta ] || { sleep 1; continue; }
        [ -d "/sys/bus/usb/devices/$_busdev" ] || { sleep 1; continue; }
        _cfg=$(cat /sys/bus/usb/devices/$_busdev/bConfigurationValue 2>/dev/null | tr -d '[:space:]')
        [ -n "$_cfg" ] && [ "$_cfg" != "0" ] && break
        sleep 1
    done
    sleep 3
    # X5 firmware needs extra settle time after USB reset before
    # the command server is ready to accept SDK connections.
    _usb_settle=3
    if [ "${CAMERA_HW:-onex2}" = "x5" ]; then _usb_settle=8; fi
    sleep $_usb_settle
    echo "✓ Camera USB reset complete"
}

# Kill all stale processes in parallel — capture PIDs so wait only blocks on these
# Kill any stale atlas_fusion_capture instances (previous sessions not cleaned up)
pgrep -f "atlas_fusion_capture.sh" | grep -v "^$$" | grep -v "^$BASHPID" | xargs -r kill -TERM 2>/dev/null || true
sleep 1
pgrep -f "atlas_fusion_capture.sh" | grep -v "^$$" | grep -v "^$BASHPID" | xargs -r kill -KILL 2>/dev/null || true
_pkill "livox_ros_driver2" & _kpids=($!)
_pkill "rko_lio" & _kpids+=($!)
_pkill "rko_slam" & _kpids+=($!)
_pkill "insta360_capture" & _kpids+=($!)
_pkill "static_transform_publisher" & _kpids+=($!)
_pkill "ros2 bag record" & _kpids+=($!)
_pkill "continuous_trajectory_recorder" & _kpids+=($!)
_pkill "imu_frame" & _kpids+=($!)
_pkill "imu_stabilized" & _kpids+=($!)
wait "${_kpids[@]}"
_wait_camera_dead
# _wait_firmware_ready removed: X5 always force-resets at startup below,
# making the sentinel check redundant for back-to-back sessions.
# Wipe all FastDDS SHM files now that every process is confirmed dead.
# This must happen after _wait_camera_dead, not before — the decoder holds
# _el lock files open until it exits, so an earlier rm just gets recreated.
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
# Kill the ros2 CLI daemon — it holds SHM ports open between sessions
ros2 daemon stop 2>/dev/null || true
pkill -f "ros2-daemon" 2>/dev/null || true

# Camera permissions
if [ "$SKIP_SUDO_CHECK" != "1" ]; then
    "$SCRIPT_DIR/setup_camera_permissions.sh"
fi

if [ "$CAMERA_HW" != "oak1" ]; then
# Always reset the USB device at startup — clears firmware streaming state from
# a previous unclean session and ensures bConfigurationValue is set before the
# driver attempts to claim the interface.
# For the X5, always use force reset (clears endpoint buffers regardless of
# bConfigurationValue) since the X5 firmware leaves stale data in its USB
# command channel after cam->Close(), causing parse_packet errors on the next
# Open() attempt.  The X5 re-enumerates cleanly after reset; only the OneX2
# shuts down on reset when configured.
# EXCEPTION: Skip the reset if /dev/insta is already present AND no previous
# session sentinel exists — this means the camera was just plugged in fresh
# and resetting would trigger the USB mode selection prompt again.
# Detect camera count now so the reset branch is correct even before the SDK
# daemon startup block sets _USE_CAMERAS and _DETECTED_CAMERAS.
_DETECTED_CAMERAS=$(lsusb -d 2e1a: 2>/dev/null | wc -l)
if [ "$NUM_CAMERAS" -gt 0 ] 2>/dev/null; then
    _USE_CAMERAS=$NUM_CAMERAS
else
    _USE_CAMERAS=$_DETECTED_CAMERAS
fi
[ "$_USE_CAMERAS" -gt 3 ] && _USE_CAMERAS=3
[ "$_USE_CAMERAS" -lt 1 ] && _USE_CAMERAS=1
if [ "${_USE_CAMERAS:-1}" -gt 1 ]; then
    # Multi-camera: reset each camera by its serial-pinned /dev/insta_<SERIAL> symlink.
    # This is reliable regardless of USB enumeration order, unlike the old approach
    # of scanning /sys/bus/usb/devices/ which races with udev symlink creation.
    echo "Resetting all Insta360 USB devices for multi-camera mode..."
    _reset_count=0
    for _serial in IAHEA26019RESN IAQEB26048TER3 IXSE46EN77TP9E; do
        _devnode="/dev/insta_${_serial}"
        [ -e "$_devnode" ] || continue
        sudo python3 -c "
import fcntl, sys
USBDEVFS_RESET = 0x5514
try:
    with open('$_devnode', 'wb') as f:
        fcntl.ioctl(f, USBDEVFS_RESET, 0)
    print('  Reset: $_devnode')
except Exception as e:
    print(f'  Reset failed: $_devnode: {e}', file=sys.stderr)
    sys.exit(1)
" 2>/dev/null && _reset_count=$((_reset_count + 1)) || true
    done
    if [ "$_reset_count" -eq 0 ]; then
        echo "  ⚠ No /dev/insta_<SERIAL> symlinks found — udev rules may need reload"
        echo "  Run: sudo udevadm control --reload-rules && sudo udevadm trigger"
    fi
    # Wait for all reset cameras to re-enumerate before starting the SDK daemon.
    # A flat sleep is unreliable — the OneX2 takes longer than X5/X3 to come back.
    echo "Waiting for cameras to re-enumerate..."
    _enum_timeout=30
    for _serial in IAHEA26019RESN IAQEB26048TER3 IXSE46EN77TP9E; do
        _devnode="/dev/insta_${_serial}"
        [ -e "$_devnode" ] || continue  # skip cameras that weren't reset
        _w=0
        while [ $_w -lt $_enum_timeout ]; do
            # Device is ready when udev has re-created the symlink AND
            # the USB configuration value is non-zero (interface claimed by firmware)
            _busdev=$(udevadm info --query=path --name="$(readlink -f "$_devnode" 2>/dev/null)" 2>/dev/null | grep -oP '[0-9]+-[0-9.]+$')
            _cfg=$(cat "/sys/bus/usb/devices/${_busdev}/bConfigurationValue" 2>/dev/null | tr -d '[:space:]')
            [ -n "$_cfg" ] && [ "$_cfg" != "0" ] && break
            sleep 1; _w=$((_w + 1))
        done
        if [ $_w -ge $_enum_timeout ]; then
            echo "  ⚠ $_serial did not re-enumerate within ${_enum_timeout}s"
        else
            echo "  ✓ $_serial ready (${_w}s)"
        fi
    done
    # Extra settle time for firmware HTTP server to become ready
    sleep 3
    echo "✓ USB reset complete ($_reset_count cameras)"
elif [ "${CAMERA_HW:-onex2}" = "x5" ] || [ "${_DETECTED_CAMERAS:-0}" -gt 1 ]; then
    if [ -f /tmp/.insta360_session_ran ]; then
        _usb_force_reset_camera
    elif [ "${_DETECTED_CAMERAS:-0}" -lt 2 ] && [ -f "$_MULTI_CAM_YAML" ]; then
        # Expected multi-camera session but only 1 camera detected — the second
        # camera may still be booting or in a non-Android USB mode. Run the
        # full serial-based multi-camera reset to give it time to enumerate.
        echo "  ⚠ Only $_DETECTED_CAMERAS camera(s) detected, expected 2+ — forcing multi-camera USB reset"
        _USE_CAMERAS=2  # force multi-camera reset path
        # Fall through to the multi-camera reset block above by re-running it inline
        echo "Resetting all Insta360 USB devices for multi-camera mode..."
        _reset_count=0
        for _serial in IAHEA26019RESN IAQEB26048TER3 IXSE46EN77TP9E; do
            _devnode="/dev/insta_${_serial}"
            [ -e "$_devnode" ] || continue
            sudo python3 -c "
import fcntl, sys
USBDEVFS_RESET = 0x5514
try:
    with open('$_devnode', 'wb') as f:
        fcntl.ioctl(f, USBDEVFS_RESET, 0)
    print('  Reset: $_devnode')
except Exception as e:
    print(f'  Reset failed: $_devnode: {e}', file=sys.stderr)
" 2>/dev/null && _reset_count=$((_reset_count + 1)) || true
        done
        echo "Waiting for cameras to re-enumerate..."
        for _serial in IAHEA26019RESN IAQEB26048TER3 IXSE46EN77TP9E; do
            _devnode="/dev/insta_${_serial}"
            [ -e "$_devnode" ] || continue
            _w=0
            while [ $_w -lt 30 ]; do
                _busdev=$(udevadm info --query=path --name="$(readlink -f "$_devnode" 2>/dev/null)" 2>/dev/null | grep -oP '[0-9]+-[0-9.]+$')
                _cfg=$(cat "/sys/bus/usb/devices/${_busdev}/bConfigurationValue" 2>/dev/null | tr -d '[:space:]')
                [ -n "$_cfg" ] && [ "$_cfg" != "0" ] && break
                sleep 1; _w=$((_w + 1))
            done
            echo "  ✓ $_serial ready (${_w}s)"
        done
        sleep 3
        # Re-detect after reset
        _DETECTED_CAMERAS=$(lsusb -d 2e1a: 2>/dev/null | wc -l)
        _USE_CAMERAS=$_DETECTED_CAMERAS
        echo "✓ USB reset complete ($_reset_count cameras, now seeing $_DETECTED_CAMERAS)"
    else
        echo "✓ Camera already connected, skipping USB reset (no prior session)"
    fi
else
    _usb_reset_camera
fi

# Wait for /dev/insta — may still be re-enumerating after USB reset
for _i in $(seq 1 15); do
    [ -e /dev/insta ] && break
    echo "Waiting for /dev/insta... (attempt $_i/15)"
    sleep 1
done
if [ ! -e /dev/insta ]; then
    echo "✗ Camera device not found at /dev/insta"
    exit 1
fi

# Disable USB autosuspend for the camera — the kernel may suspend the device
# during the 3s gap between Open() and the first TakePhoto(), causing
# LIBUSB_ERROR_NO_DEVICE. Setting autosuspend_delay_ms=-1 keeps it always on.
_cam_busdev=$(udevadm info --query=path --name="$(readlink -f /dev/insta)" 2>/dev/null \
    | grep -oP '[0-9]+-[0-9.]+$')
if [ -n "$_cam_busdev" ] && [ -d "/sys/bus/usb/devices/$_cam_busdev/power" ]; then
    echo -1 | sudo tee "/sys/bus/usb/devices/$_cam_busdev/power/autosuspend_delay_ms" > /dev/null 2>&1
    echo on | sudo tee "/sys/bus/usb/devices/$_cam_busdev/power/control" > /dev/null 2>&1
fi

# Verify camera is in Android USB mode by checking for a network interface
# or RNDIS-class USB interface. If absent, the SDK cannot connect.
_cam_sysfs=$(find /sys/bus/usb/devices/ -name "idVendor" 2>/dev/null | \
    xargs grep -l "2e1a" 2>/dev/null | head -1 | xargs dirname 2>/dev/null)
if [ -n "$_cam_sysfs" ]; then
    _cam_class=$(cat "$_cam_sysfs/bDeviceClass" 2>/dev/null | tr -d '[:space:]')
    _has_rndis=false
    for _iface in "$_cam_sysfs"/*:*; do
        [ -d "$_iface" ] || continue
        _ic=$(cat "$_iface/bInterfaceClass" 2>/dev/null | tr -d '[:space:]')
        if [ "$_ic" = "02" ] || [ "$_ic" = "e0" ] || [ "$_ic" = "0a" ]; then
            _has_rndis=true
            break
        fi
    done
    if [ "$_has_rndis" = "false" ]; then
        echo "⚠ Camera USB mode may not be set to Android (no RNDIS/CDC interface found)."
        echo "  If streaming fails: on the camera go to Settings → General → USB Mode → Android"
        echo "  then reconnect the USB cable."
    fi
fi # end if [ -n "$_cam_sysfs" ]
fi # end CAMERA_HW != oak1

echo "Starting LiDAR driver..."
# Sync MID360 hardware clock to system time before starting the LiDAR driver.
# This sets the LiDAR's internal clock via SetLivoxLidarRmcSyncTime() so that
# LiDAR header.stamp matches host system_clock (t_before shutter timestamps).
# Must run before livox_ros_driver2 — the two cannot share the command port.
echo "Syncing MID360 clock to system time..."
if "$_SDK_BIN/livox_time_sync" 2>/dev/null; then
    echo "✓ MID360 clock synced"
else
    echo "⚠ MID360 clock sync failed (non-fatal — offset correction will be applied)"
fi
# Pin Livox driver to cores 0-1 so its UDP receive thread is isolated
# from the bag recorders on cores 2-3, preventing IMU packet drops.
taskset -c 0,1 setsid ros2 launch livox_ros_driver2 msg_MID360_launch.py > /tmp/lidar.log 2>&1 &
LIDAR_PID=$!
{ sleep 3 && renice -n -5 -p $LIDAR_PID 2>/dev/null 1>/dev/null; } &
LIDAR_PGID=$(ps -o pgid= -p $LIDAR_PID 2>/dev/null | tr -d ' ')
PIDS+=($LIDAR_PID)

echo "Waiting for topic /livox/lidar..."
_lidar_timeout=60; _lidar_count=0
while [ $_lidar_count -lt $_lidar_timeout ]; do
    if grep -q "livox/lidar publish" /tmp/lidar.log 2>/dev/null; then
        echo "✓ Topic /livox/lidar is available"; break
    fi
    kill -0 $LIDAR_PID 2>/dev/null || { echo "✗ LiDAR driver exited unexpectedly"; exit 1; }
    sleep 1; _lidar_count=$((_lidar_count + 1))
done
[ $_lidar_count -ge $_lidar_timeout ] && { echo "✗ Timeout waiting for topic /livox/lidar"; echo "Failed to start LiDAR driver"; exit 1; }
# Poll for first LiDAR data instead of a fixed warmup sleep
echo "Waiting for first LiDAR data..."
_lidar_data_wait=0
while [ $_lidar_data_wait -lt 10 ]; do
    grep -q "livox/lidar publish" /tmp/lidar.log 2>/dev/null && break
    sleep 1; _lidar_data_wait=$((_lidar_data_wait + 1))
done

ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 base_link livox_frame > /tmp/tf.log 2>&1 &
TF_PID=$!
PIDS+=($TF_PID)
echo "✓ LiDAR driver ready"

# ─── IMU / RKO-LIO ────────────────────────────────────────────────────────────
IMU_AVAILABLE=false
IMU_SOURCE="none"

if grep -q "livox/imu publish" /tmp/lidar.log 2>/dev/null; then
    IMU_AVAILABLE=true; IMU_SOURCE="livox"
    echo "✓ Livox IMU available"
fi

if [ "$IMU_AVAILABLE" = "false" ]; then
    if ros2 topic list 2>/dev/null | grep -q "/imu/data_raw"; then
        IMU_AVAILABLE=true; IMU_SOURCE="camera"
        echo "✓ Camera IMU available"
    fi
fi

if [ "$IMU_AVAILABLE" = "true" ]; then
    echo "Starting RKO-LIO with $IMU_SOURCE IMU..."

    if [ "$IMU_SOURCE" = "camera" ]; then
        python3 "$ROS_WS_DIR/src/atlas-scanner/src/init/imu_transform_node.py" > /tmp/imu_transform.log 2>&1 &
        PIDS+=($!)
        if [ "$CAMERA_MODE" = "dual_fisheye" ]; then
            ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 camera livox_frame > /tmp/camera_tf.log 2>&1 &
        else
            # RPY (rad): -3.1147, 0.0352, -1.6088  =>  quat xyzw: -0.6932, 0.7204, 0.0025, 0.0220
            ros2 run tf2_ros static_transform_publisher \
                0 0 0 -0.6932 0.7204 0.0025 0.0220 camera livox_frame > /tmp/camera_tf.log 2>&1 &
        fi
        PIDS+=($!)
        sleep 2
    fi

    > /tmp/rko_lio.log
    _RKO_CONFIG="rko_lio_config_robust.yaml"
    if [ "$CAPTURE_MODE" = "continuous" ]; then
        if [ "${SCENE_MODE:-indoor}" = "outdoor" ]; then
            _RKO_CONFIG="rko_lio_config_continuous_outdoor.yaml"
        else
            _RKO_CONFIG="rko_lio_config_continuous.yaml"
        fi
    fi
    # Verify config file exists — fall back to indoor continuous and warn loudly
    # rather than launching with a missing file (which silently uses compiled-in
    # defaults and causes divergence in outdoor environments).
    if [ ! -f "$ROS_WS_DIR/src/atlas-scanner/src/config/$_RKO_CONFIG" ]; then
        echo "⚠ RKO-LIO config not found: $_RKO_CONFIG — falling back to rko_lio_config_continuous.yaml"
        _RKO_CONFIG="rko_lio_config_continuous.yaml"
    fi
    echo "RKO-LIO config: $_RKO_CONFIG"
    ros2 launch rko_lio odometry.launch.py \
        config_file:="$ROS_WS_DIR/src/atlas-scanner/src/config/$_RKO_CONFIG" \
        rviz:=false > /tmp/rko_lio.log 2>&1 &
    LIO_PID=$!
    sleep 1 && renice -n -15 -p $LIO_PID 2>/dev/null 1>/dev/null &
    PIDS+=($LIO_PID)
    _rlio_count=0
    while [ $_rlio_count -lt 20 ]; do
        grep -q "RKO LIO Node is up" /tmp/rko_lio.log 2>/dev/null && break
        kill -0 $LIO_PID 2>/dev/null || { echo "⚠ RKO-LIO exited unexpectedly"; break; }
        sleep 1; _rlio_count=$((_rlio_count + 1))
    done

    if grep -q "RKO LIO Node is up" /tmp/rko_lio.log 2>/dev/null; then
        echo "✓ RKO-LIO ready with $IMU_SOURCE IMU"
        LIO_ENABLED="true"

        # ─── rko_slam: loop closure on top of rko_lio ──────────────────────
        # slam.launch.py runs alongside existing odometry — it subscribes to
        # rko_lio's deskewed scan and publishes map->odom TF for loop closure.
        _RKO_SLAM_BIN="$ROS_WS_DIR/install/rko_slam/lib/rko_slam/online_node"
        _RKO_SLAM_CONFIG="$ROS_WS_DIR/src/atlas-scanner/src/config/rko_slam_config.yaml"
        if [ -f "$_RKO_SLAM_BIN" ] && [ -f "$_RKO_SLAM_CONFIG" ]; then
            > /tmp/rko_slam.log
            ros2 launch rko_slam slam.launch.py \
                config_file:="$_RKO_SLAM_CONFIG" \
                lidar_topic:=/rko_lio/deskewed_scan \
                imu_topic:=/livox/imu \
                base_frame:=base_link \
                odom_frame:=odom \
                deskew:=false \
                rviz:=false > /tmp/rko_slam.log 2>&1 &
            RKO_SLAM_PID=$!
            PIDS+=($RKO_SLAM_PID)
            # Wait up to 10s for rko_slam to start
            _slam_wait=0
            while [ $_slam_wait -lt 10 ]; do
                grep -q "rko_slam" /tmp/rko_slam.log 2>/dev/null && break
                kill -0 $RKO_SLAM_PID 2>/dev/null || break
                sleep 1; _slam_wait=$((_slam_wait + 1))
            done
            if kill -0 $RKO_SLAM_PID 2>/dev/null; then
                echo "✓ rko_slam loop closure running"
            else
                echo "⚠ rko_slam failed to start — continuing without loop closure"
            fi
        else
            echo "⚠ rko_slam not built — run install/install_rko_slam.sh to enable loop closure"
        fi
        # ──────────────────────────────────────────────────────────────────

        if [ -n "${DISPLAY:-}" ]; then
            env -u QT_QPA_PLATFORM QT_QPA_PLATFORM=xcb rviz2 -d "$ROS_WS_DIR/src/atlas-scanner/src/config/atlas_display.rviz" \
                -stylesheet "$ROS_WS_DIR/src/atlas-scanner/src/config/rviz_kiosk.qss" > /tmp/rviz.log 2>&1 &
            RVIZ_PID=$!
            # Not added to PIDS — RViz crash should not terminate the session
            # Give RViz higher priority than camera pipeline in dual_fisheye mode
            [ "$CAMERA_MODE" = "dual_fisheye" ] && sleep 2 && renice -n 5 -p $RVIZ_PID 2>/dev/null 1>/dev/null &
        else
            echo "⚠ No display available — skipping RViz"
        fi
    else
        echo "⚠ RKO-LIO failed to start"
        LIO_ENABLED="false"
    fi
else
    echo "⚠ No IMU available - RKO-LIO disabled"
    LIO_ENABLED="false"
fi

# ─── Trajectory recorder (start before camera so no delay after camera is live) ────
if [ "$LIO_ENABLED" = "true" ]; then
    TRAJ_PID_FILE="$SCAN_DIR/.trajectory_recorder.pid"
    _pkill "enhanced_trajectory_recorder"
    _pkill "buffered_odom_bridge"
    python3 "$ROS_WS_DIR/src/atlas-scanner/src/capture/enhanced_trajectory_recorder.py" \
        "$SCAN_DIR" > "$SCAN_DIR/trajectory_recorder.log" 2>&1 &
    TRAJECTORY_PID=$!
    echo "$TRAJECTORY_PID" > "$TRAJ_PID_FILE"
    PIDS+=($TRAJECTORY_PID)
    python3 "$ROS_WS_DIR/src/atlas-scanner/src/capture/buffered_odom_bridge.py" \
        > "$SCAN_DIR/odom_buffer.log" 2>&1 &
    PIDS+=($!)
    TRAJECTORY_RECORDING=true
    if [ "$CAPTURE_MODE" = "continuous" ]; then
        python3 "$ROS_WS_DIR/src/atlas-scanner/src/capture/coverage_tracker.py" \
            > "$SCAN_DIR/coverage_tracker.log" 2>&1 &
        PIDS+=($!)
        echo "✓ Coverage tracker started (live map in coverage_tracker.log)"
    fi
fi

# ─── Camera driver ────────────────────────────────────────────────────────────
# Started last so the Insta360 SDK streaming timeout doesn't expire during
# the LiDAR + RKO-LIO startup sequence (~50s).
# ─── Camera driver ────────────────────────────────────────────────────────────
# In SDK stitch mode the CameraSDK owns the USB device for the whole session
# — no ROS driver needed. The driver is only required for stream-based capture.
# SDK capture daemon
if [ "$CAMERA_HW" = "oak1" ]; then
    echo "OAK-1 mode: launching oak1_capture.py"
    CAMERA_STATUS="oak1_capture.py"
    # Kill any stale oak1_capture process holding the USB device
    pkill -f "oak1_capture.py" 2>/dev/null || true
    sleep 2
    python3 "$SCRIPT_DIR/capture/oak1_capture.py" "$SCAN_DIR" --scene "${SCENE_MODE:-indoor}" > "$SCAN_DIR/sdk_capture.log" 2>&1 &
    SDK_CAPTURE_PID=$!
    echo "Waiting for OAK-1 session..."
    for _i in $(seq 1 60); do
        [ -f "$SCAN_DIR/.sdk_ready" ] && break
        if ! kill -0 $SDK_CAPTURE_PID 2>/dev/null; then
            echo "✗ oak1_capture.py exited early — check sdk_capture.log"; exit 1
        fi
        sleep 1
    done
    if [ ! -f "$SCAN_DIR/.sdk_ready" ]; then
        echo "✗ OAK-1 session timed out"; exit 1
    fi
    echo "✓ OAK-1 session ready"
else
    CAMERA_STATUS="SDK (insta360_capture)"
    touch /tmp/.insta360_session_ran
    # Wait for any previous SDK daemon to fully release the USB device
    _wait_camera_dead
    # Detect number of cameras and choose single vs multi binary
    _DETECTED_CAMERAS=$(lsusb -d 2e1a: 2>/dev/null | wc -l)
    if [ "$NUM_CAMERAS" -gt 0 ] 2>/dev/null; then
        _USE_CAMERAS=$NUM_CAMERAS
    else
        _USE_CAMERAS=$_DETECTED_CAMERAS
    fi
    [ "$_USE_CAMERAS" -gt 3 ] && _USE_CAMERAS=3
    [ "$_USE_CAMERAS" -lt 1 ] && _USE_CAMERAS=1
    if [ "$_USE_CAMERAS" -gt 1 ] && [ -x "$_SDK_BIN/insta360_capture_multi" ]; then
        _CAPTURE_BIN="$_SDK_BIN/insta360_capture_multi"
        echo "Multi-camera mode: $_USE_CAMERAS cameras detected (shot every ${CONTINUOUS_INTERVAL}s, per-camera every $((CONTINUOUS_INTERVAL * _USE_CAMERAS))s)"
    elif [ -x "$_SDK_BIN/insta360_capture_multi" ] && python3 -c "
import depthai as dai
devs = dai.Device.getAllAvailableDevices()
print('found' if devs else 'none')
" 2>/dev/null | grep -q found; then
        # OAK-1 detected alongside Insta360 — use multi binary so it writes
        # .oak1_trigger after each shot for the secondary oak1_capture.py.
        _CAPTURE_BIN="$_SDK_BIN/insta360_capture_multi"
        echo "Single-camera mode with OAK-1 secondary: using insta360_capture_multi"
    elif [ "$_USE_CAMERAS" -eq 1 ] && [ -x "$_SDK_BIN/insta360_capture_multi" ] && [ "$_DETECTED_CAMERAS" -gt 1 ]; then
        # Single-camera mode but multiple Insta360 cameras connected — use multi binary
        # with serial filter so it opens the correct one.
        _CAPTURE_BIN="$_SDK_BIN/insta360_capture_multi"
        echo "Single-camera mode: using $_USE_CAMERAS of $_DETECTED_CAMERAS cameras"
    else
        _CAPTURE_BIN="$_SDK_BIN/insta360_capture"
        _USE_CAMERAS=1
    fi
    # Start the persistent SDK session daemon
    export INSTA360_INTERVAL_MS=$(( CONTINUOUS_INTERVAL * 1000 ))
    # Read camera serials from multi_camera.yaml to ensure deterministic index assignment
    if [ -f "$_MULTI_CAM_YAML" ] && [ "$_CAPTURE_BIN" = "$_SDK_BIN/insta360_capture_multi" ]; then
        if [ "$_USE_CAMERAS" -gt 1 ]; then
            # Multi-camera: pass all serials in order
            _cam_serials=$(python3 -c "
import yaml, sys
d = yaml.safe_load(open('$_MULTI_CAM_YAML'))
cams = d.get('cameras', {})
serials = []
for i in range(3):
    c = cams.get(f'cam_{i}', {})
    s = c.get('serial', '')
    if s:
        serials.append(s)
print(','.join(serials))
" 2>/dev/null)
        else
            # Single-camera from multi-camera setup: find serial matching CAMERA_HW
            _cam_serials=$(python3 -c "
import yaml, sys
d = yaml.safe_load(open('$_MULTI_CAM_YAML'))
cams = d.get('cameras', {})
for i in range(3):
    c = cams.get(f'cam_{i}', {})
    if c.get('camera_hw', '') == '$CAMERA_HW' and c.get('serial', ''):
        print(c['serial'])
        break
" 2>/dev/null)
        fi
        [ -n "$_cam_serials" ] && export INSTA360_CAMERA_SERIALS="$_cam_serials"
    fi
    # Re-export per-camera settings here in case they were set before SCAN_DIR existed
    [ -n "$_cam_photo_sizes" ] && export INSTA360_CAMERA_PHOTO_SIZES="$_cam_photo_sizes"
    [ -n "$_cam_sub_modes" ] && export INSTA360_CAMERA_PHOTO_SUB_MODES="$_cam_sub_modes"
    [ -n "$_cam_photo_sizes_hdr" ] && export INSTA360_CAMERA_PHOTO_SIZES_HDR="$_cam_photo_sizes_hdr"
    [ -n "$_cam_ev_biases_hdr" ] && export INSTA360_CAMERA_EV_BIASES_HDR="$_cam_ev_biases_hdr"
    # Re-apply X3 single-camera HDR disable in case the re-export above overwrote it
    if [ "${_USE_CAMERAS:-1}" -le 1 ] && [ "$CAMERA_HW" = "x3" ]; then
        export INSTA360_CAMERA_PHOTO_SUB_MODES="0,0,0"
        export INSTA360_CAMERA_EV_BIASES_HDR="0,0,0"
    fi
    echo "SDK launch: PHOTO_SIZES=$INSTA360_CAMERA_PHOTO_SIZES SUB_MODES=$INSTA360_CAMERA_PHOTO_SUB_MODES"
    INSTA360_SESSION_DIR="$SCAN_DIR" \
        "$_CAPTURE_BIN" > "$SCAN_DIR/sdk_capture.log" 2>&1 &
    SDK_CAPTURE_PID=$!
    # Not added to PIDS — cleanup must not kill the daemon before StopTimeLapse runs.
    # The shell waits for it to exit naturally after the download drain below.
    # Wait for the daemon to signal ready
    echo "Waiting for SDK camera session..."
    _sdk_timeout=120
    [ "$_USE_CAMERAS" -gt 1 ] && _sdk_timeout=180
    _sdk_early_exit=0
    for _i in $(seq 1 $_sdk_timeout); do
        [ -f "$SCAN_DIR/.sdk_ready" ] && break
        if ! kill -0 $SDK_CAPTURE_PID 2>/dev/null; then
            echo "✗ SDK capture daemon exited early (stale USB data) — force-resetting and retrying..."
            _sdk_early_exit=1
            break
        fi
        sleep 1
    done
    if [ ! -f "$SCAN_DIR/.sdk_ready" ]; then
        echo "✗ SDK camera session timed out or exited — force-resetting camera and retrying once..."
        kill -KILL $SDK_CAPTURE_PID 2>/dev/null || true
        wait $SDK_CAPTURE_PID 2>/dev/null || true
        # Reset all cameras in multi-camera mode, not just /dev/insta (X5)
        if [ "${_USE_CAMERAS:-1}" -gt 1 ]; then
            for _serial in IAHEA26019RESN IAQEB26048TER3 IXSE46EN77TP9E; do
                _devnode="/dev/insta_${_serial}"
                [ -e "$_devnode" ] || continue
                sudo python3 -c "
import fcntl, sys
USBDEVFS_RESET = 0x5514
try:
    with open('$_devnode', 'wb') as f: fcntl.ioctl(f, USBDEVFS_RESET, 0)
except Exception as e: pass
" 2>/dev/null || true
            done
            # Wait for re-enumeration
            for _serial in IAHEA26019RESN IAQEB26048TER3 IXSE46EN77TP9E; do
                _devnode="/dev/insta_${_serial}"
                [ -e "$_devnode" ] || continue
                for _w in $(seq 1 20); do
                    _busdev=$(udevadm info --query=path --name="$(readlink -f "$_devnode" 2>/dev/null)" 2>/dev/null | grep -oP '[0-9]+-[0-9.]+$')
                    _cfg=$(cat "/sys/bus/usb/devices/${_busdev}/bConfigurationValue" 2>/dev/null | tr -d '[:space:]')
                    [ -n "$_cfg" ] && [ "$_cfg" != "0" ] && break
                    sleep 1
                done
            done
            sleep 3
        else
            _usb_force_reset_camera
        fi
        rm -f "$SCAN_DIR/.sdk_ready"
        # One retry after force reset
        INSTA360_SESSION_DIR="$SCAN_DIR" \
            "$_CAPTURE_BIN" >> "$SCAN_DIR/sdk_capture.log" 2>&1 &
        SDK_CAPTURE_PID=$!
        for _i in $(seq 1 60); do
            [ -f "$SCAN_DIR/.sdk_ready" ] && break
            if ! kill -0 $SDK_CAPTURE_PID 2>/dev/null; then
                echo "✗ SDK capture daemon exited on retry"; exit 1
            fi
            sleep 1
        done
        if [ ! -f "$SCAN_DIR/.sdk_ready" ]; then
            echo "✗ SDK camera session timed out after force reset"; exit 1
        fi
    fi
    echo "✓ SDK camera session ready"
    # Update _USE_CAMERAS from SDK's actual opened count (may be less than lsusb detected)
    if [ -f "$SCAN_DIR/.sdk_camera_count" ]; then
        _sdk_cams=$(cat "$SCAN_DIR/.sdk_camera_count" 2>/dev/null | tr -d '[:space:]')
        if [ -n "$_sdk_cams" ] && [ "$_sdk_cams" -gt 0 ] 2>/dev/null && [ "$_sdk_cams" -lt "$_USE_CAMERAS" ]; then
            echo "  ⚠ SDK only opened $_sdk_cams of $_USE_CAMERAS cameras (check sdk_capture.log)"
            _USE_CAMERAS=$_sdk_cams
        fi
    fi
fi

# ─── Secondary OAK-1 capture (alongside Insta360 primary) ────────────────────
# When CAMERA_HW is an Insta360 model AND an OAK-1 is connected, launch
# oak1_capture.py as a secondary camera. It writes to the same scan dirs
# using a separate trigger file (.oak1_trigger) so it doesn't interfere
# with the primary SDK capture flow.
OAK1_SECONDARY_PID=""
if [ "$CAMERA_HW" != "oak1" ]; then
    if python3 -c "
import depthai as dai
devs = dai.Device.getAllAvailableDevices()
print('found' if devs else 'none')
" 2>/dev/null | grep -q found; then
        echo "OAK-1 detected alongside $CAMERA_HW — launching secondary oak1_capture.py"
        pkill -f "oak1_capture.py" 2>/dev/null || true
        sleep 1
        # Find oak1 cam_index from multi_camera.yaml
        _oak1_cam_idx=$(python3 -c "
import yaml, sys
mc = yaml.safe_load(open('$_MULTI_CAM_YAML'))
for k,v in mc.get('cameras',{}).items():
    if v.get('camera_hw','') == 'oak1':
        print(k.split('_')[1]); sys.exit(0)
print('3')
" 2>/dev/null || echo '3')
        python3 "$SCRIPT_DIR/capture/oak1_capture.py" "$SCAN_DIR" --cam-index "$_oak1_cam_idx" --scene "${SCENE_MODE:-indoor}" \
            > "$SCAN_DIR/oak1_secondary.log" 2>&1 &
        OAK1_SECONDARY_PID=$!
        # Wait for OAK-1 to be ready (max 60s)
        _oak1_wait=0
        while [ $_oak1_wait -lt 300 ]; do
            [ -f "$SCAN_DIR/.oak1_ready" ] && break
            if ! kill -0 $OAK1_SECONDARY_PID 2>/dev/null; then
                # Check if it exited due to USB2 — non-fatal, continue without OAK-1
                if grep -q "USB2 (HIGH speed)" "$SCAN_DIR/oak1_secondary.log" 2>/dev/null; then
                    echo "⚠ OAK-1 on USB2 — continuing session without OAK-1 (plug into a USB3 port)"
                    OAK1_SECONDARY_PID=""
                    break
                fi
                echo "✗ oak1_capture.py exited early — check oak1_secondary.log"; exit 1
            fi
            sleep 0.2; _oak1_wait=$((_oak1_wait + 1))
            [ $((_oak1_wait % 10)) -eq 0 ] && echo "  Waiting for OAK-1... $((_oak1_wait / 5))s"
        done
        if [ -n "$OAK1_SECONDARY_PID" ] && [ ! -f "$SCAN_DIR/.oak1_ready" ]; then
            echo "✗ OAK-1 secondary timed out waiting for ready"; exit 1
        fi
        [ -n "$OAK1_SECONDARY_PID" ] && echo "✓ Secondary OAK-1 ready"
    fi
fi

FUSION_READY="true"

echo ""
echo "=========================================="
echo "FUSION CAPTURE READY"
echo "  Camera mode : $CAMERA_MODE"
echo "  Capture mode: $CAPTURE_MODE"
echo "  LiDAR       : /livox/lidar"
echo "  Camera      : $CAMERA_STATUS"
[ "$LIO_ENABLED" = "true" ] && echo "  Odometry    : RKO-LIO ($IMU_SOURCE IMU)"
echo "=========================================="

# ─── Capture loop ─────────────────────────────────────────────────────────────
if [ "$CAPTURE_MODE" = "continuous" ]; then
    touch "$SCAN_DIR/.sdk_stitch_continuous"
    echo ""
    echo "=========================================="
    echo "CONTINUOUS MODE: recording session bag"
    echo "Press 'q' + ENTER to stop"
    echo "=========================================="

    ROSBAG_TIMESTAMP=$(date +%Y%m%d_%H%M%S)
    ROSBAG_DIR="$SCAN_DIR/rosbag_$ROSBAG_TIMESTAMP"
    # Main bag: LiDAR + camera + odometry on cores 2-3
    CONTINUOUS_TOPICS="/livox/lidar /camera/shutter_time"
    if [ "$LIO_ENABLED" = "true" ]; then
        CONTINUOUS_TOPICS="$CONTINUOUS_TOPICS /rko_lio/odometry"
        # Wait for RKO-LIO to confirm it is publishing odometry before starting the bag.
        # ros2 topic echo is too slow (DDS discovery ~5s per attempt); instead poll the
        # log for the "Publishing odometry" line which appears at node startup.
        _odom_wait=0
        while [ $_odom_wait -lt 20 ]; do
            grep -q "Publishing odometry" /tmp/rko_lio.log 2>/dev/null && break
            sleep 0.5; _odom_wait=$((_odom_wait + 1))
        done
        [ $_odom_wait -ge 20 ] && echo "⚠ /rko_lio/odometry not confirmed — bag may lack odom"
        # Wait for SLAM to initialize — odometry publishes immediately but poses
        # are (0,0,0) until the first scan-to-map match succeeds (~3-8s).
        # Poll until position norm > 0.01m OR timeout after 30s.
        echo "Waiting for SLAM initialization (non-zero pose)..."
        _slam_init_wait=0
        while [ $_slam_init_wait -lt 60 ]; do
            _pos_norm=$(python3 -c "
import subprocess, re, sys
try:
    out = subprocess.check_output(
        ['ros2', 'topic', 'echo', '--once', '--no-arr', '/rko_lio/odometry'],
        timeout=2, stderr=subprocess.DEVNULL).decode()
    x = re.search(r'x: ([\-0-9.e]+)', out)
    y = re.search(r'y: ([\-0-9.e]+)', out)
    z = re.search(r'z: ([\-0-9.e]+)', out)
    if x and y and z:
        norm = (float(x.group(1))**2 + float(y.group(1))**2 + float(z.group(1))**2)**0.5
        print(f'{norm:.4f}')
    else:
        print('0')
except Exception:
    print('0')
" 2>/dev/null || echo '0')
            if python3 -c "import sys; sys.exit(0 if float('${_pos_norm:-0}') > 0.05 else 1)" 2>/dev/null; then
                echo "✓ SLAM initialized (position norm=${_pos_norm}m)"
                break
            fi
            sleep 0.5; _slam_init_wait=$((_slam_init_wait + 1))
        done
        [ $_slam_init_wait -ge 60 ] && echo "⚠ SLAM initialization timeout — first scans may have zero pose"
        # Brief settle so the first messages are in-flight before the recorder subscribes
        sleep 1
    fi
    # shellcheck disable=SC2086
    taskset -c 2,3 nice -n 10 ros2 bag record -o "$ROSBAG_DIR" --max-cache-size 100000000 \
        $CONTINUOUS_TOPICS > "$SCAN_DIR/rosbag_main.log" 2>&1 &
    ROSBAG_PID=$!
    PIDS+=($ROSBAG_PID)

    # IMU bag: separate high-priority recorder on core 3 so IMU topics
    # are never starved by LiDAR/image write bursts in the main bag.
    IMU_TOPICS="/livox/imu"
    ros2 topic list 2>/dev/null | grep -q "/imu/data$"   && IMU_TOPICS="$IMU_TOPICS /imu/data"
    ros2 topic list 2>/dev/null | grep -q "/imu/data_raw" && IMU_TOPICS="$IMU_TOPICS /imu/data_raw"
    # shellcheck disable=SC2086
    taskset -c 3 nice -n 5 ros2 bag record -o "${ROSBAG_DIR}_imu" --max-cache-size 20000000 \
        $IMU_TOPICS > "$SCAN_DIR/rosbag_imu.log" 2>&1 &
    IMU_BAG_PID=$!
    PIDS+=($IMU_BAG_PID)
    echo "✓ IMU bag recording started: ${ROSBAG_DIR}_imu"
    echo "✓ Rosbag recording started: $ROSBAG_DIR"
    echo "  Press 'q' + ENTER when scanning is complete."

    rm -f "$SCAN_DIR/.sdk_capture_done" "$SCAN_DIR/.sdk_capture_failed"
    echo "$SCAN_DIR" > "$SCAN_DIR/.sdk_capture_trigger"
    for _i in $(seq 1 100); do
        [ -f "$SCAN_DIR/.sdk_capture_done" ] && break
        [ -f "$SCAN_DIR/.sdk_capture_failed" ] && { echo "✗ SDK timelapse failed to start"; exit 1; }
        sleep 0.1
    done
    rm -f "$SCAN_DIR/.sdk_capture_done"
    echo "✓ SDK continuous capture started (interval=${CONTINUOUS_INTERVAL}s)"
    # Start shutter event publisher — watches for capture_N.shutter_event files
    python3 "$ROS_WS_DIR/src/atlas-scanner/src/capture/shutter_event_publisher.py" \
        "$SCAN_DIR" > "$SCAN_DIR/shutter_publisher.log" 2>&1 &
    PIDS+=($!)
    echo "✓ Shutter event publisher started"

    while true; do
        if [ ! -r /dev/tty ] || ! { true < /dev/tty; } 2>/dev/null; then
            # GUI mode: poll for quit trigger file
            [ -f "$SCAN_DIR/.quit_trigger" ] && rm -f "$SCAN_DIR/.quit_trigger" && break
            # Stop automatically if the SDK daemon crashed
            if [ -n "${SDK_CAPTURE_PID:-}" ] && ! kill -0 "$SDK_CAPTURE_PID" 2>/dev/null; then
                echo "⚠ SDK capture daemon exited unexpectedly — stopping session"
                break
            fi
            sleep 0.2
        else
            read -r _input < /dev/tty 2>/dev/null
            [ "$_input" = "q" ] || [ "$_input" = "quit" ] && break
        fi
    done
    touch "$SCAN_DIR/.sdk_quit"      # signal SDK daemon to stop
    touch "$SCAN_DIR/.session_done"  # signal watchdog/trigger loop to exit
    # before stopping the bag recorder. The daemon writes .sdk_downloads_pending
    # with the outstanding count; poll until it reaches 0.
    if [ -n "${SDK_CAPTURE_PID:-}" ]; then
        if [ "${CAMERA_HW:-onex2}" = "oak1" ]; then
            # OAK-1: no timelapse downloads — signal via trigger file then kill
            touch "$SCAN_DIR/.oak1_quit_trigger" 2>/dev/null || true
            sleep 1
            kill -0 $SDK_CAPTURE_PID 2>/dev/null && kill -KILL $SDK_CAPTURE_PID 2>/dev/null || true
            wait $SDK_CAPTURE_PID 2>/dev/null || true
        else
            echo "Waiting for SDK to stop timelapse and complete downloads..."
            _sdk_wait=0
            while [ $_sdk_wait -lt 300 ]; do
                kill -0 $SDK_CAPTURE_PID 2>/dev/null || break
                sleep 1; _sdk_wait=$((_sdk_wait + 1))
            done
            kill -0 $SDK_CAPTURE_PID 2>/dev/null && kill -KILL $SDK_CAPTURE_PID 2>/dev/null || true
            wait $SDK_CAPTURE_PID 2>/dev/null || true
        fi
        echo "✓ SDK capture daemon exited"
    fi

else
    # ── Stationary mode ──────────────────────────────────────────────────────
    # Use /dev/tty if available (interactive terminal), otherwise use GUI trigger file mode
    _GUI_MODE=false
    if [ "${ATLAS_GUI_MODE:-0}" = "1" ] || [ ! -r /dev/tty ] || ! { true < /dev/tty; } 2>/dev/null; then
        _GUI_MODE=true
        _TTY=/dev/null
        echo "GUI mode: waiting for trigger files in $SCAN_DIR"
    else
        _TTY=/dev/tty
    fi

    # Flush any buffered newlines left in stdin
    [ "$_GUI_MODE" = "false" ] && while read -r -t 0.1 _flush < "$_TTY"; do :; done 2>/dev/null

    while true; do
        if [ "$_GUI_MODE" = "true" ]; then
            # Wait for GUI to write a trigger file: .capture_trigger (scan) or .quit_trigger (stop)
            while true; do
                if [ -f "$SCAN_DIR/.quit_trigger" ]; then
                    rm -f "$SCAN_DIR/.quit_trigger"
                    touch "$SCAN_DIR/.sdk_quit"  # signal SDK daemon to stop
                    break 2
                fi
                if [ -f "$SCAN_DIR/.capture_trigger" ]; then
                    rm -f "$SCAN_DIR/.capture_trigger"
                    input=""
                    break
                fi
                sleep 0.2
            done
        else
            printf 'Scan %d - Press ENTER to capture (or q to exit): ' "$((SCAN_COUNT + 1))" > /dev/tty 2>/dev/null
            read input < "$_TTY" 2>/dev/null
            [ "$input" = "quit" ] || [ "$input" = "q" ] && break
        fi

        SCAN_COUNT=$((SCAN_COUNT + 1))
        SCAN_NAME="fusion_scan_$(printf "%03d" $SCAN_COUNT)"
        INDIVIDUAL_SCAN_DIR="$SCAN_DIR/$SCAN_NAME"
        mkdir -p "$INDIVIDUAL_SCAN_DIR"

        # Verify LiDAR is alive and actively publishing.
        # Avoid ros2 topic info/echo — both spawn a temporary DDS participant whose
        # discovery multicast can flood the MID360 UDP path and kill the driver.
        # Instead check: (1) driver process is alive, (2) log shows it is publishing.
        _lidar_ok=false
        if kill -0 $LIDAR_PID 2>/dev/null && grep -q "livox/lidar publish" /tmp/lidar.log 2>/dev/null; then
            _lidar_ok=true
        fi
        if [ "$_lidar_ok" = "false" ]; then
            echo "⚠ LiDAR driver died, restarting..."
            rm -f /tmp/lidar.log
            setsid ros2 launch livox_ros_driver2 msg_MID360_launch.py > /tmp/lidar.log 2>&1 &
            LIDAR_PID=$!
            LIDAR_PGID=$(ps -o pgid= -p $LIDAR_PID 2>/dev/null | tr -d ' ')
            PIDS+=($LIDAR_PID)
            _w=0
            while [ $_w -lt 15 ]; do
                grep -q "livox/lidar publish" /tmp/lidar.log 2>/dev/null && break
                sleep 1; _w=$((_w+1))
            done
            if ! grep -q "livox/lidar publish" /tmp/lidar.log 2>/dev/null; then
                echo "✗ LiDAR driver failed to restart, skipping scan"
                SCAN_COUNT=$((SCAN_COUNT - 1)); continue
            fi
            echo "✓ LiDAR driver restarted"
            # RKO-LIO loses its input when the LiDAR driver dies — restart it too.
            if [ "$LIO_ENABLED" = "true" ]; then
                echo "Restarting RKO-LIO after LiDAR restart..."
                _pkill "rko_lio"
                sleep 1
                > /tmp/rko_lio.log
                ros2 launch rko_lio odometry.launch.py \
                    config_file:="$ROS_WS_DIR/src/atlas-scanner/src/config/rko_lio_config_robust.yaml" \
                    rviz:=false > /tmp/rko_lio.log 2>&1 &
                LIO_PID=$!
                sleep 1 && renice -n -15 -p $LIO_PID 2>/dev/null 1>/dev/null &
                PIDS+=($LIO_PID)
                _rlio_w=0
                while [ $_rlio_w -lt 20 ]; do
                    grep -q "RKO LIO Node is up" /tmp/rko_lio.log 2>/dev/null && break
                    kill -0 $LIO_PID 2>/dev/null || break
                    sleep 1; _rlio_w=$((_rlio_w + 1))
                done
                if grep -q "RKO LIO Node is up" /tmp/rko_lio.log 2>/dev/null; then
                    echo "✓ RKO-LIO restarted"
                else
                    echo "⚠ RKO-LIO failed to restart — odometry unavailable for this scan"
                    LIO_ENABLED="false"
                fi
            fi
            sleep 3
        fi

        # Optional settle wait before starting the rosbag — gives the scanner
        # time to stop moving after the trigger before recording begins.
        if [ "$STATIONARY_WAIT" = "true" ]; then
            echo "Waiting 3s for scanner to settle..."
            sleep 3
        fi

        # Start per-scan rosbag immediately before capture so idle setup time
        # between scans is not recorded — keeps bag sizes proportional to the
        # ~4s capture window rather than the full inter-scan gap.
        _t0=$EPOCHREALTIME
        ROSBAG_TIMESTAMP=$(date +%Y%m%d_%H%M%S_%N | cut -c1-18)
        ROSBAG_DIR="$INDIVIDUAL_SCAN_DIR/rosbag_$ROSBAG_TIMESTAMP"
        TOPICS_TO_RECORD="/livox/lidar /livox/imu"
        # Only record camera stream if not using SDK stitch — with SDK stitch
        # the .insp file is the authoritative image and the stream is never used
        [ "$LIO_ENABLED" = "true" ] && TOPICS_TO_RECORD="$TOPICS_TO_RECORD /rko_lio/odometry"
        setsid env FASTRTPS_DEFAULT_PROFILES_FILE="$ROS_WS_DIR/src/atlas-scanner/src/config/fastdds_rosbag.xml" \
            ros2 bag record -o "$ROSBAG_DIR" \
            --compression-mode file --compression-format zstd \
            --max-cache-size 100000000 $TOPICS_TO_RECORD > "$ROSBAG_DIR.log" 2>&1 &
        ROSBAG_PID=$!
        # Wait briefly for setsid to establish the new process group before reading PGID
        sleep 0.1
        ROSBAG_PGID=$(ps -o pgid= -p $ROSBAG_PID 2>/dev/null | tr -d ' ')
        # Safety check: never send kill to PGID 0 or the lidar driver's group
        [ -z "$ROSBAG_PGID" ] || [ "$ROSBAG_PGID" = "0" ] || [ "$ROSBAG_PGID" = "$LIDAR_PGID" ] && ROSBAG_PGID=""
        # Wait for bag recorder to subscribe to all topics (max 5s)
        _bag_wait=0
        while [ $_bag_wait -lt 10 ]; do
            grep -q "All requested topics are subscribed" "$ROSBAG_DIR.log" 2>/dev/null && break
            sleep 0.5; _bag_wait=$((_bag_wait + 1))
        done

        echo "Capturing scan $SCAN_COUNT..."
        sleep 2

        # In multi-camera stationary mode, all cameras fire in parallel via a
        # single batch trigger. The SDK daemon creates per-camera scan dirs.
        _num_shots=${_USE_CAMERAS:-1}
        _first_scan=$SCAN_COUNT

        # Pre-create all scan dirs so the SDK can write into them
        for _cam_shot in $(seq 2 $_num_shots); do
            SCAN_COUNT=$((SCAN_COUNT + 1))
            mkdir -p "$SCAN_DIR/fusion_scan_$(printf "%03d" $SCAN_COUNT)"
        done

        # Allocate an extra scan dir for secondary OAK-1 if running
        _oak1_scan_dir=""
        if [ -n "${OAK1_SECONDARY_PID:-}" ] && kill -0 "$OAK1_SECONDARY_PID" 2>/dev/null; then
            SCAN_COUNT=$((SCAN_COUNT + 1))
            _oak1_scan_dir="$SCAN_DIR/fusion_scan_$(printf "%03d" $SCAN_COUNT)"
            mkdir -p "$_oak1_scan_dir"
        fi

        # Single trigger fires all cameras in parallel inside the SDK daemon
        CAPTURE_EXIT_CODE=""
        rm -f "$SCAN_DIR/.sdk_capture_done" "$SCAN_DIR/.sdk_capture_failed"
        if [ "$CAMERA_HW" = "oak1" ]; then
            echo "$SCAN_DIR/fusion_scan_$(printf "%03d" $_first_scan)" > "$SCAN_DIR/.oak1_trigger"
        else
            # Write trigger atomically via temp file + rename to prevent the
            # SDK daemon reading an empty file during the create/write race.
            printf '%s' "$SCAN_DIR/fusion_scan_$(printf "%03d" $_first_scan)" > "$SCAN_DIR/.sdk_capture_trigger.tmp"
            mv -f "$SCAN_DIR/.sdk_capture_trigger.tmp" "$SCAN_DIR/.sdk_capture_trigger"
            # Trigger secondary OAK-1 into its own dedicated scan dir
            if [ -n "$_oak1_scan_dir" ]; then
                echo "$_oak1_scan_dir" > "$SCAN_DIR/.oak1_trigger"
            fi
        fi
        for _i in $(seq 1 900); do
            [ -f "$SCAN_DIR/.sdk_capture_done" ] && { CAPTURE_EXIT_CODE=0; break; }
            [ -f "$SCAN_DIR/.sdk_capture_failed" ] && { CAPTURE_EXIT_CODE=1; break; }
            kill -0 $SDK_CAPTURE_PID 2>/dev/null || { echo "  SDK daemon died"; CAPTURE_EXIT_CODE=1; break; }
            sleep 0.1
        done
        [ -z "$CAPTURE_EXIT_CODE" ] && { echo "  SDK capture timed out"; CAPTURE_EXIT_CODE=1; }

        # Collect LiDAR immediately — don't wait for downloads first.
        # Downloads run in background inside the SDK daemon; LiDAR collection
        # is independent and overlapping them saves the full download time (~15-30s).
        INDIVIDUAL_SCAN_DIR="$SCAN_DIR/fusion_scan_$(printf "%03d" $_first_scan)"
        if [ $CAPTURE_EXIT_CODE -eq 0 ]; then
            if [ "$CAMERA_HW" = "oak1" ]; then
                # OAK-1: image already saved by oak1_capture.py, just collect LiDAR
                FASTRTPS_DEFAULT_PROFILES_FILE="$ROS_WS_DIR/src/atlas-scanner/src/config/fastdds_capture.xml" \
                ROS_DISABLE_LOANED_MESSAGES=1 \
                timeout 25 python3 "$ROS_WS_DIR/src/atlas-scanner/src/capture/buffered_camera_capture.py" \
                    "$INDIVIDUAL_SCAN_DIR" 15 2.0 --lidar-only || echo "  ⚠ LiDAR capture failed"
            else
                FASTRTPS_DEFAULT_PROFILES_FILE="$ROS_WS_DIR/src/atlas-scanner/src/config/fastdds_capture.xml" \
                ROS_DISABLE_LOANED_MESSAGES=1 \
                timeout 25 python3 "$ROS_WS_DIR/src/atlas-scanner/src/capture/buffered_camera_capture.py" \
                    "$INDIVIDUAL_SCAN_DIR" 15 2.0 --lidar-only || echo "  ⚠ LiDAR capture failed"
            fi
            if [ $_num_shots -gt 1 ]; then
                for _cs in $(seq 2 $_num_shots); do
                    _other_dir="$SCAN_DIR/fusion_scan_$(printf "%03d" $((_first_scan + _cs - 1)))"
                    for _ply in "$INDIVIDUAL_SCAN_DIR"/sensor_lidar_*.ply "$INDIVIDUAL_SCAN_DIR"/world_lidar_*.ply; do
                        [ -f "$_ply" ] && cp "$_ply" "$_other_dir/" 2>/dev/null
                    done
                done
                echo "  ✓ LiDAR copied to all $_num_shots scan dirs"
            fi
            # Copy LiDAR to secondary OAK-1 scan dir if allocated
            if [ -n "${_oak1_scan_dir:-}" ]; then
                for _ply in "$INDIVIDUAL_SCAN_DIR"/sensor_lidar_*.ply "$INDIVIDUAL_SCAN_DIR"/world_lidar_*.ply; do
                    [ -f "$_ply" ] && cp "$_ply" "$_oak1_scan_dir/" 2>/dev/null
                done
                echo "  ✓ LiDAR copied to OAK-1 scan dir: $(basename $_oak1_scan_dir)"
            fi
        fi

        # Now wait for downloads (running in background during LiDAR collection above)
        if [ $CAPTURE_EXIT_CODE -eq 0 ]; then
            for _dw in $(seq 1 600); do
                _pending=$(cat "$SCAN_DIR/.sdk_downloads_pending" 2>/dev/null | tr -d '[:space:]')
                [ "${_pending:-1}" = "0" ] && break
                sleep 0.1
            done
            _failed_cams=0
            _primary_failed=0
            for _cam_shot in $(seq 1 $_num_shots); do
                _cam_dir="$SCAN_DIR/fusion_scan_$(printf "%03d" $((_first_scan + _cam_shot - 1)))"
                _insp=$(ls "$_cam_dir"/*.insp 2>/dev/null | head -1)
                _oak1=$(ls "$_cam_dir"/.oak1_capture 2>/dev/null | head -1)
                if [ -n "$_insp" ] || [ -n "$_oak1" ]; then
                    [ -n "$_insp" ] && echo "  ✓ cam_$((_cam_shot-1)) raw: $(basename "$_insp")"
                    [ -n "$_oak1" ] && echo "  ✓ cam_$((_cam_shot-1)) oak1 capture confirmed"
                else
                    echo "  ⚠ cam_$((_cam_shot-1)) capture failed (continuing with remaining cameras)"
                    _failed_cams=$((_failed_cams + 1))
                    [ $((_cam_shot - 1)) -eq 0 ] && _primary_failed=1
                fi
            done
            if [ "$_primary_failed" -eq 1 ] || [ "$_failed_cams" -eq "$_num_shots" ]; then
                echo "  ✗ Primary camera or all cameras failed"
                CAPTURE_EXIT_CODE=1
            fi
        fi


        # Stop rosbag — send SIGINT to the setsid process group so zstd compressor flushes cleanly
        if kill -0 $ROSBAG_PID 2>/dev/null; then
            if [ -n "$ROSBAG_PGID" ] && [ "$ROSBAG_PGID" != "$LIDAR_PGID" ]; then
                kill -INT -$ROSBAG_PGID 2>/dev/null
            else
                kill -INT $ROSBAG_PID
            fi
            # Wait for recorder process to exit (it exits before zstd finishes)
            for _i in $(seq 1 20); do
                kill -0 $ROSBAG_PID 2>/dev/null || break
                sleep 0.5
            done
            # Wait for zstd compressor child to finish BEFORE sending SIGKILL.
            # The recorder exits after handing off to zstd; zstd runs as a child
            # of the setsid process group and may still be writing when the
            # recorder process is gone. Poll the .zstd file size until stable
            # (5 consecutive unchanged readings = done) before killing the group.
            for _zstd in "$ROSBAG_DIR"/*.zstd; do
                [ -f "$_zstd" ] || continue
                _prev=0; _stable=0
                for _si in $(seq 1 240); do
                    _cur=$(stat -c%s "$_zstd" 2>/dev/null || echo 0)
                    if [ "$_cur" = "$_prev" ] && [ "$_cur" -gt 0 ]; then
                        _stable=$((_stable + 1))
                        [ "$_stable" -ge 5 ] && break
                    else
                        _stable=0
                    fi
                    _prev=$_cur; sleep 0.5
                done
            done
            # Now safe to kill the process group (zstd is done or timed out)
            if kill -0 $ROSBAG_PID 2>/dev/null; then
                [ -n "$ROSBAG_PGID" ] && kill -KILL -$ROSBAG_PGID 2>/dev/null || kill -KILL $ROSBAG_PID 2>/dev/null
            elif [ -n "$ROSBAG_PGID" ]; then
                kill -KILL -$ROSBAG_PGID 2>/dev/null || true
            fi
            wait $ROSBAG_PID 2>/dev/null || true
        fi
        # Also remove any leftover uncompressed .db3 files
        for _db3 in "$ROSBAG_DIR"/*.db3; do
            [ -f "$_db3" ] || continue
            _zstd="${_db3}.zstd"
            [ -s "$_zstd" ] && rm -f "$_db3"
        done

        if [ $CAPTURE_EXIT_CODE -ne 0 ]; then
            echo "✗ Capture failed"
            # If the SDK daemon died, the session is unrecoverable — stop OAK-1
            # and break out of the capture loop rather than continuing.
            if ! kill -0 $SDK_CAPTURE_PID 2>/dev/null; then
                touch "$SCAN_DIR/.oak1_quit_trigger" 2>/dev/null || true
                SCAN_COUNT=$((SCAN_COUNT - _num_shots))
                [ -n "${OAK1_SECONDARY_PID:-}" ] && kill -0 "$OAK1_SECONDARY_PID" 2>/dev/null && {
                    sleep 1; kill -KILL "$OAK1_SECONDARY_PID" 2>/dev/null || true; }
                break
            fi
            SCAN_COUNT=$((SCAN_COUNT - _num_shots)); continue
        fi

        # Trajectory trigger — save for all scan dirs at this position
        # Use the shutter event time written by the SDK daemon (midpoint estimate)
        # rather than time.time() here, which is taken after TakePhoto() returns.
        if [ "$LIO_ENABLED" = "true" ] && [ "$TRAJECTORY_RECORDING" = "true" ]; then
            # Use each camera's own shutter event for its trajectory timestamp.
            # Cameras fire in parallel and may get shot numbers out of cam-index
            # order, so sharing cam_0's timestamp for all scans gives wrong poses.
            for _scan_idx in $(seq $_first_scan $SCAN_COUNT); do
                _traj_name="fusion_scan_$(printf "%03d" $_scan_idx)"
                _traj_dir="$SCAN_DIR/$_traj_name"
                # Match shutter event to this scan's own camera index.
                # In stationary multi-camera mode the SDK writes the global-shot-
                # indexed shutter event into the wrong scan dir (race on the shot
                # counter), so a dir can contain events from other cameras.
                # Read .cam_index and pick the event whose second field matches.
                _cam_idx=$(awk '{print $1}' "$_traj_dir/.cam_index" 2>/dev/null)
                _se=""
                if [ -n "$_cam_idx" ]; then
                    _se=$(grep -rl "^[0-9.]* ${_cam_idx}$" "$_traj_dir"/capture_*.shutter_event 2>/dev/null | head -1)
                fi
                [ -z "$_se" ] && _se=$(ls "$_traj_dir"/capture_*.shutter_event 2>/dev/null | head -1)
                if [ -n "$_se" ]; then
                    _cam_ts=$(awk '{print $1}' "$_se" 2>/dev/null)
                else
                    _cam_ts=$(python3 -c "import time; print(time.time())")
                fi
                echo "{\"scan_name\": \"$_traj_name\", \"scan_dir\": \"$_traj_dir\", \"capture_time\": $_cam_ts}" \
                    > "$SCAN_DIR/.save_trajectory_${_traj_name}"
            done
            _traj_count=$(( SCAN_COUNT - _first_scan + 1 ))
            echo "✓ Trajectory trigger saved for $_traj_count scan(s)"
        fi

        # Rename PLY to canonical names in all scan dirs for this position
        for _scan_idx in $(seq $_first_scan $SCAN_COUNT); do
            _sdir="$SCAN_DIR/fusion_scan_$(printf "%03d" $_scan_idx)"
            WORLD_PLY=$(ls -t "$_sdir"/world_lidar_*.ply 2>/dev/null | head -1)
            SENSOR_PLY=$(ls -t "$_sdir"/sensor_lidar_*.ply 2>/dev/null | head -1)
            [ -n "$WORLD_PLY" ]  && mv "$WORLD_PLY"  "$_sdir/world_lidar.ply"
            [ -n "$SENSOR_PLY" ] && mv "$SENSOR_PLY" "$_sdir/sensor_lidar.ply"
        done

        echo "✓ Scan $SCAN_COUNT completed: $SCAN_NAME/"
        echo ""
    done
    touch "$SCAN_DIR/.session_done"  # signal stationary watchdog to exit
fi

if [ "$ENABLE_POST_PROCESSING_BAGS" = "true" ]; then
    read -p "Run post-processing on all bag files? (y/n): " post_process < "$_TTY" 2>/dev/null
    if [ "$post_process" = "y" ] || [ "$post_process" = "Y" ]; then
        python3 "$ROS_WS_DIR/src/atlas-scanner/src/post_processing/post_process_bags.py" "$SCAN_DIR"
    fi
fi
