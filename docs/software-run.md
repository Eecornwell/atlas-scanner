# Running the Software

## Configuration

Edit the settings at the top of `~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh` before running:

```bash
CAMERA_MODE="dual_fisheye"     # dual_fisheye | single_fisheye
CAPTURE_MODE="continuous"      # stationary | continuous
CONTINUOUS_INTERVAL=3          # seconds between captures (continuous mode only;
                               # host-controlled TakePhoto() loop; minimum ~3s
                               # limited by X5 shutter + SD write time)
CAMERA_HW="x5"                 # onex2 | x3 | x5 | oak1

SAVE_E57=false                 # export E57 files
USE_EXISTING_CALIBRATION=false # skip calibration update from calib.json
ENABLE_ICP_ALIGNMENT=true      # ICP pose graph refinement on merged cloud
EXPORT_COLMAP=false            # run panorama SfM (COLMAP) after session
COLMAP_BUNDLE_ADJUSTMENT=false # rig-aware bundle adjustment of the COLMAP poses (runs full SfM)
CLEAN_POINTCLOUD=true          # statistical outlier removal on merged cloud
DOWNSAMPLE_VOXEL_SIZE=0.05     # voxel downsample in metres (0 = skip)
RUN_SYNC_BENCHMARK=true        # run sync benchmark after every session
```

| `CAMERA_MODE` | `CAPTURE_MODE` | `CAMERA_HW` | Use case |
|---|---|---|---|
| `dual_fisheye` | `stationary` | `x5` | Tripod scanning, full 360° ERP images |
| `single_fisheye` | `stationary` | `x5` | Tripod scanning, LiDAR-facing fisheye only |
| `dual_fisheye` | `continuous` | `x5` | Walking capture, full 360° images |
| `single_fisheye` | `continuous` | `x5` | Walking capture, LiDAR-facing fisheye only |
| `single_fisheye` | `stationary` | `oak1` | Tripod scanning, perspective pinhole camera only |
| `single_fisheye` | `stationary` | `x5` + OAK-1 | Tripod scanning, X5 360° + OAK-1 perspective (auto-detected) |

All modes use the Insta360 CameraSDK + MediaSDK exclusively — the ROS camera driver is not used. The `insta360_capture` daemon takes ownership of the USB device for the whole session, captures `.insp` files via a host-controlled `TakePhoto()` loop (continuous) or single `TakePhoto` calls (stationary), and `insta360_stitch` produces the ERP during post-processing. For `single_fisheye`, the full 360° ERP is output with the rear hemisphere blank; a per-hardware LiDAR mask is then applied to exclude the blank region and scanner body before coloring.

**How continuous mode works:**

- The daemon drives the shutter from a host timer thread calling `TakePhoto()` at the configured `CONTINUOUS_INTERVAL` (default 3s). The X5 firmware minimum is ~3s per shot (shutter + SD write). Each shot's shutter time is recorded at `TakePhoto()` return (~10ms accuracy on host clock), then the `.insp` file is downloaded via HTTP GET from the camera's built-in file server while the session is still active.
- The `shutter_event_publisher.py` node watches for `capture_N.shutter_event` files and publishes on `/camera/shutter_time`, recorded into the bag. `reconstruct_from_bag.py` uses these timestamps (or `.insp.capture_time` sidecars) as scan centres.
- Camera IMU is not available in SDK stitch mode.

**LiDAR–camera clock synchronization:**

The MID360 hardware clock runs independently from the host system clock, producing a fixed ~65ms offset between LiDAR `header.stamp` values and host-clock shutter timestamps. The system handles this in two steps:

1. **At startup:** `livox_time_sync` runs before the LiDAR driver and calls `SetLivoxLidarRmcSyncTime()` (Livox SDK2) to set the device's internal wall-clock reference to current UTC time. This must complete before `livox_ros_driver2` starts since both cannot share the LiDAR command port simultaneously.

2. **In post-processing:** `reconstruct_from_bag.py` measures `median(bag_receipt_time - lidar_header_stamp)` over 200 LiDAR frames to compute the residual offset (~65ms, stable ±0.3ms session-to-session) and applies it when converting shutter times to the Livox clock domain for LiDAR window selection.

Typical timing results: shutter→nearest LiDAR frame mean ~8–12ms, max ~23ms, positional error ~0.4–0.6cm at 0.5m/s walking speed.

**USB session management:**

- After a successful session, the X5 firmware leaves residual protocol data in its USB bulk endpoint. The `insta360_capture` daemon flushes stale bytes from endpoint 0x81 using `libusb` before SDK device discovery, eliminating the need to physically unplug the camera between sessions.
- The shell script performs a `USBDEVFS_RESET` at startup to force the firmware to restart its command server, followed by an 8s settle time for the X5.

**Building the SDK tools:**

```bash
cd ~/atlas_ws/src/atlas-scanner/src/capture/sdk
bash build.sh
# Produces: build/insta360_capture    — SDK capture daemon (camera control)
#           build/insta360_stitch     — .insp → ERP stitcher
#           build/insta360_reset_clock — camera RTC sync utility
#           build/livox_time_sync    — MID360 hardware clock sync (run before LiDAR driver)
```

Dependencies: `libusb-1.0-dev`, Insta360 CameraSDK, Insta360 MediaSDK, OpenCV, Livox SDK2.
Re-run after any update to `main.cpp`, `stitch.cpp`, `reset_clock.cpp`, or `livox_time_sync.cpp`.

**Manually reconstruct a session:**

```bash
cd ~/atlas_ws && source install/setup.bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/reconstruct_from_bag.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP} \
    --camera-mode dual_fisheye --sdk-stitch \
    --interval 5.0 --lidar-window 0.3

# For single_fisheye:
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/reconstruct_from_bag.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP} \
    --camera-mode single_fisheye --sdk-stitch \
    --interval 5.0 --lidar-window 0.3
```

**Run ICP alignment on a session:**

```bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/align_scan_session_posegraph.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP} \
    --iterations 1
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/merge_with_trajectory.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP}
```

## Normal Operation

- Ensure sensors are connected
  - Verify LiDAR
    ```bash
    cd ~/atlas_ws && source install/setup.bash
    ros2 launch livox_ros_driver2 rviz_MID360_launch.py
    ```
    `Ctrl+C`
    > *Note: In `RVIZ->Displays->Global Options`, change the `Fixed Frame` to `map`*

  - Verify camera
    ```bash
    cd ~/atlas_ws && source install/setup.bash
    sudo ~/atlas_ws/src/atlas-scanner/src/setup_camera_permissions.sh
    ~/atlas_ws/src/atlas-scanner/src/capture/sdk/build/insta360_capture
    # Should print: Found camera: <serial> ... Camera session open
    # Ctrl+C to exit
    ```

- Run the software

  - Headless
    ```bash
    ~/atlas_ws/src/atlas-scanner/src/run_headless.sh
    ```

  - GUI
    ```bash
    ~/atlas_ws/src/atlas-scanner/src/run_gui.sh
    ```

  - Directly (same as headless)
    ```bash
    ~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh

    # Optional CLI overrides (take precedence over in-file config):
    ~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh --camera dual_fisheye --capture continuous
    ~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh --camera single_fisheye --capture stationary
    ~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh --capture continuous --interval 5
    ~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh --camera-hw x5
    ~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh --camera-hw oak1
    ~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh --bag-only           # record bag, skip post-processing
    ~/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh --no-sync-benchmark  # skip sync benchmark
    ```


> **OAK-1 + Insta360 simultaneous capture:** Set `CAMERA_HW=x5` (or another Insta360 model). If an OAK-1 is also connected, it is detected automatically and launched as a secondary camera. Each scan produces two `fusion_scan_NNN` directories — one for the Insta360 (ERP) and one for the OAK-1 (perspective PNG). No extra configuration is needed.
- In **stationary** mode: press `ENTER` to capture each scan, `q` to finish
- In **continuous** mode: walk the space, press `Ctrl+C` when done — scans are reconstructed automatically from the recorded bag

- Session data is saved to `~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP}/`

![Running the GUI](../assets/media/atlas-software-screenshot.png)

## Advanced Operations
### Reconstruct scans from a bag manually (continuous mode)

Requires this structure inside the session directory:
```
sync_fusion_{TIMESTAMP}/
└── rosbag_{TIMESTAMP}/        # must be named rosbag_*
    └── *.db3  (or *.db3.zstd) # bag must contain:
                               #   /livox/lidar
                               #   /camera/shutter_time  (SDK shutter events)
                               #   /rko_lio/odometry     (optional, for trajectory poses)
```

```bash
cd ~/atlas_ws && source install/setup.bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/reconstruct_from_bag.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP} \
    --camera-mode dual_fisheye --sdk-stitch \
    --interval 5.0 --lidar-window 0.5

# For single_fisheye mode:
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/reconstruct_from_bag.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP} \
    --camera-mode single_fisheye --sdk-stitch \
    --interval 5.0 --lidar-window 0.5
```

### Reprocess an existing session with a new calibration

If the extrinsic calibration has been updated (e.g. after re-running `coordinate_transform.py`), use this to re-color point clouds and regenerate COLMAP poses from the corrected `fusion_calibration.yaml` without re-capturing:

```bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/reprocess_session.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP}
```

Optional flags:
```bash
--skip-coloring   # skip re-coloring, only redo COLMAP export
--skip-colmap     # skip COLMAP export, only redo point cloud coloring
```

To reprocess all sessions at once:
```bash
for session in ~/atlas_ws/data/synchronized_scans/sync_fusion_*; do
    python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/reprocess_session.py "$session"
done
```

### Re-run COLMAP export only (fastest - uses existing colored point clouds)

If you only need to regenerate the COLMAP reconstruction without re-coloring point clouds:

```bash
cd ~/atlas_ws/src/atlas-scanner/src/post_processing
python3 panorama_sfm_colmap.py ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP}
```

Alternatively, use `reprocess_session.py` with the `--skip-coloring` flag:
```bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/reprocess_session.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP} --skip-coloring
```

### Merge scans using trajectory poses
```bash
cd ~/atlas_ws && source install/setup.bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/merge_with_trajectory.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP}
```

### Merge scans with ICP alignment
```bash
cd ~/atlas_ws && source install/setup.bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/align_scan_session_posegraph.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP} \
    --max-gyro 0.5 --iterations 1
```

Or via the capture script with `ENABLE_ICP_ALIGNMENT=true` (uses `align_scan_session_posegraph.py`).

### View a point cloud in the web viewer
```bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/web_3d_viewer.py <PLY_FILE>
```

### View per-scan alignment in the toggle viewer
```bash
# Shows each scan as a separate toggleable layer using its trajectory (or ICP-refined) pose.
# Double-click a scan row to isolate it and inspect color-geometry alignment.
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/scan_toggle_viewer.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP}
```

### Re-run COLMAP panorama SfM on an existing session

To completely regenerate the COLMAP reconstruction (removes existing COLMAP data first):

```bash
SESSION=~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP}
rm -rf $SESSION/colmap
cd ~/atlas_ws/src/atlas-scanner/src/post_processing
python3 panorama_sfm_colmap.py $SESSION
```

By default this builds the model from the LiDAR poses alone, with no feature matching. ERP images are cut into six 90° cube-face tiles (SIMPLE_PINHOLE, one camera per face folder). The two stitch seams, at yaw ±90° where the X5's lenses meet, are masked out, and single-fisheye sessions keep the five faces that see the back lens. OAK-1 images are added as PINHOLE images. Each image's pose comes from its scan's LiDAR pose and camera calibration, and points3D holds the coloured LiDAR points.

Multi-camera sessions (X5, X3, OAK-1) are written as one COLMAP rig, with the OAK-1 as the reference sensor when present. Each camera's offset to the rig comes from the image poses (that is, from its calibration). The cameras of a stop share a rig frame only when the rig reproduces each of their poses to 5 mm and 0.1°; a shot taken after the robot moved, even slightly, keeps a frame of its own. COLMAP and pycolmap compute every image's pose from its frame and the rig, so the export fails, and `colmap.zip` is not written, if any image's rig pose differs from `images.bin`. The log lists, per camera, how many shots share a frame and how far the others are from the stop pose.

Images are JPEG (quality 100, no chroma subsampling) with the capture settings in EXIF: exposure time, f-number, ISO and exposure bias from the X5's `.insp`, and exposure time and ISO from the `oak1_<time>_exposure.yaml` that `oak1_capture.py` writes next to each OAK-1 image. Masks are `colmap/masks/<image name>.png`. Depth images are 16-bit PNGs in `colmap/depth_images/`, named after the image (`face_01/pano_001.png`). Scans marked `.blur_skip`, `.corrupt_bag` or `.slam_diverged` are left out.

Optional flags:
```bash
python3 panorama_sfm_colmap.py $SESSION --sfm                    # also extract and match features, then triangulate with the poses fixed
python3 panorama_sfm_colmap.py $SESSION --sfm --exhaustive       # exhaustive matcher (the default in --sfm mode is sequential)
python3 panorama_sfm_colmap.py $SESSION --lidar-voxel-size 0.02  # voxel size for the LiDAR points, metres
```

Bundle adjustment is off by default. Turn it on with `--bundle-adjustment`, with `COLMAP_BUNDLE_ADJUSTMENT=true` (or `--bundle-adjustment`) in `atlas_fusion_capture.sh`, or with the *Bundle adjustment* checkbox in the GUI. It needs feature tracks, so it also turns on `--sfm`. The tiles of each panorama stay a rig with fixed face rotations and intrinsics: COLMAP refines one pose per panorama and the triangulated points, and the log prints how far the poses moved. COLMAP may return the refined model shifted, turned and scaled as a whole, so it is first aligned to the LiDAR (rotation from the camera orientations, scale and shift from the camera centres). The result is kept if the images then lie within 5 cm (median) and 10 cm (95th percentile) of their LiDAR positions; otherwise, or if COLMAP fails, the LiDAR poses and the triangulated points are kept, and `colmap/pose_source.json` records the reason in `bundle_adjustment_reason`.

Before it writes anything, the export checks every calibration it will pose images with against that camera's `mounting_orientation` in `multi_camera.yaml`, and stops if one is turned more than 45° from it: such a file holds another camera's calibration (an X3 calibration in the X5's file posed every X5 image about 95° wrong). It exits non-zero when it fails, and the GUI and the capture scripts then skip Calibrate Rig.

Calibrate Rig (`calibrate_rig.py`, the GUI option or `CALIBRATE_RIG=true`) runs after the export. It holds the LiDAR trajectory fixed and fits, from the SfM matches, one correction per camera: a rotation and a camera-centre shift, both in the LiDAR frame, so the same calibration error is corrected at every heading of the rig. The matches cannot measure how high the cameras sit above the LiDAR, so one camera keeps its calibrated height (the session's camera, or in a multi-camera session the 360 camera with the lowest slot) and the others get their heights relative to it from the cross-camera matches: run it on a session with all the cameras to correct the X3's height. The camera of each scan is the one the export used (the session's camera in a single-camera session), so an X3-only session corrects the X3. Corrections over 10° or 30 cm (OAK-1: 12° or 40 cm) are rejected. The corrections are applied to the exported poses. With *Write calibration corrections to YAML* (`--write-calib`), each camera's corrected calibration (rotation and lever arm) is written to its calibration file as an absolute value, so running it twice on the same export writes the same values. It writes `colmap/calibrate_rig_report.json` with `status` (`applied`, `flagged`, `skipped` or `failed`), the reason and the corrections, and rebuilds `colmap.zip`, so the zip has the corrected poses and says whether the calibration was applied. A new export of the session removes the previous report and calibrate_rig's saved copy of the exported poses.

### Run synchronization benchmark on a session
```bash
cd ~/atlas_ws && source install/setup.bash
python3 ~/atlas_ws/src/atlas-scanner/src/post_processing/sync_benchmark.py \
    ~/atlas_ws/data/synchronized_scans/sync_fusion_{TIMESTAMP}

# Optional flags:
#   --walk-speed 0.5   assumed walking speed in m/s (default: 0.5)
#   --out report.json  save full report to a JSON file
```
