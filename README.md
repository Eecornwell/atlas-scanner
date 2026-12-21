![Automated Terrestrial LiDAR Acquisition System](assets/media/atlas_logo_white_outline.png "ATLAS")
# Automated Terrestrial LiDAR Acquisition System (ATLAS)
*A low cost, DIY, open source hardware and software system for capturing physical environments using sensor fusion and a variety of 3D capture methods including terrestrial, mobile, and SLAM in preparation for downstream processing such as 3D Gaussian Splatting and spatial intelligence tasks.*

> 📱 **Looking for the iOS mobile app?** → [ATLAS Mobile Scanner](#atlas-mobile-scanner-ios)

![ATLAS Scanner](assets/media/atlas-splat.gif "ATLAS Scanner")

![ATLAS Scanner](assets/media/splat-handheld-scanner.gif "ATLAS Mobile Scanner")

## ATLAS Scanner (Linux)

### Motivation
- In order to fully unlock the possibilities of 3D, a method for creating 3D content from physical spaces is needed to both test new capabilities and ingest as a new digital twin asset. Unfortunately for current 3D scanning systems, there is both a steep learning curve and a steep price (most scanners range from $1k-30k depending on hardware specifications and software licensing).

- This repository aims to provide a low-cost solution (~$1100 for new sensor setup) for building, deploying, and operating a 3D scanner (built from commercial-off-the-shelf components) for scanning physical environments and outputting dense colored point clouds. This solution includes both hardware and software components, as well as a setup guide to calibrate and test the system.
  > *Note: See `Hardware Build` section below for component estimates at the time of writing this.*

### Technical Approach

![ATLAS Supported Cameras](assets/media/atlas_cameras_v1.jpeg "ATLAS Supported Cameras")

### Hardware
- LiDAR w/ IMU
    - [Livox Mid360](https://www.livoxtech.com/mid-360)
        - 360° * 59° FoV
        - Non-repeating
        - 0.1m-40m range
        - Range Precision³ (1σ)
            - ≤ 2 cm (@ 10m)
            - ≤ 3 cm (@ 0.2m)
        - Angular Precision（1σ）
            - < 0.15º
        - ICM40609 IMU
- Spherical (360 degree) Camera
    - [Insta360 X5](https://www.insta360.com/product/insta360-x5)
        - 8K max resolution (72MP .insp raw stills)
        - Dual fisheye lenses, SDK-stitched to ERP in post-processing
        - USB-C tethered control via CameraSDK
    - [Insta360 One X2](https://www.insta360.com/product/insta360-onex2) (legacy)
        - 4K max resolution at 30fps
- Perspective (Pinhole) Camera (optional, secondary)
    - [Luxonis OAK-1](https://shop.luxonis.com/products/oak-1)
        - IMX378 sensor, 12MP (4056×3040 native)
        - Fixed-focus, ~66° diagonal FOV
        - USB2/USB3 tethered via DepthAI Python library
        - Factory intrinsics stored in device eeprom (no separate intrinsic calibration needed)
        - Can run standalone (`--camera-hw oak1`) or as a secondary camera alongside an Insta360
- Compute
    - 3.4GHz Quad Core, x64 architecture
    - 16GB DDR4 RAM
    - 512 GB SSD
    - Integrated Graphics Processor
- Accessories (optional)
    - See `Hardware Build` section for more information
- Complete scanner with accessories
    - 8" wide x 8" tall x 14" deep
    - 7lb (less if 3D printing chassis)

#### OS
- Linux Ubuntu Jammy 22.04

#### Overview
- Base System
    - [ROS2 Humble](https://docs.ros.org/en/humble/Releases/Release-Humble-Hawksbill.html) - ([Apache 2.0/BSD-3-clause](https://docs.ros.org/en/diamondback/api/licenses.html))
- Drivers
    - [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) - ([MIT](https://github.com/Livox-SDK/livox_ros_driver2?tab=License-1-ov-file#readme))
    - [Insta360 CameraSDK](https://www.insta360.com/developer/home) - (proprietary, USB device control + capture)
    - [DepthAI](https://github.com/luxonis/depthai-python) - ([MIT](https://github.com/luxonis/depthai-python/blob/main/LICENSE)) — OAK-1 capture
- Tools
    - Calibration
        - [koide3/direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration) - ([MIT](https://github.com/koide3/direct_visual_lidar_calibration/blob/main/README.md))
    - Global Mapping
        - [PRBonn/rko_lio](https://github.com/PRBonn/rko_lio) - ([MIT](https://github.com/PRBonn/rko_lio?tab=MIT-1-ov-file#readme))
    - Point Cloud Alignment/ICP
        - [Open3D](https://github.com/isl-org/Open3D) - ([MIT](https://github.com/isl-org/Open3D?tab=License-1-ov-file#readme))

#### ROS2 Details
- Published Topics
    - Lidar
        - /livox/lidar
            - ~10Hz
        - /livox/imu
            - ~200Hz
    - Camera
        - /camera/shutter_time
            - per-shot (published when TakePhoto() returns in SDK capture daemon)
        - /imu/data_raw
            - ~60Hz (camera IMU, raw — NOT available in SDK stitch mode)
        - /imu/data
            - ~60Hz (camera IMU, Madgwick-filtered — NOT available in SDK stitch mode)
    - Mapping
        - /rko_lio/odometry
            - ~10Hz
        - /rko_lio/odometry_buffered
            - ~10Hz
        - /tf
            - ~60Hz
- Transforms
    - odom → base_link → livox_frame
    - camera_to_lidar
        - Handled in post-processing color projection, uses extrinsic calibration obtained during calibration step
    - dual_fisheye_to_equirectangular
        - Handled internally by the camera driver at launch, not a TF transform

#### Software Feature List
![Software Screenshot](assets/media/atlas-software-screenshot.png)
| **Feature**                         | Supported | Notes                                                                                                            |
| ------------------------------------| --------- | ---------------------------------------------------------------------------------------------------------------- |
| Intrinsic calibration               | No        | Modeling as spherical camera or pinhole; single fisheye projected to spherical model to maximize coverage        |
| Extrinsic calibration               | Yes       | Camera to lidar, dual fish-eye lens to ERP                                                                       |
| Image acquisition                   | Yes       | Masked panos saved as 5760×2880 (`dual_fisheye`) or full ERP with rear hemisphere blanked + masked (`single_fisheye`); OAK-1 saves undistorted 4032×3040 PNGs |
| Point cloud acquisition             | Yes       | Raw lidar with intensity saved with pose as .ply or optionally .e57                                              |
| Colorize point cloud                | Yes       | Projects the image onto lidar using calibration; ERP (equirectangular) for Insta360, pinhole for OAK-1          |
| Blend panoramic image seams         | Yes       | Blend the cubemap face seams after calibration using simple weighting (Insta360 only)                            |
| Export Colmap model files           | Yes       | Retriangulate poses, merges color pointcloud with colmap reconstructed point cloud; mixed X5+OAK-1 sessions include both camera types |
| Record bag files                    | Yes       | Records lidar point cloud, trajectory, and images for ~4 seconds per scan (mostly used for calibration)          |
| Record trajectory                   | Yes       | Trajectory (poses) are stored locally and updated if using ICP refinement                                        |
| Merge scans w/ trajectory or ICP    | Yes       | Refine poses by performing pose graph based ICP, initialized from the trajectory                                 |
| Terrestrial mode (interval scans)   | Yes       | Currently triggered with button, mostly used for calibration and debug system/sensors                            |
| Scan progress gui                   | Yes       | Local map is updated in RVIZ and shown during scanning                                                           |
| Slam mode (continuous scanning)     | Yes       | Automate terrestrial mode by automatically building and saving point cloud, trajectory, and images               |
| SDK stitch mode (high-quality ERP)  | Yes       | Insta360 MediaSDK stitcher produces full ERPs from .insp raw files; works in both `dual_fisheye` and `single_fisheye` modes |
| Sample gallery                      | Future    | Providing outputs to view various datasets taken with the scanner                                                |
| Remote capture capability           | Future    | Enable ability to remotely trigger a scan on the device                                                          |

### Software Installation
Please review [Software Installation documentation](docs/software-install.md)

### System Architecture
Please review [System Architecture diagram](docs/architecture.md)

### Hardware Build
Please review [Hardware Build documentation](docs/atlas-hw-build-v1.pdf)

### Calibration
Please review [Calibration documentation](docs/calibration.md)

### Offline Depth Enhancement (Windows GPU Tool)

The ATLAS scanner produces sparse LiDAR depth maps that can appear blocky when used for Gaussian Splatting training. A standalone Windows tool is provided to replace the sparse depth images with dense, continuous depth maps using [PromptDA](https://github.com/DepthAnything/PromptDA) — a model purpose-built for LiDAR-anchored depth completion.

**What it does:** Takes the sparse LiDAR splats in `colmap/depth_images/` and produces smooth, planar depth surfaces with sharp edges aligned to RGB object boundaries. The output is a drop-in replacement `colmap_enhanced.zip` with identical structure to the original, ready for the cloud Gaussian Splatting pipeline.

**Input:** `colmap.zip` — the file already produced by the ATLAS pipeline. No additional data needed. The zip contains both the RGB tiles (`colmap/images/`) and sparse depth maps (`colmap/depth_images/`) that PromptDA needs.

**Usage:**
```
cd tools/depth_enhance
install.bat
```
Requires Python 3.10+, Git, and an NVIDIA GPU with CUDA 12.x drivers. Model weights (~2 GB) are downloaded from HuggingFace on first run.

**Usage:**
```
run.bat colmap.zip
```
Outputs `colmap_enhanced.zip` in the same directory. Upload this to the cloud GS pipeline instead of the original `colmap.zip`.

**Verify results before uploading:**
```
verify.bat colmap_enhanced.zip                    # RGB vs enhanced depth
verify.bat colmap.zip colmap_enhanced.zip         # A/B compare original vs enhanced
```
Opens a self-contained HTML viewer in your browser. Side-by-side panels with a synchronised crosshair and per-pixel depth readout in mm. A/B mode shows original and enhanced depth side by side so you can confirm the improvement before uploading.

See [`tools/depth_enhance/`](tools/depth_enhance/) for the tool source.

### Testing and Capturing
Please review [Running the Software documentation](docs/software-run.md)

### Example Results
#### Multi-camera Color Normalization
- Left: raw camera frames
- Right: color normalized output using X5 as target profile

![Multi-camera Color Normalization](assets/media/color-correction.png "Color Correction")

#### Sample Output
- Outdoor

    ![Point Cloud Result - Outdoor](assets/media/outdoor-pointcloud.png "Outdoor Result")

- Indoor

    ![Point Cloud Result - Indoor](assets/media/room-pointcloud.png "Indoor Result")

#### Important Notes
- Two capture modes are supported: stationary (manual trigger per scan) and continuous (full session recorded as a single rosbag, then reconstructed into individual scans at shutdown)

- The system uses the Insta360 CameraSDK exclusively for Insta360 cameras — no ROS camera driver. The `insta360_capture` daemon owns the USB device for the entire session. In continuous mode it calls `TakePhoto()` on a host-controlled timer at `CONTINUOUS_INTERVAL` (default 5s). Each `.insp` raw file is downloaded concurrently via HTTP and a shutter event is published for bag recording. In `single_fisheye` mode the same `.insp` is stitched to a full 360° ERP with the rear hemisphere blank; a per-hardware mask (`x5/lidar_mask_single_x5.png`) is applied before coloring to exclude the blank region and scanner body

- The **OAK-1** is driven by `oak1_capture.py` (DepthAI Python library) independently of the Insta360 SDK. It can run standalone (`CAMERA_HW=oak1`) or as a **secondary camera** alongside an Insta360 primary. In secondary mode it automatically detects the OAK-1 alongside the Insta360 and allocates a dedicated `fusion_scan_NNN` directory for each OAK-1 capture, with LiDAR copied from the primary scan. The OAK-1 uses per-capture USB reconnect to avoid XLink instability on USB 2.0; each capture takes ~3–4s. Intrinsics are read from device eeprom at startup and saved as `camera_info.yaml` per scan.

- Acquisition is camera-triggered — the system waits for `TakePhoto()` to return before recording the shutter event, making the SDK response time the primary timing factor

- In continuous mode, IMU topics are recorded to a dedicated separate bag (`rosbag_*_imu`) on its own CPU core to prevent IMU starvation from LiDAR write bursts

- Color projection onto the point cloud is done entirely in post-processing, not during live capture

- If the SDK capture daemon crashes during a session, the continuous mode loop detects it and stops the session gracefully

- RKO-LIO odometry requires an IMU — the system uses the Livox Mid360's built-in IMU (~200Hz); camera IMU is not available in SDK stitch mode

- Calibration is reloaded from calib.json at startup by default; set USE_EXISTING_CALIBRATION=true to skip this step

- A sync benchmark report (sync_benchmark.json) is automatically generated at the end of each session to validate sensor timing alignment

#### Sensor Timing & Synchronization

- All timestamps are hardware-originated — the Livox driver stamps LiDAR and IMU messages from the sensor's own clock, and RKO-LIO preserves those stamps through to the odometry output. The buffered odometry bridge forwards live messages with their original LIO header timestamp intact; only stale fallback messages (published when odometry has dropped out) use wall clock time

- **Host→Livox clock offset:** The MID360 hardware clock runs in a separate domain from the host system clock, producing a fixed offset of ~65ms between LiDAR `header.stamp` values and host-clock shutter timestamps (`t_before`). This offset is stable to ±0.3ms session-to-session and is measured automatically from bag metadata during reconstruction. It is applied to convert shutter times to the Livox clock domain before LiDAR window selection.

- **MID360 clock sync (RMC):** At startup, `livox_time_sync` (built from `livox_time_sync.cpp` using Livox SDK2) connects to the MID360 before the ROS driver starts and calls `SetLivoxLidarRmcSyncTime()` with a synthesised GPRMC sentence encoding the current UTC time. This sets the device's internal wall-clock reference. The point cloud `header.stamp` domain is unaffected — the ~65ms offset correction in `reconstruct_from_bag.py` remains necessary and is always applied.

- Scan centers are defined by camera frame timestamps. During reconstruction (post processing), each camera stamp is used to interpolate a pose from the bracketing pair of odometry samples (SLERP for rotation, linear for translation). The interpolation bracket half-width — half the gap between the two surrounding odom samples — bounds the worst-case pose error at each scan centre. At ~10 Hz odometry this is typically ~50ms

- Camera frames whose timestamps fall outside the odometry window (before the first or after the last odom sample) cannot be interpolated and are filtered out during reconstruction to avoid clamped extrapolation errors

- Per-frame motion compensation is applied to each LiDAR scan: individual LiDAR returns within a scan are de-skewed using interpolated poses across the scan duration before the scan is projected into world frame

- The Livox Mid360 IMU publishes at ~200 Hz using best-effort QoS (`SensorDataQoS`), matching RKO-LIO's subscriber. A QoS mismatch (reliable publisher vs best-effort subscriber) will cause IMU starvation and degrade odometry from ~10 Hz to ~6 Hz — the benchmark will report POOR in this case

- The sync benchmark measures five quantities: raw inter-message gaps per topic, interpolation residual (odom bracket half-width at each scan centre), odom coverage fraction over the session window, per-topic arrival jitter (std of inter-message gaps), and IMU soft-sync confidence and residual. Overall quality is rated GOOD / OK / POOR based on mean bracket half-width against a 33 ms threshold

- **Typical timing results (X5 + MID360, continuous mode):**
  - Host→Livox clock offset: ~65ms (stable, auto-measured each session)
  - Shutter → nearest LiDAR frame: mean ~8–12ms, max ~23ms
  - Positional error at 0.5 m/s: ~0.4–0.6 cm

#### Post-Processing Pipeline

- `imu_sync.py` — reads both IMU gyroscope streams from the dedicated IMU bag (falling back to the main bag), reconstructs monotonic camera IMU timestamps, auto-selects the best-correlated axis pair, and estimates any residual clock offset via FFT cross-correlation. If confidence ≥ 0.7 the offset is written to `sync_offset.json`; otherwise `delta_t_s` is written as `0.0` so the file is a safe no-op. Run automatically before reconstruction in continuous mode

- `reconstruct_from_bag.py` — replays the session bag, loads `sync_offset.json` (continuous mode only) and applies `delta_t_s` to camera timestamps only when confidence ≥ 0.7 — below that threshold the correction is skipped and a warning is printed. In SDK stitch mode (`--sdk-stitch`), scan centres come from `.insp` capture_time sidecars (preferred), `/camera/shutter_time` bag messages, or .insp filename RTC timestamps (fallback). The host→Livox clock offset (~65ms, stable ±0.3ms) is measured from bag metadata by computing `median(bag_receipt_time - lidar_header_stamp)` over 200 LiDAR frames and applied to convert host-clock shutter times to Livox hardware time for correct LiDAR window alignment. For `single_fisheye` mode, `.insp` files are promoted from `.sdk_shot_N/` directories, stitched to full 360° ERPs (with blank rear hemisphere), masked using the per-hardware mask (`lidar_mask_single_x5.png`), and then colorized. For `dual_fisheye`, the same pipeline applies with the dual mask.

- `exact_match_fusion.py` — projects `sensor_lidar.ply` into the equirectangular image using the extrinsic calibration (T_camera_lidar), samples RGB from the masked panorama (RGBA with alpha channel), and writes `sensor_colored_exact.ply`. Points projecting onto masked-out regions (alpha < 128) are discarded — this excludes the scanner body, nadir, and (in single_fisheye mode) the blank rear hemisphere. No EIS correction is applied — each scan uses its own ERP which is already in the correct camera-frame orientation (DYNAMICSTITCH, per-shot IMU).

- `align_scan_session_posegraph.py` — loads `world_lidar.ply` for each scan at 5 cm voxel resolution, transforms all clouds to relative-to-first frame using trajectory poses, then runs leave-one-out ICP (each scan vs merged reference of all others) over 1 pass by default to find small residual drift corrections. Corrected absolute poses are written to `trajectory_icp_refined.json`. Typical improvement: ~20–25% reduction in inter-scan median NN distance.

- `merge_with_trajectory.py` — applies the full rigid transform from `trajectory_icp_refined.json` (falling back to `trajectory.json`) to each sensor-frame colored PLY and concatenates them into a single world-frame merged cloud. ICP-refined poses are already in relative-to-first frame and applied directly; raw trajectory poses are in absolute odom frame and have `T_first_inv` applied first.

#### Process & Worker Management

- Each sensor node (camera driver, LiDAR driver, RKO-LIO, rosbag recorder, trajectory recorder, etc.) runs as a dedicated OS process

- CPU affinity is managed via `taskset` in addition to nice/renice — the Livox driver is pinned to cores 0–1 (nice −5) to prevent UDP packet drops, the main bag recorder runs on cores 2–3 (nice +10), and the dedicated IMU bag recorder runs on core 3 (nice +5). RKO-LIO gets highest scheduling priority (nice −15)

- All PIDs are tracked and bulk-terminated on exit via a trap cleanup handler bound to SIGINT, SIGTERM, and EXIT

- The trajectory recorder is given a graceful shutdown window to flush any pending scan saves before being killed

- There is no thread pool or worker queue — OS-level process isolation and nice values are the sole concurrency control mechanism

---

## ATLAS Mobile Scanner (iOS)

*An iOS companion app for capturing 3D scenes using iPhone LiDAR, iPhone camera, and optionally multiple rigidly-mounted Insta360 cameras. Outputs COLMAP-compatible datasets in the same format as the desktop ATLAS scanner for ingestion into downstream 3DGS pipelines.*

> *This app lives in the `mobile/` subdirectory on the `main` branch.*

![ATLAS Mobile App](assets/media/atlas_mobile_depth.png "ATLAS Mobile App")

![ATLAS Mobile Capture](assets/media/atlas-mobile-capture.PNG "ATLAS Mobile Capture")

![ATLAS Mobile Heatmap](assets/media/atlas-mobile-heatmap.PNG "ATLAS Mobile Heatmap")

![ATLAS Mobile Point Cloud](assets/media/atlas-mobile-pointcloud.PNG "ATLAS Mobile Point Cloud")

### Motivation

- The desktop Atlas scanner requires a full compute unit, Livox Mid-360, and tethered Insta360 — ideal for high-quality terrestrial scanning but not portable for quick captures
- iPhone 14 Pro and later models include a LiDAR sensor (256×192, ~5m range) and high-quality pinhole camera (12MP) — sufficient for lightweight scene capture when combined with AI-enhanced depth completion
- By rigidly mounting an Insta360 to the iPhone and reusing Atlas's calibration + COLMAP export pipeline, we get a portable capture rig that produces datasets compatible with the existing splat-toolbox pipeline
- AI depth enhancement (PromptDA + StableNormal) bridges the gap between iPhone LiDAR's sparse output and the Livox's dense point clouds

### Hardware

- iPhone 14 Pro (or later Pro model with LiDAR)
    - dToF LiDAR: 256×192, ~5m range
    - Wide camera: 12MP pinhole, intrinsics from `ARCamera.intrinsics`
    - IMU: accelerometer + gyroscope
- Insta360 camera(s), rigidly mounted via bracket/cage
    - Primary: [Insta360 X5](https://www.insta360.com/product/insta360-x5) — 8K/72MP ERP
    - Also supports: X6, X4, X3, ONE RS (configured in `multi_camera.yaml`)
    - Connected via WiFi (Direct WiFi / AP mode)
- Physical mount/cage rigidly attaching Insta360 to iPhone
    - Must not occlude iPhone LiDAR sensor, iPhone wide camera, or Insta360 lenses
    - Fixed 6-DOF extrinsic calibrated using the same procedure as desktop Atlas

### Architecture

```
┌──────────────────────────────────────────────────────────┐
│                   Atlas Mobile (Swift/iOS)                 │
├─────────────────────────┬────────────────────────────────┤
│     ARKitCapture        │   Insta360CaptureManager       │
│  - ARSession            │   - Multi-device WiFi mgmt     │
│  - sceneDepth (LiDAR)  │   - Per-camera state machine   │
│  - smoothedSceneDepth   │   - CameraInstance[] (N cams)  │
│  - confidenceMap        │   - Per-camera clock offset    │
│  - 6DoF pose tracking   │   - Parallel capture trigger   │
├─────────────────────────┴────────────────────────────────┤
│                CaptureSessionManager                      │
│  - Temporal anchor pattern (Insta360 shutter = ref)      │
│  - ARKit pose at shutter moment                          │
│  - MaskManager (per-camera occlusion masks)              │
├──────────────────────────────────────────────────────────┤
│     DataRecorder              │     COLMAPExporter        │
│  - raw/ (depth, RGB, pose)   │  - cameras.bin/images.bin │
│  - Per-camera ERP download   │  - ERP → face tiles       │
│  - trajectory.json           │  - Rig model (rigs.bin)   │
│  - masks/                    │  - Depth maps (uint16 mm) │
└──────────────────────────────┴───────────────────────────┘
```

### Output Format

The app produces a COLMAP-compatible dataset matching the desktop Atlas scanner output:

| Output | Format | Description |
|--------|--------|-------------|
| iPhone RGB frames | JPEG | `colmap/images/face_iphone/scan_NNN.jpg` |
| Insta360 face tiles | JPEG | `colmap/images/face_XX/scan_NNN.jpg` (8 faces per camera) |
| Masks | PNG (alpha) | `colmap/masks/face_XX/mask.png` — mount, nadir, cross-camera occlusion |
| COLMAP model | Binary | `colmap/sparse/0/{cameras,images,points3D,rigs,frames}.bin` |
| Depth maps | uint16 PNG (mm) | `colmap/depth_images/face_iphone/scan_NNN.png` |
| Raw LiDAR depth | Float32 binary | `raw/iphone/scan_NNN/depth.bin` (256×192) |
| Raw confidence | uint8 binary | `raw/iphone/scan_NNN/confidence.bin` |
| Poses | JSON | `raw/iphone/scan_NNN/pose.json` (4×4 transform + intrinsics) |
| Trajectory | JSON | `raw/trajectory.json` (all ARKit poses) |
| Enhanced depth | uint16 PNG (mm) | `enhanced/depth_dense/scan_NNN.png` (PromptDA, offline) |
| Normal maps | PNG (RGB-encoded) | `enhanced/normals/scan_NNN.png` (StableNormal, offline) |

Camera models: `PINHOLE` (fx, fy, cx, cy) for iPhone, `SIMPLE_PINHOLE` (f, cx, cy) for Insta360 face tiles — same as desktop Atlas.

### Calibration

Extrinsic calibration runs **on-device** in the iOS app — no host computer required.

1. Start a session, point the rig at a textured scene
2. Navigate to **Calibration** tab
3. Enter physical mount measurements (forward/left/up in inches)
4. Tap **Capture Frame** 3–5 times from slightly different positions
5. Tap **Run Optimisation** — Nelder-Mead 6-DOF refinement runs on-device
6. Review the verification overlay (edge alignment + depth dots)
7. Tap **Save to Device** — writes refined extrinsic to `Documents/atlas_sessions/multi_camera.yaml`

The saved `multi_camera.yaml` is automatically loaded by the app on next launch (takes priority over the bundled default). The same file is included in every exported session so the offline pipeline uses the correct extrinsic.

Calibration stored in `Documents/atlas_sessions/multi_camera.yaml` (same format as desktop `fusion_calibration.yaml`).

### Offline Enhancement Pipeline

Three export modes are available after each session:

| Mode | Where it runs | What it produces |
|---|---|---|
| **COLMAP Only** (default) | On-device, instant | `colmap/sparse/0/` binary model — ready for splat-toolbox |
| **Full On-Device** | On-device via CoreML (ANE) | COLMAP + dense depth (PromptDA) + normals (StableNormal YOSO) |
| **Host Processing** | GPU workstation via `enhance_server.py` | COLMAP + full PromptDA ViT-L + StableNormal diffusion refinement |

The export sheet appears automatically after ending a session, and is also accessible from the Sessions list via long-press on any session.

```
Capture (iPhone)
  └─ End Session
       ├─ COLMAP Only      → colmap/ ready immediately
       ├─ Full On-Device   → CoreML PromptDA + StableNormal YOSO on ANE
       └─ Host Processing  → ZIP upload → enhance_server.py → download results
```

#### Host processing setup

```bash
# On workstation (same WiFi network as iPhone)
cd mobile/offline_pipeline
bash setup.sh          # first time only
python3 enhance_server.py
# Prints: Local IP: http://192.168.1.X:8765
# Enter this URL in the app under Host Processing mode
```

#### X5 recorded separately (no rig)

When the Insta360 X5 was recorded on its own (the app never connected to it, so the iPhone and
the X5 share no clock), `offline_pipeline/separate_x5` builds a splat training zip from the
session export plus the X5 `.insv` video or stills. It registers the X5 from the images; setup,
the command and the review steps are in `offline_pipeline/separate_x5/README.md`.

#### On-device CoreML models

Run once on a Mac to convert PromptDA and StableNormal to CoreML:

```bash
cd mobile/offline_pipeline
pip install coremltools>=7.0   # first time only
python3 convert_models.py --output-dir ../AtlasMobile/AtlasMobile/Resources/
# Outputs: AtlasMobile/AtlasMobile/Resources/PromptDA.mlpackage   (~400 MB)
#          AtlasMobile/AtlasMobile/Resources/StableNormal.mlpackage (~900 MB)
```

**Headless / XcodeGen builds:** The `.mlpackage` directories are placed inside the
`AtlasMobile/` source tree, so XcodeGen includes them automatically via the
`sources: [{path: AtlasMobile}]` rule in `project.yml`. Just regenerate and build:

```bash
cd mobile/AtlasMobile
/path/to/xcodegen generate --spec project.yml
xcodebuild archive ...   # models are bundled in the app
```

**Xcode GUI:** Alternatively, drag both `.mlpackage` folders into the Xcode project
navigator and check "Add to targets: AtlasMobile."

`PostProcessingManager.swift` loads them at runtime via
`Bundle.main.url(forResource:withExtension:"mlpackage")`. The "Full On-Device" export
mode shows model availability — both should appear as "Ready" once bundled.

> **Note:** This adds ~1.3 GB to the app binary. Use "Host Processing" mode with
> `enhance_server.py` if binary size is a concern.

### Masks

Per-camera masks exclude occluded regions from feature matching, depth projection, and 3DGS training:

| Occlusion source | Affected sensor | Mask location |
|------------------|----------------|---------------|
| Mount/cage hardware | iPhone wide camera | `masks/iphone_wide.png` |
| iPhone + mount | Insta360 cameras | `masks/insta360_primary.png` |
| Tripod/monopod | Insta360 cameras | Included in ERP mask (nadir region) |
| Secondary camera | Each Insta360 | Included in respective ERP mask |

Source masks are in sensor-native resolution (ERP for Insta360, pinhole for iPhone). During COLMAP export, ERP masks are sliced into per-face-tile masks using the same projection as the image tiles.

### Local Development Setup

See [`mobile/docs/setup-and-testing.md`](mobile/docs/setup-and-testing.md) for full iOS app setup, SDK embedding, device provisioning, and per-phase validation.

### Specification

See [`mobile/docs/spec.md`](mobile/docs/spec.md) for the full technical specification.
