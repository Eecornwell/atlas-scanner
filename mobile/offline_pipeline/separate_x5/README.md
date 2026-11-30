# separate_x5: iPhone session + separately recorded Insta360 X5 → splat training zip

Fallback for AtlasMobile captures where the X5 was **not** rigged to the iPhone: the app
never connected to the camera, or the X5 was recorded on its own walk. With no shared
clock, the X5 frames are registered from the images. Built from the bathroom-remodel
`before_v2` / `demo\v3` scripts (Nov 2026) and first run on `bathroom-remodel\after`.

```powershell
C:\Python312\python.exe build.py --work D:\atlas_work\<name> `
    --session <session_....zip or folder> `
    --x5 <VID_..._00_....insv  or a folder of raw dual-fisheye .jpg stills> `
    --out <output .zip>
```

Rerun the same command after a crash or a failed check: finished stages are skipped.
`--from <stage>` reruns from a stage, `--only <stage>` runs one, and
`--set key=value` changes a setting in `<work>/config.json` (defaults in `build.py`).
Logs are in `<work>/logs/<stage>.log`. A failed check stops the build with exit code 2
and a message saying why.

## Stages

| Stage | Python | Does | Stops if |
|---|---|---|---|
| ingest | 3.12 | Unpacks the session; reads the X5 factory lens model (Mei V6) from the file; video: sharpest lens pair per window (~`pairs_target` pairs); stills: split into two lens images | < 40 X5 frames |
| masks | 3.8 | Fisheye: lens field, static rig (pixels that never change), people (YOLO, 4 rotations); iPhone: people | static mask > 35% of a lens |
| colmap | 3.12 | COLMAP 3.9: iPhone PINHOLE (ARKit intrinsics) + X5 OPENCV_FISHEYE from the factory model; pairs (iPhone × all, X5 ± `x5_window` frames) or exhaustive; mapper | no model |
| align | 3.12 | Similarity to the ARKit iPhone centres (metres) | iPhone < 80% or X5 < 60% registered; median ARKit offset > 5 cm |
| rig | 3.12 | X5 frame poses with the factory lens b-from-a, then rig BA (pycolmap): X5 factory model fixed; iPhone poses and one iPhone focal (fx = fy) refined; then moved back onto the ARKit centres. The mapper's separate fx/fy can drift (fy/fx 1.0115 on `after`), which bends the model and leaves lens b ~7 px off | X5 or iPhone median error > 1.5 px; iPhone focal > 5% from ARKit; ARKit offset > 5 cm |
| lidar | 3.8 | LiDAR depth calibration, TSDF mesh, signed mesh-vs-SfM check | LiDAR/model scale off by > 15%; > 25% of the mesh flagged |
| select | 3.8 | Down-weights motion-blurred X5 lens frames (sharpness < `blur_rel` 0.5 × median of ±5 neighbours, gain × `blur_weight` 0.25; never dropped, so plain walls keep coverage); upright X5 views, one view per lens ray; greedy LiDAR-surface coverage within `ram_gb` | no usable view |
| denoise | 3.8 | Video only: temporal denoise of the selected lens frames (±`tdn_radius` 2 source frames, DIS flow, per-pixel weight exp(−(d/`tdn_sigma` 6)²)) into `tdn_dir` (default `<work>/images_tdn`); pixel-aligned with the raw frames, so the registration is reused | noise did not go down |
| views | 3.8 | Renders each view in memory: training mask (+ people on the upright view) and colour samples; `check_views.jpg` (removed people in red) | — |
| color | 3.8 | X5 → iPhone colour model (gains, per-frame exposure, vignetting) | model makes the held-out error worse |
| package | 3.8 | Renders the views again into the zip: JPEG q100, masks, depth (uint16 mm), binary `sparse/0` with SfM + LiDAR points | missing masks/depth, CRC |
| verify | 3.12 | `check_upload.py` + JPEG-quality sample | any check fails |

Python 3.8 (`C:\Program Files\Python38`) has open3d and ultralytics; Python 3.12 has
pycolmap ≥ 4.2. COLMAP 3.9.1 CUDA is at `D:\COLMAP-3.9.1-windows-cuda`. All of these are
settings (`python_open3d`, `python_pycolmap`, `colmap_root`, `yolo_weights`).

## Training

`RUN_RECON=false`, `MODEL=gsplat-depth` (starts from the LiDAR points) or `dn-splatter`
(reads `depth/`), `3dIsp=bilagrid` (the X5 auto-exposure swings), `enhanceDepth=false`,
`refinePoses=false`. The default `ram_gb=100` fits dn-splatter on a g6e.8xlarge.

## Disk

The X5 frames are JPEG q100 at full resolution (about 7 MB per lens image) on the work drive.
View images are never stored; the zip is written straight to `--out`.

## Review

Look at `masks_check.jpg` (fisheye masks) and `check_views.jpg` (people removed from the
views) before training. The fisheye person pass misses people squeezed at the lens edge;
the views stage finds them on the upright views.
