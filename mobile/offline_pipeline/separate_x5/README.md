# separate_x5: iPhone session + separately recorded Insta360 X5 → splat training zip

This is the fallback for AtlasMobile captures where the X5 was **not** rigged to the iPhone:
the app never connected to the camera, or the X5 was recorded on a separate walk. The two
have no shared clock, so the X5 frames are registered from the images. The tool was built from
the bathroom-remodel `before_v2` / `demo\v3` scripts (Nov 2026). Its reference run is the
bathroom `after` capture (below).

## Quick start

```powershell
cd mobile\offline_pipeline\separate_x5
# 1. check the setup and the inputs (changes nothing)
C:\Python312\python.exe build.py --work D:\atlas_work\<name> --check `
    --session <session_....zip or folder> --x5 <VID_..._00_....insv, or a folder of dual-fisheye .jpg stills>
# 2. build
C:\Python312\python.exe build.py --work D:\atlas_work\<name> `
    --session <session_....zip or folder> --x5 <...> --out <output .zip>
```

- A 4-minute video takes about 7 hours on the reference laptop (stage times below). Keep the
  laptop plugged in. The build asks Windows not to sleep while idle; a closed lid or a manual
  sleep still pauses it.
- After a crash or a failed check, rerun the same command: finished stages are skipped.
  - `--from <stage>` reruns from that stage.
  - `--only <stage>` runs one stage.
  - `--set key=value` changes a setting.
- Logs are in `<work>\logs\<stage>.log`. `<work>\logs\build_history.jsonl` gets one line per
  invocation: arguments, tool commit and result.
- Run the build in a terminal you keep open, or with `Start-Process ... -RedirectStandardOutput`
  and watch the logs. A reused IDE background terminal sometimes doesn't start the process.

## Setup

Tested on Windows 11 with an RTX 3080 Ti Laptop GPU (16 GB) and 32 GB RAM (2026-11-29):

| Needed | Tested version | Setting |
|---|---|---|
| Python with `requirements-pycolmap.txt` | 3.12.0, pycolmap 4.2.1 | `python_pycolmap`: runs `build.py` and the stages ingest, colmap, align, rig, verify |
| Python with `requirements-open3d.txt` (torch with CUDA first; see the file) | 3.8.3, open3d 0.19.0, ultralytics 8.3.159, torch 2.4.1+cu121 | `python_open3d`: masks, lidar, select, denoise, views, color, package |
| COLMAP Windows CUDA build ([releases](https://github.com/colmap/colmap/releases)) | 3.9.1 | `colmap_root`: the folder that holds `bin\colmap.exe` and `lib\` |
| ffmpeg and ffprobe with HEVC decoding (CUDA decoding optional) | BtbN `ffmpeg-master-latest-win64-gpl-shared` (2022-11) | `ffmpeg_dir` (`''` = PATH), `ffmpeg_hwaccel` (`''` = CPU decoding) |
| YOLO11x-seg person-segmentation weights | `yolo11x-seg.pt`, Ultralytics assets v8.3.0, sha256 `4e53a5f5…aa52d919c` | `yolo_weights`: a file path, or a bare name that is downloaded into `weights\` on first use |

- Both interpreter settings may point at one Python that has every package. That setup is
  untested.
- pycolmap must be 4.2 or newer: the rig stage uses its Rig, Frame and Sim3d API.
- Paths for a machine go in `settings.local.json` next to `build.py`. The file is git-ignored;
  copy `settings.local.example.json` to start one.
- Settings apply in this order, later ones winning:
  1. the defaults in `build.py`;
  2. `settings.local.json`;
  3. `<work>\config.json`, which the first run saves;
  4. `--set`.

  An unknown key is an error, so a typo can't be ignored silently.
- `--check` starts each interpreter, COLMAP and ffmpeg, and fetches the weights if needed.
  Every normal run also does a quick version: that files exist, plus a free-space warning.

## Inputs

- **Session:** an AtlasMobile session export, either the `session_<date>.zip` or the unpacked
  folder. It needs `colmap/images/face_iphone`, `colmap/depths` (LiDAR) and the ARKit model
  `colmap/sparse/0`, in metres.
- **X5:** either the `VID_<date>_00_<n>.insv` video, or a folder of raw dual-fisheye stills
  (`.jpg`, both lens circles side by side).
  - One `.insv` holds both lenses; `--check` confirms it has two video streams.
  - The `.lrv` file is a low-resolution preview and isn't used.

### Capture checklist

These come from what went wrong on the bathroom `after` capture:

- **Record the X5 straight after the iPhone, and move nothing in between.** The LiDAR mesh
  comes only from the iPhone pass. X5 views of anything moved (a door, a towel) are trained
  against the wrong depth.
- **Cover the same area with both.** X5 views that reach into hallways or other rooms have
  almost no LiDAR depth.
- **Keep yourself and the selfie stick out of mirrors.** Reflections aren't masked. Mirrors and
  clear glass also give wrong LiDAR depth.
- **Walk slowly and steadily.** The operator is masked automatically.

## Stages

| Stage | Python | Does | Stops if |
|---|---|---|---|
| ingest | 3.12 | Unpacks the session. Reads the X5 factory lens model (Mei V6) from the X5 file. Video: decodes both lens streams at `sample_fps` and keeps the sharpest pair in each window, about `pairs_target` pairs. Stills: splits each into its two lens images | < 40 X5 frames; < 20 iPhone photos |
| masks | 3.8 | Fisheye frames: masks the lens field (`disc_deg`), a static rig (pixels that never change) and people (YOLO on 4 rotations, `person_conf_fisheye`). iPhone photos: masks people | the static mask covers > `max_static` (35%) of a lens |
| colmap | 3.12 | COLMAP 3.9 with the iPhone as PINHOLE (ARKit intrinsics) and each X5 lens as OPENCV_FISHEYE from the factory model, principal points fixed. Matching: `pairs` (every iPhone photo with everything, X5 frames within ± `x5_window`) or `exhaustive`. Then the mapper | no model |
| align | 3.12 | Similarity transform onto the ARKit iPhone centres (metres). Centres more than `outlier_m` off are dropped | iPhone < 80% or X5 < 60% registered; median ARKit offset > 5 cm |
| rig | 3.12 | One pose per X5 frame, using the factory lens b-from-a. Then a rig BA (pycolmap): X5 factory model fixed; iPhone poses and **one** iPhone focal (fx = fy) refined; the model moved back onto the ARKit centres. Then the independent check (see Review) | X5 or iPhone BA error > `max_ba_error_px` (1.5); iPhone focal > 5% from ARKit; ARKit offset > 5 cm; independent check > `max_x5_check_px` (5 fisheye px) |
| lidar | 3.8 | LiDAR depth calibration, TSDF mesh using the refined focal, signed mesh-vs-SfM check | LiDAR/model scale off by > 15%; > 25% of the mesh flagged |
| select | 3.8 | Upright X5 views, one view per lens ray. Greedy LiDAR-surface coverage within the `ram_gb` budget. A lens frame sharper than `blur_rel` × the median of its ±5 neighbours counts fully; a blurrier one keeps only `blur_weight` of its coverage gain. Frames are never dropped, so plain walls keep their coverage | no usable view |
| denoise | 3.8 | Video only. Temporal denoise of both lenses of every selected frame: ± `tdn_radius` source frames, DIS optical flow, per-pixel weight exp(−(d/`tdn_sigma`)²), written to `tdn_dir`. The output is pixel-aligned with the raw frames, so the registration is reused | the noise did not go down |
| views | 3.8 | Renders each view in memory: its training mask (with people found on the upright view, 2 rotations) and its colour samples. Writes `check_views.jpg` | — |
| color | 3.8 | X5 → iPhone colour model: per-channel gains, per-frame exposure, vignetting | the model makes the held-out error worse |
| package | 3.8 | Renders the views again, straight into the zip: JPEG q100, masks, depth (uint16 mm) and a binary `sparse/0` with SfM + LiDAR points | missing masks or depth; zip CRC |
| verify | 3.12 | `check_upload.py`, a JPEG-quality sample and the depth-vs-SfM check (a warning only). Writes the build record | `check_upload` or the JPEG sample fails |

The settings people change most:
- `pairs_target`: more X5 frames;
- `ram_gb`: the frame budget (dn-splatter caches about 29 bytes per pixel);
- `matching` and `x5_window`: more matching;
- `tdn_dir`: denoised frames on another drive;
- `ffmpeg_hwaccel`.

Every setting is listed with its default and a comment in `DEFAULTS` in `build.py`.
`<work>\config.json` shows the values a build used.

## Outputs

- **`<out>.zip`**, ready to upload:
  - `images/<group>/<name>.jpg`, JPEG quality 100. The groups are `face_iphone` and
    `x5_lens<0|1>_<view>`.
  - `masks/<group>/<stem>.png`, plus a copy named like the image.
  - `depth/<group>/<stem>.png`: uint16 mm at 720×960.
  - `sparse/0`: a binary model with two PINHOLE cameras on one 1440×1920 canvas, the SfM points
    and the LiDAR points.
- **`<out>.build.json`**, next to the zip:
  - the tool commit and any uncommitted files;
  - the settings and the inputs (size, date);
  - every stage report, including the checks;
  - the zip's CRC fingerprints;
  - the command that rebuilds the zip.
- **In `<work>`:** `masks_check.jpg`, `check_views.jpg`, `stages\*.json`, `logs\`.

## Review before training

1. `masks_check.jpg` shows the fisheye masks.
2. `check_views.jpg` shows the views with the most people removed; removed people are tinted red.
   The fisheye person pass misses people squeezed at the lens edge. The views stage finds them
   on the upright views.
3. **Independent check** (rig stage: `x5_check_a_px`, `x5_check_b_px` in `stages\rig.json`). It
   triangulates points from the iPhone photos alone, then measures the raw X5 keypoints against
   them with the poses the zip uses.
   - The rig BA drops observations that disagree, so its own sub-pixel errors can hide a bent
     model. This check can't be hidden that way.
   - Good runs read about 2 fisheye px for each lens; the build stops above 5.
4. **Depth vs SfM** (verify stage: `depth_iphone_over_10pct`). It is the share of the iPhone
   feature points whose depth in the zip is more than 10% off.
   - Good captures: `before` 5.1%, `demo` 6.0%. `after` reads 10.8%.
   - Above 10% the stage prints a warning: expect floaters where the scene changed between the
     passes, or around mirrors and glass.
5. Compare the stage reports with the reference run below.

## Training

Train with `RUN_RECON=false` and one of these models:
- `MODEL=gsplat-depth`, which starts from the LiDAR points;
- `MODEL=dn-splatter`, which reads `depth/`.

Also set `3dIsp=bilagrid` (the X5 auto-exposure swings), `enhanceDepth=false` and
`refinePoses=false`. The default `ram_gb=100` fits dn-splatter on a g6e.8xlarge.

## Reruns and caches

- **Stages.** A stage is done when `stages\<stage>.json` says ok. `--from <stage>` deletes that
  stage's report and the later ones.
- **Long steps inside a stage** resume from what is on disk, but only if it was made from the
  same inputs. A marker file holds a fingerprint of the input files, the settings and the code
  that made the outputs. If it doesn't match, that step's outputs are deleted and made again.

  | Step | Marker | Covers |
  |---|---|---|
  | session unpack | `<work>\session.source` | the session zip |
  | X5 frames | `<work>\images\frames.inputs` | the X5 file, `pairs_target`, `sample_fps`, `jpeg_quality`, the frame-picking code |
  | COLMAP extract / match / map | `<work>\colmap\<step>.done` | images, masks, cameras, `matching`, `x5_window`, the COLMAP options |
  | denoised frames | `<tdn_dir>\tdn.inputs` | the video, `frames.csv`, `tdn_radius`, `tdn_sigma`, `jpeg_quality`, `st_denoise.py` |
  | view masks and colour samples | `<work>\masks_views\.inputs` | selection, poses, lens model, masks, X5 frames, mesh, weights, the view code |

  For example, `--from colmap --set matching=exhaustive` keeps the feature extraction but redoes
  the matching and the mapping.
- **Disk.** The clean rebuild of `after` (a 4-minute video) used 12.9 GB:
  - 7.8 GB for the work folder, of which COLMAP is 6.3 GB;
  - 3.1 GB for the denoised frames (`<work>\images_tdn`, or `tdn_dir`);
  - 2.0 GB for the zip.

  `--check` prints an estimate. The old zip is replaced only once the new one is complete.

## Troubleshooting

| Stops at | Message | What to do |
|---|---|---|
| ingest | only N X5 frames | The video is too short, or `pairs_target` is too low |
| masks | static mask covers N% of lens k | The camera barely moved, or something is fixed to the camera. Look at `static_lens<k>.png` |
| align | only N% of the X5 lens images registered | `--from colmap --set matching=exhaustive`, or `x5_window=24` |
| align | iPhone centres are N cm from ARKit | The mapper joined the scene wrongly. Read `colmap\colmap_map.log`, then try exhaustive matching |
| rig | iPhone focal N% from ARKit | The iPhone images don't match the session's camera. Check that the session export wasn't edited |
| rig | X5 lens k keypoints are N fisheye px from the points triangulated from the iPhone alone | The model is bent or the lens rig doesn't fit (see below). Raise `max_x5_check_px` only after you understand why |
| lidar | LiDAR/model depth ratio N | The model isn't in metres. Check the align stage |
| verify | WARNING: N% of the iPhone feature points disagree with the depth | A capture problem (see the capture checklist). The zip is still written |
| any | crash, disk full | Free space, or set `tdn_dir` to another drive, then rerun the same command |

**When the independent check fails:**
- In `logs\rig.log`, a lens whose "before BA" error is far above the other lens, together with
  a very large first-pass "filtered" count, means that lens's observations don't fit.
- Check that the `.insv` comes from the camera named in `lens_factory.json` (its serial), and
  that nothing moved between the passes.
- This is the failure the `after` capture had before the rig fix: the mapper had drifted the
  iPhone camera to fx 1379.6 / fy 1395.5.

## Reference run: bathroom `after`

The inputs were `session_2026-11-24_13-10-55.zip` (185 iPhone photos with LiDAR) and
`VID_20261124_132627_00_037.insv` (229 s, 3840² per lens, 29.97 fps). They were built twice
on the reference laptop:
- **First build:** 2026-11-26 to 11-29, in steps while the tool was being fixed. It produced
  `bathroom-after-x5-v2-dnsplatter.zip`.
- **Clean rebuild:** 2026-11-30, from an empty work folder with this version, in one command.

| Stage | First build | Clean rebuild | Time |
|---|---|---|---|
| ingest | 275 lens pairs (window 5 at 6 fps); 185 iPhone photos | the same frames, byte for byte | 11 min |
| masks | people cover a median 5.7% / 4.5% of each fisheye; 6 iPhone photos with people | identical | 12 min |
| colmap | registered 171/185 iPhone, 274 + 248 of 275 + 275 X5 images | 179/185, 275 + 202 | 1 h 40 min |
| align | ARKit offset 2.0 cm | 2.5 cm | < 1 min |
| rig | mapper iPhone fy/fx 1.0115 → one focal 1379.8 (ARKit 1359.4, +1.5%); BA error X5 0.58 px; ARKit offset 1.6 cm; independent check lens a 1.92, lens b 2.48 fisheye px | fy/fx 1.0164 → 1378.7 (+1.4%); 0.54 px; 1.6 cm; 1.83 and 2.79 px | 30 min |
| lidar | LiDAR/model 0.992; 3.9% of the mesh flagged | 0.993; 3.3% | 1–4 min |
| select | 171 iPhone + 1,168 X5 views; LiDAR surface seen 97.7%; 1 of 550 lens frames down-weighted for blur | 178 + 1,161; 97.8%; 1 of 550 | 2–4 min |
| denoise | 538 lens frames; noise 0.73 → 0.41 grey levels | 536; 0.80 → 0.43 | 70–80 min |
| views | trained area median 32% | 32% | 65–75 min |
| color | colour error lens a 23.4 → 14.2, lens b 20.8 → 15.2 | 24.1 → 15.4, 21.5 → 16.1 | 2–3 min |
| package | 1,339 frames; 162k SfM + 289k LiDAR points; 1.9 GiB | 1,339; 160k + 286k; 1.9 GiB | about 1 h |
| verify | check_upload PASS; depth vs SfM 10.8% (warning) | PASS; 12.6% (warning) | < 1 min |

- COLMAP's mapper isn't deterministic, so the registration counts differ between runs. Compare
  the gates and the two checks instead.
- The mapper drifted the iPhone focal again in the clean rebuild (fy/fx 1.0164), and the rig
  stage corrected it again.
- The times are compute times on mains power. The clean rebuild took 14.8 hours of wall time
  because the laptop slept and ran on battery.
- The remaining softness in this splat comes from the capture: see the capture checklist.

## History

- **2026-11-30.** A clean rebuild of `after` from an empty work folder reproduced the dataset
  (reference table). The build asks Windows not to idle-sleep.
- **2026-11-29.**
  - The rig stage refines one iPhone focal, with the iPhone poses free. On `after` the mapper's
    separate fx/fy had drifted to fy/fx 1.0115 and bent the model. That left X5 lens 1 at 6.8
    fisheye px against the iPhone; it is 2.5 px now.
  - New checks: the independent X5 check (a gate) and depth vs SfM (a warning).
  - Caches check their inputs; `--check` preflight; build record; `settings.local.json`.
  - The weights download by themselves; denoise radius 3.
- **2026-11-27.** Temporal denoise stage. Motion blur is judged against neighbouring frames and
  only down-weights a frame.
- **2026-11-26.** First version; first run on bathroom `after`.

## Third-party software

The tool uses these, under their own licences:

| Software | Licence |
|---|---|
| COLMAP and pycolmap | BSD-3-Clause |
| Open3D | MIT |
| Ultralytics YOLO and its weights | AGPL-3.0 |
| PyTorch | BSD-3-Clause |
| OpenCV | Apache-2.0 |
| NumPy, SciPy | BSD-3-Clause |
| Pillow | MIT-CMU |
| FFmpeg | LGPL or GPL, depending on the build |

The weights are downloaded on first use and are not part of the repo. `check_upload.py` is a
stand-alone (standard library) check of a training upload.
