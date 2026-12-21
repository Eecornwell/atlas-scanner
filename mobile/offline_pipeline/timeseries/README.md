# timeseries: align repeat scans of a space and package them as a time series

`align_series.py` takes several splats of the same space captured at different times (for example
before / demolition / after of a remodel) and puts them in one shared, upright coordinate frame. It
writes what the viewers need: aligned PLYs, a SuperSplat PLY sequence, and input frames for a 4D
GSAF (SuperSplat Studio). The tool was built and validated on the bathroom-remodel captures
(Nov–Dec 2026: AtlasMobile iPhone + LiDAR for before/demo, the `separate_x5` build for after).

```powershell
cd mobile\offline_pipeline\timeseries
$py = "C:\Program Files\Python38\python.exe"      # the open3d interpreter (requirements.txt)
& $py align_series.py <series.json> --stage register   # 1. transforms + report only
#    check <output>\report.md and <output>\overlays\*.png
& $py align_series.py <series.json> --stage bake       # 2. reuse the transforms, write splats
```

Running without `--stage` does both steps. Start from `series.example.json`. Relative paths in a
config are resolved against the config file's folder.

## Setup

- **Python:** install `requirements.txt` (tested with Python 3.8.3 and open3d 0.19.0). It's the same
  interpreter as `python_open3d` in `separate_x5`.
- **splat-transform** on PATH: `npm i -g @playcanvas/splat-transform` (tested v3.3.3). It's used for the
  compressed PLYs and the check renders. With `"compress": false, "renders": false` it isn't needed.
- **For GSAF only:** Lens Studio (free, Snap account) and any Python 3 for `grab_gsaf.py`.

## 1. What each scan needs

| Item | Required | Where it comes from |
|---|---|---|
| Splat `.ply` | yes | The trained splat. A SuperSplat-cleaned copy is fine, as long as you didn't move it in SuperSplat. |
| Init cloud | strongly recommended | **One** of: `cloud` = the trainer export's `sparse.ply`, with `transforms` = its `transforms.json`; **or** `colmap` = the dataset zip (or `sparse/0` folder) the splat was trained from. The script reads `points3D.bin` + `images.bin`. AtlasMobile session zips and `separate_x5` output zips both work. |
| Nothing | fallback | The scan is aligned on its own surface splats. That's a few cm less accurate, and the up direction has to be searched. |

The init cloud does two jobs. It is the geometry used for registration, and its camera poses give the
direction of gravity. Trainers write splats either in the COLMAP frame or in nerfstudio's axes
(x, z, −y), so the script finds out which by testing which mapping puts the cloud onto the splat's
surfaces. The `Cloud` column of the report shows the mapping it chose.

No COLMAP software runs. The registration is geometric (Open3D/numpy): floors, ceilings and wall
layout survive a remodel much better than image texture does. Cross-session SIFT matching on the
bathroom found only about 1 % real matches.

## 2. Config fields

```json
{
  "reference": "before",                  // scan the others are aligned to (usually the first)
  "output": "D:/atlas_work/series",
  "sessions": [                           // in time order: this is the sequence order
    {"name": "before", "splat": "...ply", "cloud": ".../sparse.ply", "transforms": ".../transforms.json"},
    {"name": "after",  "splat": "...ply", "colmap": ".../dataset.zip"},
    {"name": "x", "splat": "...", "up": "+z"},          // optional: gravity axis, when there's no cloud
    {"name": "y", "splat": "...", "initial": "m.json"}, // optional: start from a known 4x4 ("matrix")
    {"name": "z", "splat": "...", "initial": "m.json", "refine": false}  // use that matrix as is
  ],
  "options": {
    "scale": true, "scale_range": [0.9, 1.1],  // scans' metric scale can differ (bathroom demo: 1.081)
    "upright": true,       // output: y down (SuperSplat convention), walls on X/Z, room centre at 0
    "crop_margin": 1.0,    // drop splats > 1 m outside the scans' 0.5-99.5 % box; -1 = off
    "compress": true,      // .compressed.ply copies + a numbered SuperSplat sequence
    "renders": true,       // check_renders.jpg
    "sequence_prefix": "frame_",
    "gsaf_frames": {"hold": 6, "dissolve": 6, "out": "D:/atlas_work/series/gsaf_frames"}  // or null
  }
}
```

An `initial` matrix maps the source splat file to the reference splat file. To make one from a hand
alignment in SuperSplat, load both splats, move the source onto the reference, save the `.ssproj`,
and run:
`python ssproj_matrix.py project.ssproj --source <name part> --reference <name part> -o m.json`.

## 3. How the registration works

1. **Level:** each cloud is levelled using the floor/ceiling normals, starting from the camera-pose
   gravity. The room's wall directions are found from the sharpness of a plan-view projection.
2. **Coarse fit:** the search tries 4 × 90° yaw, scale in 1 % steps, and every plan offset (FFT
   correlation of wall occupancy), then matches the ceilings vertically. Without a gravity hint it tries
   all six axis directions as "up".
3. **Fine fit:** ICP at 8 → 4 → 2 cm, as a similarity transform (rotation, translation and scale).
4. **Bake:** `bake.py` applies the transform to the splats: positions, quaternions, log-scales, and SH
   bands 1–3 rotated. Every output is in the same upright frame, and floaters outside the shared box are cut.

## 4. Reading the report (`<output>/report.md`)

| Check | Good | Look closer when |
|---|---|---|
| Floor / ceiling Δ | within ±1 cm | over 3 cm, unless the floor or ceiling itself was rebuilt |
| Median residual | 2–4 cm | over 5 cm. Some residual is expected: walls really move during a remodel (drywall vs studs) |
| ≤2 cm | 30–50 % | under 20 % |
| Scale | 0.95–1.05 | outside that: often real (scan scale error); confirm with heights in the renders |
| Flags | none | "rotation ambiguous" (square rooms) or "low overlap" |

Then open `check_renders.jpg`, which has four views from the room centre per scan, plus 50/50 blends of
consecutive scans. Look at structure that didn't change, such as the door frame, window, hallway
cabinet and ceiling line. It should not look doubled in the blends. `overlays/<name>.png` shows the
clouds in plan and side view (blue = reference, red = aligned).

**If a scan is wrong:**
- **Wrong 90° orientation or wrong room match:** give it an `initial` matrix (`ssproj_matrix.py`) and
  run `--stage register` again.
- **No cloud and upside down:** set `"up"` for that scan.
- **Small leftover offset:** pass the corrected matrix as `initial` with `"refine": false`.

## 5. Outputs (`<output>/`)

| Path | Use |
|---|---|
| `aligned/<name>.ply` | full-quality aligned splats (SuperSplat, any viewer) |
| `aligned/<name>.compressed.ply` | ~4× smaller, same alignment |
| `sequence/<prefix><i>.compressed.ply` | drag the whole folder into SuperSplat to get a timeline (flipbook) |
| `transforms/<name>.json` | `matrix` = source file → output frame; reapply with `python bake.py <in.ply> <json> <out.ply>` |
| `gsaf_frames/` | input for Lens Studio's GSAF importer (hold + crossfade frames, see below) |
| `report.md`, `check_renders.jpg`, `overlays/` | the checks above |

## 6. From aligned scans to a 4D GSAF (SuperSplat Studio)

1. Set `gsaf_frames` in the config, or run
   `python make_gsaf_frames.py <out> --hold 6 --dissolve 6 --scans a=<output>/aligned/a.ply b=...`.
   For `N` scans that gives `N × (hold + dissolve)` frames, looping back to the first scan. The
   crossfades are opacity crossfades. `check_gsaf_frames.py <out>` verifies the folder.
2. In Lens Studio: Asset Browser → **+** → **Gaussian Splatting from .ply files**, then select all frame PLYs
   (not `frames.json`). Dragging PLYs in imports single splats instead. Settings: Ultra, Advanced on,
   Center 14, Scale 12, Color 8, Preserve Order off, Minimum Opacity 0.
3. Before closing Lens Studio, run `python grab_gsaf.py <name>.gsaf [--dest <folder>]`. It copies the file
   out of Lens Studio's temp project (`%TEMP%\LensStudio_*`).
4. Playback speed: Lens Studio writes no frame rate into the GSAF, so the published SuperSplat Viewer
   plays it at its default of **30 fps** (the editor's timeline fps setting is not published). Build the
   frames for 30 fps: seconds per scan = `hold / 30`, fade = `dissolve × repeat / 30`. For example,
   `--hold 90 --dissolve 6 --repeat 6` gives 3 s per scan and 1.2 s fades (378 frames for three scans,
   still only 21 distinct files on disk because repeats are hard links).

GSAF keeps base colour only (no view-dependent colour). Its position precision is set by the bounding
box, which is why the far-floater crop matters: before cropping, one bathroom floater 2 km out blurred
the whole room. Bathroom reference: 36 frames of three scans = 72 MB.

## 7. Gotchas

- **Disk space:** about 3 GB of GSAF frames and 1 GB of aligned PLYs per three ~1.5 M-splat scans.
  Point `output` at a drive with space.
- **Frame changes between trainings:** different trainings of the same scan can come out in different
  frames (COLMAP vs nerfstudio axes). The automatic cloud-frame check handles this. Don't mix a cloud
  from one dataset with a splat trained on another; the report warns when the cloud is > 10 cm from the splat.
- **Rebuild downstream files from this output:** outputs from different runs or hand alignments aren't
  in the same frame. Build every sequence or GSAF from this script's `aligned/`.

## Validation (2026-12-05, bathroom before / demo / after)

The automatic transforms agree with the earlier hand-checked alignment to within 1.6 cm (demo) and
0.3 cm (after). Floor/ceiling agree with before to within 0.2 cm (demo) and 0.1 / 2.7 cm (after).
Scales: demo 1.081, after 1.018. Run time: about 2 min to register, about 3 min to bake, compress
and render.
