#!/usr/bin/env python3
"""Build a splat training zip from an AtlasMobile iPhone session plus a separately recorded Insta360
X5 (an .insv video, or a folder of raw dual-fisheye stills). Fallback for captures where the X5 was
not rigged to the iPhone (no shared clock): the X5 is registered from the images.

    python build.py --session <session.zip|folder> --x5 <VID_..._00_.insv|stills folder> --work <dir>
                    [--out <zip>] [--from <stage>] [--only <stage>] [--set key=value ...]

Each stage writes <work>/stages/<stage>.json when it passes; a rerun skips finished stages, so a crash
or a failed check resumes where it stopped (--from <stage> reruns from there). A stage that fails a
quality check exits with code 2 and prints why; nothing after it runs. Logs: <work>/logs/<stage>.log.
Settings live in <work>/config.json (defaults below; --set changes one).
"""
import argparse
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PY312 = r'C:\Python312\python.exe'
PY38 = r'C:\Program Files\Python38\python.exe'

DEFAULTS = dict(
    python_pycolmap=PY312,          # numpy, scipy, cv2, pycolmap >= 4.2
    python_open3d=PY38,             # numpy, cv2, open3d, ultralytics (YOLO)
    colmap_root=r'D:\COLMAP-3.9.1-windows-cuda',
    yolo_weights=r'C:\Users\eecorn\Downloads\bathroom-remodel\x5_insv\yolo11x-seg.pt',
    ffmpeg_hwaccel='cuda',
    # X5 frames from a video: sharpest lens pair in each window, about this many pairs
    pairs_target=300, sample_fps=6.0,
    jpeg_quality=100,
    # COLMAP: 'pairs' (X5 within +-x5_window frames, iPhone with everything) or 'exhaustive'
    matching='pairs', x5_window=12,
    # output views (before/demo v3 rules)
    view_f=820.0, view_tilt=60.0, overlap_deg=3.0, ram_gb=100.0,
    # gates
    min_iphone_registered=0.8, min_x5_registered=0.6, max_arkit_offset_m=0.05, max_ba_error_px=1.5,
)
STAGES = [  # name, interpreter key, script
    ('ingest', 'python_pycolmap', 'st_ingest.py'),
    ('masks', 'python_open3d', 'st_masks.py'),
    ('colmap', 'python_pycolmap', 'st_colmap.py'),
    ('align', 'python_pycolmap', 'st_align.py'),
    ('rig', 'python_pycolmap', 'st_rig.py'),
    ('lidar', 'python_open3d', 'st_lidar.py'),
    ('select', 'python_open3d', 'st_select.py'),
    ('denoise', 'python_open3d', 'st_denoise.py'),
    ('views', 'python_open3d', 'st_views.py'),
    ('color', 'python_open3d', 'st_color.py'),
    ('package', 'python_open3d', 'st_package.py'),
    ('verify', 'python_pycolmap', 'st_verify.py'),
]


def parse_value(v):
    try:
        return json.loads(v)
    except ValueError:
        return v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--work', required=True)
    ap.add_argument('--session')
    ap.add_argument('--x5')
    ap.add_argument('--out')
    ap.add_argument('--from', dest='start')
    ap.add_argument('--only')
    ap.add_argument('--set', nargs='*', default=[], metavar='KEY=VALUE')
    a = ap.parse_args()
    work = os.path.abspath(a.work)
    os.makedirs(os.path.join(work, 'logs'), exist_ok=True)
    cp = os.path.join(work, 'config.json')
    cfg = dict(DEFAULTS)
    if os.path.isfile(cp):
        cfg.update(json.load(open(cp, encoding='utf-8')))
    for k, v in (('session', a.session), ('x5', a.x5), ('out_zip', a.out)):
        if v:
            cfg[k] = os.path.abspath(v)
    for kv in a.set:
        k, v = kv.split('=', 1)
        cfg[k] = parse_value(v)
    cfg.setdefault('out_zip', os.path.join(work, os.path.basename(work.rstrip('\\/')) + '-x5-dnsplatter.zip'))
    for k in ('session', 'x5'):
        if k not in cfg:
            sys.exit(f'--{k} is required on the first run')
    json.dump(cfg, open(cp, 'w', encoding='utf-8'), indent=1)

    names = [s[0] for s in STAGES]
    for n in (a.start, a.only):
        if n and n not in names:
            sys.exit(f'unknown stage {n}; stages: {names}')
    run = names[names.index(a.start):] if a.start else names
    if a.only:
        run = [a.only]
    for name, interp, script in STAGES:
        rp = os.path.join(work, 'stages', name + '.json')
        if name not in run:
            continue
        if not (a.start or a.only) and os.path.isfile(rp) and json.load(open(rp)).get('status') == 'ok':
            print(f'== {name}: done before, skipped')
            continue
        if (a.start or a.only) and os.path.isfile(rp):
            os.remove(rp)
        if not os.path.isfile(os.path.join(HERE, script)):
            sys.exit(f'stage {name}: {script} is missing from {HERE}')
        if not os.path.isfile(cfg[interp]):
            sys.exit(f'stage {name}: interpreter {cfg[interp]} ({interp}) not found; set it with --set {interp}=PATH')
        log = os.path.join(work, 'logs', name + '.log')
        print(f'== {name} ({os.path.basename(cfg[interp])} {script}), log {log}', flush=True)
        t0 = time.time()
        env = dict(os.environ, PYTHONUNBUFFERED='1', PYTHONIOENCODING='utf-8')
        with open(log, 'w', encoding='utf-8') as lf:
            p = subprocess.Popen([cfg[interp], os.path.join(HERE, script), '--work', work], cwd=HERE, env=env,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8',
                                 errors='replace')
            for line in p.stdout:
                lf.write(line)
                lf.flush()
                print('   ' + line.rstrip(), flush=True)
            p.wait()
        dt = time.time() - t0
        if p.returncode == 2:
            sys.exit(f'stopped at {name} after {dt:.0f} s: a quality check failed (see above / {log})')
        if p.returncode != 0 or not os.path.isfile(rp):
            sys.exit(f'stage {name} crashed (exit {p.returncode}) after {dt:.0f} s; see {log}. '
                     f'Fix it, then rerun the same command to resume.')
        print(f'== {name}: {dt:.0f} s', flush=True)
    print(f'done: {cfg["out_zip"]}')


if __name__ == '__main__':
    main()
