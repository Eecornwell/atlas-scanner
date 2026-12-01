#!/usr/bin/env python3
"""Build a splat training zip from an AtlasMobile iPhone session plus a separately recorded Insta360
X5 (an .insv video, or a folder of raw dual-fisheye stills). Fallback for captures where the X5 was
not rigged to the iPhone (no shared clock): the X5 is registered from the images.

    python build.py --work <dir> --session <session.zip|folder> --x5 <VID_..._00_.insv|stills folder>
                    [--out <zip>] [--from <stage>] [--only <stage>] [--set key=value ...]
    python build.py --work <dir> --check [--session ... --x5 ...]    # preflight only, changes nothing

Each stage writes <work>/stages/<stage>.json when it passes; a rerun skips finished stages, so a crash
or a failed check resumes where it stopped (--from <stage> reruns from there). A stage that fails a
quality check exits with code 2 and prints why; nothing after it runs. Logs: <work>/logs/<stage>.log,
and one line per invocation in <work>/logs/build_history.jsonl. The verify stage writes a build record
<zip>.build.json next to the zip.
Settings: DEFAULTS below < settings.local.json next to this file (per machine, git-ignored)
< <work>/config.json (saved by the first run) < --set. See README.md.
"""
import argparse
import datetime
import json
import os
import subprocess
import sys
import time

import common
import preflight

HERE = os.path.dirname(os.path.abspath(__file__))
LOCAL = os.path.join(HERE, 'settings.local.json')

DEFAULTS = dict(
    # tools (per machine: put overrides in settings.local.json)
    python_pycolmap=r'C:\Python312\python.exe',          # requirements-pycolmap.txt
    python_open3d=r'C:\Program Files\Python38\python.exe',  # requirements-open3d.txt
    colmap_root=r'D:\COLMAP-3.9.1-windows-cuda',        # COLMAP 3.9.1 Windows CUDA build (bin\, lib\)
    ffmpeg_dir='',                  # folder with ffmpeg.exe and ffprobe.exe; '' = PATH
    ffmpeg_hwaccel='cuda',          # '' = decode HEVC on the CPU
    yolo_weights='yolo11x-seg.pt',  # a file; a bare name is downloaded into weights\ on first use
    # X5 frames from a video: the sharpest lens pair in each window, about pairs_target pairs
    pairs_target=300, sample_fps=6.0,
    jpeg_quality=100,
    # masks: fisheye field (deg from the axis), static-rig test, YOLO confidence on the fisheyes
    disc_deg=92.0, static_std=8.0, max_static=0.35, person_conf_fisheye=0.15,
    # COLMAP: 'pairs' (X5 within +-x5_window frames, iPhone with everything) or 'exhaustive'
    matching='pairs', x5_window=12,
    # align: iPhone centres further than this from ARKit are dropped
    outlier_m=0.15,
    # select: blur is judged against the +-5 neighbouring frames and only down-weighted (plain walls stay)
    blur_rel=0.5, blur_weight=0.25,
    # temporal denoise (video): source frames on each side, weight scale, output folder ('' = <work>\images_tdn)
    tdn_radius=3, tdn_sigma=6.0, tdn_dir='',
    # output views (before/demo v3 rules); ram_gb = dn-splatter cache budget, sets the frame count
    view_f=820.0, view_tilt=60.0, overlap_deg=3.0, ram_gb=100.0,
    # gates
    min_iphone_registered=0.8, min_x5_registered=0.6, max_arkit_offset_m=0.05, max_ba_error_px=1.5,
    max_x5_check_px=5.0,
)
INPUTS = ('session', 'x5', 'out_zip')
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


def keep_awake():
    """Windows: ask the system not to sleep from idle while the build runs; cleared when build.py exits.
    A closed lid, the power button or a manual sleep still pause the build. Returns True if accepted."""
    if os.name != 'nt':
        return False
    try:
        import ctypes
        ES_CONTINUOUS, ES_SYSTEM_REQUIRED = 0x80000000, 0x00000001
        return bool(ctypes.windll.kernel32.SetThreadExecutionState(ES_CONTINUOUS | ES_SYSTEM_REQUIRED))
    except (AttributeError, OSError):
        return False


def history(work, **rec):
    with open(os.path.join(work, 'logs', 'build_history.jsonl'), 'a', encoding='utf-8') as f:
        f.write(json.dumps(dict(utc=datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'), **rec))
                + '\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--work', required=True)
    ap.add_argument('--session')
    ap.add_argument('--x5')
    ap.add_argument('--out')
    ap.add_argument('--from', dest='start')
    ap.add_argument('--only')
    ap.add_argument('--set', nargs='*', default=[], metavar='KEY=VALUE')
    ap.add_argument('--check', action='store_true', help='preflight only: interpreters, packages, COLMAP, ffmpeg, '
                                                          'weights, inputs, disk; changes nothing')
    a = ap.parse_args()
    work = os.path.abspath(a.work)
    cp = os.path.join(work, 'config.json')
    cfg = dict(DEFAULTS)
    for src in (LOCAL, cp):
        if os.path.isfile(src):
            with open(src, encoding='utf-8') as f:
                extra = json.load(f)
            unknown = sorted(set(extra) - set(DEFAULTS) - set(INPUTS))
            if unknown:
                sys.exit(f'{src}: unknown settings {unknown}')
            cfg.update(extra)
    for k, v in (('session', a.session), ('x5', a.x5), ('out_zip', a.out)):
        if v:
            cfg[k] = os.path.abspath(v)
    for kv in a.set:
        k, sep, v = kv.partition('=')
        if not sep or k not in DEFAULTS:
            sys.exit(f'--set {kv}: unknown setting; settings: {sorted(DEFAULTS)}')
        cfg[k] = parse_value(v)
    cfg.setdefault('out_zip', os.path.join(work, os.path.basename(work.rstrip('\\/')) + '-x5-dnsplatter.zip'))
    cfg['work'] = work
    names = [s[0] for s in STAGES]
    for n in (a.start, a.only):
        if n and n not in names:
            sys.exit(f'unknown stage {n}; stages: {names}')
    ver = common.tool_version()
    print('tool: ' + (f'{HERE} at commit {ver["commit"][:10]}' + (f', {ver["uncommitted"]} uncommitted file(s)'
                                                                  if ver['uncommitted'] else '') if ver else
                      f'{HERE} (not in git)'), flush=True)
    if a.check:
        sys.exit(1 if preflight.check(cfg, full=True) else 0)
    for k in ('session', 'x5'):
        if k not in cfg:
            sys.exit(f'--{k} is required on the first run')
    if preflight.check(cfg, full=False):
        sys.exit('preflight failed (above); python build.py --work ... --check shows more')
    os.makedirs(os.path.join(work, 'logs'), exist_ok=True)
    with open(cp, 'w', encoding='utf-8') as f:
        json.dump({k: v for k, v in cfg.items() if k != 'work'}, f, indent=1)
    history(work, event='start', argv=sys.argv[1:], tool=ver)
    if keep_awake():
        print('asked Windows not to sleep while the build runs (a closed lid still sleeps)', flush=True)

    run = names[names.index(a.start):] if a.start else names
    if a.only:
        run = [a.only]
    env = common.tool_env(cfg)
    t_all = time.time()
    for name, interp, script in STAGES:
        rp = os.path.join(work, 'stages', name + '.json')
        if name not in run:
            continue
        if not (a.start or a.only) and os.path.isfile(rp) and json.load(open(rp)).get('status') == 'ok':
            print(f'== {name}: done before, skipped')
            continue
        if (a.start or a.only) and os.path.isfile(rp):
            os.remove(rp)
        log = os.path.join(work, 'logs', name + '.log')
        print(f'== {name} ({os.path.basename(cfg[interp])} {script}), log {log}', flush=True)
        t0 = time.time()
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
            history(work, event='stopped', stage=name, reason='gate', seconds=round(time.time() - t_all))
            sys.exit(f'stopped at {name} after {dt:.0f} s: a quality check failed (see above / {log})')
        if p.returncode != 0 or not os.path.isfile(rp):
            history(work, event='stopped', stage=name, reason=f'crash (exit {p.returncode})', seconds=round(time.time() - t_all))
            sys.exit(f'stage {name} crashed (exit {p.returncode}) after {dt:.0f} s; see {log}. '
                     f'Fix it, then rerun the same command to resume.')
        print(f'== {name}: {dt:.0f} s', flush=True)
    history(work, event='done', stages=run, seconds=round(time.time() - t_all), out_zip=cfg['out_zip'])
    print(f'done: {cfg["out_zip"]}')


if __name__ == '__main__':
    main()
