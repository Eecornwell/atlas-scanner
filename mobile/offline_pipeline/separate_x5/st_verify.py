#!/usr/bin/env python3
"""Stage verify: check_upload.py on the zip (binary model, image names, masks, depth), a JPEG quality
sample (all-ones quantisation tables = quality 100), and the depth-vs-SfM agreement (quality.depth_vs_sfm;
a warning only). Writes the build record <zip without .zip>.build.json next to the zip: tool version,
settings, inputs, every stage report and the command that rebuilds the zip.
Gate: check_upload and the JPEG sample pass."""
import datetime
import glob
import io
import json
import os
import random
import subprocess
import sys
import zipfile

from PIL import Image

import common
import quality

STAGE = 'verify'
# iPhone SfM observations more than 10% off the zip's depth: 5.1% on bathroom 'before', 6.0% on 'demo',
# 10.8% on 'after' (a door moved between the passes, a large mirror, a glass shower door)
DEPTH_WARN_PCT = 10.0
MACHINE = ('python_pycolmap', 'python_open3d', 'colmap_root', 'ffmpeg_dir', 'ffmpeg_hwaccel', 'yolo_weights', 'tdn_dir')


def describe(p):
    out = dict(path=p)
    if os.path.isfile(p):
        st = os.stat(p)
        out.update(bytes=st.st_size, modified_utc=datetime.datetime.fromtimestamp(
            st.st_mtime, datetime.timezone.utc).isoformat(timespec='seconds'))
    elif os.path.isdir(p):
        n = s = 0
        for r, _, fs in os.walk(p):
            for f in fs:
                n += 1
                s += os.path.getsize(os.path.join(r, f))
        out.update(files=n, bytes=s)
    else:
        out.update(missing=True)
    return out


def rebuild_command(cfg):
    import build   # DEFAULTS only; build.main() is not run
    sets = []
    for k, v in sorted(cfg.items()):
        if k in ('work', 'session', 'x5', 'out_zip') or k in MACHINE or build.DEFAULTS.get(k) == v:
            continue
        s = v if isinstance(v, str) else json.dumps(v)
        sets.append(f'{k}={s}')
    q = lambda s: f'"{s}"' if ' ' in s else s
    cmd = [q(cfg['python_pycolmap']), q(os.path.join(common.HERE, 'build.py')), '--work', q(cfg['work']),
           '--session', q(cfg['session']), '--x5', q(cfg['x5']), '--out', q(cfg['out_zip'])]
    return ' '.join(cmd + (['--set'] + [q(s) for s in sets] if sets else []))


def main():
    cfg = common.work_arg()
    z = cfg['out_zip']
    r = subprocess.run([sys.executable, os.path.join(common.HERE, 'check_upload.py'), z], capture_output=True, text=True)
    print(r.stdout.strip())
    common.gate(r.returncode == 0, STAGE, 'check_upload.py failed (see above)')
    fps = {ln.split()[1].rstrip(':'): ln.split()[-1] for ln in r.stdout.splitlines() if ln.strip().startswith('fingerprint')}
    zf = zipfile.ZipFile(z)
    imgs = [n for n in zf.namelist() if n.startswith('images/')]
    random.seed(0)
    bad = []
    for n in random.sample(imgs, min(40, len(imgs))):
        q = Image.open(io.BytesIO(zf.read(n))).quantization
        if any(max(t) > 1 for t in q.values()) and int(cfg['jpeg_quality']) >= 100:
            bad.append(n)
    common.gate(not bad, STAGE, f'{len(bad)} sampled JPEGs are not quality 100, e.g. {bad[:2]}')

    md = common.path(cfg, 'verify_model', '.')
    for fn in ('cameras.bin', 'images.bin', 'points3D.bin'):
        with open(os.path.join(md, fn), 'wb') as f:
            f.write(zf.read(f'sparse/0/{fn}'))
    dv = quality.depth_vs_sfm(zf, md)
    for g, d in dv.items():
        print(f'depth vs SfM, {g}: {d["observations"]} observations, |depth/z - 1| median {d["median_pct"]}%, '
              f'> 10% off: {d["over_10pct"]}%', flush=True)
    warn = dv.get('iphone', {}).get('over_10pct', 0) > DEPTH_WARN_PCT
    if warn:
        print(f'WARNING: {dv["iphone"]["over_10pct"]}% of the iPhone feature points disagree with the depth by more '
              f'than 10% (good captures: 5-6%). Something changed between the iPhone and X5 passes, or mirrors or '
              f'glass confuse the LiDAR; expect floaters there (README, Troubleshooting).', flush=True)

    stages = {}
    for p in sorted(glob.glob(os.path.join(cfg['work'], 'stages', '*.json'))):
        with open(p, encoding='utf-8') as f:
            stages[os.path.splitext(os.path.basename(p))[0]] = json.load(f)
    record = dict(
        created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        zip=describe(z), crc32=fps, tool=dict(dir=common.HERE, git=common.tool_version()),
        inputs=dict(session=describe(cfg['session']), x5=describe(cfg['x5'])),
        settings={k: v for k, v in cfg.items() if k != 'work'}, work=cfg['work'], stages=stages,
        verify=dict(depth_vs_sfm=dv, jpeg_sampled=min(40, len(imgs)), depth_warning=warn),
        rebuild=rebuild_command(cfg),
        note='settings marked machine-specific (interpreters, COLMAP, ffmpeg, weights, tdn_dir) are left out of '
             'rebuild; they do not change the result')
    rec_path = os.path.splitext(z)[0] + '.build.json'
    with open(rec_path, 'w', encoding='utf-8') as f:
        json.dump(record, f, indent=1)
    print(f'build record: {rec_path}', flush=True)
    common.report(cfg, STAGE, dict(zip=z, images=len(imgs), jpeg_sampled=min(40, len(imgs)),
                                   depth_iphone_over_10pct=dv.get('iphone', {}).get('over_10pct'),
                                   depth_x5_over_10pct={g: d['over_10pct'] for g, d in dv.items() if g != 'iphone'},
                                   depth_warning=warn, record=rec_path))


if __name__ == '__main__':
    main()
