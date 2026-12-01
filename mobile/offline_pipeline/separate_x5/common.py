"""Shared helpers for the separate-X5 dataset builder: config, paths, stage reports, gates, caches.
Standard library only (build.py imports it under any Python)."""
import hashlib
import json
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
GATE_EXIT = 2
YOLO_DEFAULT = 'yolo11x-seg.pt'


def load(work):
    with open(os.path.join(work, 'config.json'), encoding='utf-8') as f:
        cfg = json.load(f)
    cfg['work'] = os.path.abspath(work)
    return cfg


def inputs(cfg):
    """Resolved input paths written by the ingest stage."""
    with open(os.path.join(cfg['work'], 'inputs.json'), encoding='utf-8') as f:
        return json.load(f)


def path(cfg, *parts):
    p = os.path.join(cfg['work'], *parts)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    return p


def report(cfg, stage, data):
    """Stage result; the driver skips a stage whose report says ok."""
    p = path(cfg, 'stages', stage + '.json')
    with open(p, 'w', encoding='utf-8') as f:
        json.dump(dict(data, status='ok'), f, indent=1)
    print(f'[{stage}] ok: ' + ', '.join(f'{k}={v}' for k, v in data.items() if not isinstance(v, (dict, list))))


def gate(ok, stage, msg):
    """Stop the build with a clear reason when a quality check fails."""
    if not ok:
        print(f'[{stage}] GATE FAILED: {msg}', flush=True)
        sys.exit(GATE_EXIT)


def x5_dir(cfg, group):
    """Folder of the X5 lens images used for the training views: the temporally denoised frames when the
    denoise stage produced them, else the raw frames (COLMAP always uses the raw ones)."""
    rp = os.path.join(cfg['work'], 'stages', 'denoise.json')
    if os.path.isfile(rp):
        d = json.load(open(rp, encoding='utf-8')).get('dir')
        if d and os.path.isdir(os.path.join(d, group)):
            return os.path.join(d, group)
    return os.path.join(cfg['work'], 'images', group)


def tool_env(cfg):
    """Environment for the stages: ffmpeg_dir (if set) first on PATH, unbuffered UTF-8 output."""
    env = dict(os.environ, PYTHONUNBUFFERED='1', PYTHONIOENCODING='utf-8')
    if cfg.get('ffmpeg_dir'):
        env['PATH'] = cfg['ffmpeg_dir'] + os.pathsep + env.get('PATH', '')
    return env


def yolo_weights(cfg):
    """The person-segmentation weights: the yolo_weights setting if that file exists, else
    <tool>/weights/<its file name>, downloaded from the Ultralytics release assets the first time (needs
    internet; weights/ is git-ignored). Needs ultralytics, so only the open3d interpreter calls it."""
    w = cfg.get('yolo_weights') or YOLO_DEFAULT
    if os.path.isfile(w):
        return w
    local = os.path.join(HERE, 'weights', os.path.basename(w))
    if not os.path.isfile(local):
        os.makedirs(os.path.dirname(local), exist_ok=True)
        print(f'{w} not found: downloading {os.path.basename(w)} to {local}', flush=True)
        try:
            from ultralytics.utils.downloads import attempt_download_asset
            attempt_download_asset(local)
        except Exception as e:  # network, GitHub rate limit, unknown asset name
            print(f'download failed: {e}', flush=True)
    gate(os.path.isfile(local), 'weights', f'no YOLO weights at {w} or {local}; copy {os.path.basename(w)} '
                                            f'there or set yolo_weights=<file>')
    return local


def tool_version():
    """git commit of the tool folder and its uncommitted changes; None outside git."""
    try:
        sha = subprocess.run(['git', '-C', HERE, 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=30)
        if sha.returncode != 0:
            return None
        st = subprocess.run(['git', '-C', HERE, 'status', '--porcelain', '--untracked-files=all', '--', '.'],
                            capture_output=True, text=True, timeout=30)
        ch = [ln for ln in st.stdout.splitlines() if '__pycache__' not in ln]
        return dict(commit=sha.stdout.strip(), uncommitted=len(ch), changes=ch[:30])
    except (OSError, subprocess.SubprocessError):
        return None


def file_sig(p):
    """Identity of an input file or folder without reading it: name, size and mtime (a folder: file count,
    total size, newest mtime). The same file copied elsewhere keeps its signature."""
    if not p:
        return None
    if os.path.isfile(p):
        st = os.stat(p)
        return f'{os.path.basename(p)}:{st.st_size}:{st.st_mtime_ns}'
    if os.path.isdir(p):
        n = s = m = 0
        for r, _, fs in os.walk(p):
            for f in fs:
                st = os.stat(os.path.join(r, f))
                n, s, m = n + 1, s + st.st_size, max(m, st.st_mtime_ns)
        return f'{os.path.basename(os.path.normpath(p))}/:{n}:{s}:{m}'
    return f'{p}:missing'


def fingerprint(cfg, files=(), keys=(), code=(), extra=()):
    """sha1 of what a cached output is made from: work files (content below 50 MB, else size + mtime; a
    missing file counts), settings, tool source files (content) and extra strings."""
    h = hashlib.sha1()
    for n in files:
        p = os.path.join(cfg['work'], n)
        h.update(b'F' + n.encode())
        if not os.path.isfile(p):
            h.update(b'<missing>')
        elif os.path.getsize(p) < 50 * 2 ** 20:
            with open(p, 'rb') as f:
                h.update(f.read())
        else:
            st = os.stat(p)
            h.update(f'{st.st_size}:{st.st_mtime_ns}'.encode())
    h.update(b'K' + json.dumps({k: cfg.get(k) for k in keys}, sort_keys=True).encode())
    for n in code:
        with open(os.path.join(HERE, n), 'rb') as f:
            h.update(b'C' + n.encode() + f.read())
    for s in extra:
        h.update(b'X' + str(s).encode())
    return h.hexdigest()


def cache_ok(marker, fp):
    """True when the outputs recorded by `marker` were made from inputs with fingerprint fp."""
    try:
        with open(marker, encoding='utf-8') as f:
            return f.read().strip() == fp
    except OSError:
        return False


def cache_reset(marker, fp, dirs=(), files=()):
    """Delete stale outputs, then record fp in `marker` before new outputs are written: a crash leaves
    outputs that match the marker, so a rerun resumes them."""
    for d in dirs:
        if os.path.isdir(d):
            shutil.rmtree(d)
    for f in files:
        if os.path.isfile(f):
            os.remove(f)
    os.makedirs(os.path.dirname(marker), exist_ok=True)
    with open(marker, 'w', encoding='utf-8') as f:
        f.write(fp)


def work_arg():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--work', required=True)
    a, _ = ap.parse_known_args()
    return load(a.work)
