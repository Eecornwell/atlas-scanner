"""Shared helpers for the separate-X5 dataset builder: config, paths, stage reports, gates."""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
GATE_EXIT = 2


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


def work_arg():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--work', required=True)
    a, _ = ap.parse_known_args()
    return load(a.work)
