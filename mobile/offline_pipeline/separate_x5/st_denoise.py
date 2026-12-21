#!/usr/bin/env python3
"""Stage denoise (video only, after select): temporal denoise of both lenses of every X5 frame that
selection.json uses -> <tdn_dir>/x5_lens0|1/<name>.jpg (default <work>/images_tdn).

For each such frame the video is decoded around it (tdn_radius, default 3, source frames on each side, at the
video's own frame rate from ffprobe).
The decoded frame that matches the stored frame best is the centre (guards against an off-by-one frame).
Each neighbour is aligned to the centre with DIS optical flow (half resolution, upsampled) and averaged in
with a per-pixel weight exp(-(d / tdn_sigma)^2), d = blurred grey difference to the centre after the warp:
moving people, occlusions and flow failures get ~0 weight, so nothing smears. The output stays pixel-aligned
with the raw frame, so the registration (colmap, align, rig) is unchanged.
Gate: noise in flat areas goes down (median over a sample).
"""
import csv
import json
import os
import subprocess
import time

import cv2
import numpy as np

import common

STAGE = 'denoise'


def decode(insv, stream, start_s, n, size, hw):
    cmd = ['ffmpeg', '-v', 'error', *hw, '-ss', f'{max(start_s, 0):.4f}', '-i', insv, '-map', f'0:v:{stream}',
           '-frames:v', str(n), '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-']
    buf = subprocess.run(cmd, capture_output=True).stdout
    k = len(buf) // (size * size * 3)
    return [np.frombuffer(buf[i * size * size * 3:(i + 1) * size * size * 3], np.uint8).reshape(size, size, 3)
            for i in range(k)]


def source_fps(insv):
    r = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries', 'stream=r_frame_rate',
                        '-of', 'csv=p=0', insv], capture_output=True, text=True).stdout.strip().split('\n')[0]
    a, _, b = r.partition('/')
    return float(a) / float(b or 1)


def noise(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    h = g.shape[0]
    c = g[h // 2 - 600:h // 2 + 600, h // 2 - 600:h // 2 + 600]
    hp = c - cv2.GaussianBlur(c, (0, 0), 1.5)
    gr = cv2.blur(np.hypot(cv2.Sobel(c, cv2.CV_32F, 1, 0), cv2.Sobel(c, cv2.CV_32F, 0, 1)), (15, 15))
    return float(1.4826 * np.median(np.abs(hp[gr < np.percentile(gr, 30)])))


def merge(frames, ci, sigma, dis):
    c = frames[ci]
    h = c.shape[0]
    cg = cv2.cvtColor(cv2.resize(c, (h // 2, h // 2), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
    cb = cv2.GaussianBlur(cv2.cvtColor(c, cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 1.5)
    acc = c.astype(np.float32)
    wsum = np.ones((h, h), np.float32)
    yy, xx = np.mgrid[0:h, 0:h].astype(np.float32)
    used = 0
    for i, nb in enumerate(frames):
        if i == ci:
            continue
        ng = cv2.cvtColor(cv2.resize(nb, (h // 2, h // 2), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        fl = dis.calc(cg, ng, None)
        fl = cv2.resize(fl, (h, h), interpolation=cv2.INTER_LINEAR) * 2.0
        wp = cv2.remap(nb, xx + fl[..., 0], yy + fl[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        d = np.abs(cv2.GaussianBlur(cv2.cvtColor(wp, cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 1.5) - cb)
        w = np.exp(-(d / sigma) ** 2)
        acc += wp.astype(np.float32) * w[..., None]
        wsum += w
        used += float(w.mean())
    return np.clip(np.round(acc / wsum[..., None]), 0, 255).astype(np.uint8), used


def main():
    cfg = common.work_arg()
    I = common.inputs(cfg)
    if I['x5_kind'] != 'video':
        common.report(cfg, STAGE, dict(skipped='stills: no neighbouring frames'))
        return
    size, fps_src = I['x5_size'], source_fps(cfg['x5'])
    rad, sigma = int(cfg.get('tdn_radius', 3)), float(cfg.get('tdn_sigma', 6.0))
    out = cfg.get('tdn_dir') or common.path(cfg, 'images_tdn', '.')
    # existing denoised frames are reused only if they come from this video, these frames, settings and code
    fp = common.fingerprint(cfg, files=['frames.csv'], keys=('tdn_radius', 'tdn_sigma', 'jpeg_quality'),
                            code=('st_denoise.py',), extra=(common.file_sig(cfg['x5']),))
    marker = os.path.join(out, 'tdn.inputs')
    if not common.cache_ok(marker, fp):
        print(f'no denoised frames in {out} made from these inputs and settings: starting over', flush=True)
        common.cache_reset(marker, fp, dirs=[os.path.join(out, f'x5_lens{k}') for k in (0, 1)])
    hw = ['-hwaccel', cfg['ffmpeg_hwaccel']] if cfg.get('ffmpeg_hwaccel') else []
    chosen = json.load(open(common.path(cfg, 'selection.json')))['x5']
    # both lenses of every selected frame: a view takes pixels beyond its lens field from the other lens
    need = {v['frame']: {0, 1} for v in chosen}
    rows = [r for r in csv.DictReader(open(common.path(cfg, 'frames.csv'))) if r['name'] in need]
    print(f'source {fps_src:.3f} fps; denoising {sum(len(v) for v in need.values())} selected lens frames '
          f'({len(rows)} frames) -> {out}', flush=True)
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
    before, after, weights, shifts, t0 = [], [], [], [], time.time()
    for n, r in enumerate(rows):
        name = r['name']
        lenses = sorted(need[name])
        dst = {k: os.path.join(out, f'x5_lens{k}', name) for k in lenses}
        if all(os.path.isfile(d) for d in dst.values()):
            continue
        src_idx = int(round(float(r['time_s']) * fps_src))
        start = (src_idx - rad - 2) / fps_src
        for k in lenses:
            raw = cv2.imread(os.path.join(cfg['work'], 'images', f'x5_lens{k}', name))
            fr = decode(cfg['x5'], k, start, 2 * rad + 8, size, hw)  # stored frame can sit up to ~4 frames late
            small = cv2.resize(raw, (480, 480), interpolation=cv2.INTER_AREA).astype(np.float32)
            err = [np.abs(cv2.resize(f, (480, 480), interpolation=cv2.INTER_AREA).astype(np.float32) - small).mean() for f in fr]
            ci = int(np.argmin(err))
            sel = list(range(max(0, ci - rad), min(len(fr), ci + rad + 1)))
            merged, wu = merge([fr[i] for i in sel], sel.index(ci), sigma, dis)
            os.makedirs(os.path.dirname(dst[k]), exist_ok=True)
            cv2.imwrite(dst[k], merged, [cv2.IMWRITE_JPEG_QUALITY, int(cfg['jpeg_quality'])])
            shifts.append(ci - (rad + 2))
            weights.append(wu / max(len(sel) - 1, 1))
            if n % 10 == 0:
                before.append(noise(raw))
                after.append(noise(merged))
        if (n + 1) % 25 == 0:
            print(f'  {n + 1}/{len(rows)} frames ({time.time() - t0:.0f} s)', flush=True)
    if before:
        print(f'noise (flat areas, grey levels) median {np.median(before):.2f} -> {np.median(after):.2f}; neighbour weight '
              f'median {np.median(weights):.2f}; centre offset from the expected frame {sorted(set(shifts))}', flush=True)
        common.gate(np.median(after) < np.median(before), STAGE, 'temporal denoise did not reduce the noise')
    common.report(cfg, STAGE, dict(dir=out, frames=len(rows), radius=rad, sigma=sigma,
                                   noise_before=round(float(np.median(before)), 3) if before else None,
                                   noise_after=round(float(np.median(after)), 3) if after else None))


if __name__ == '__main__':
    main()
