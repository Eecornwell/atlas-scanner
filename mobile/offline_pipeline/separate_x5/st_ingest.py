#!/usr/bin/env python3
"""Stage ingest: session, X5 factory calibration, X5 lens frames.

Session (zip or folder): needs colmap/images/face_iphone, colmap/depths and the ARKit model
colmap/sparse/0 (metres). A zip is unpacked into <work>/session once (again if the zip changes:
<work>/session.source). The X5 frames are reused on a rerun only if images/frames.inputs matches the X5
file, pairs_target, sample_fps, jpeg_quality and the frame-picking code.
X5 factory lens model (Insta360 MEI V6) from the file's INFO record (insv_calib.py):
  video (.insv): values are in video pixels; lens a = stream 0 (track order handled by insv_calib).
  stills folder (raw dual-fisheye JPEGs, two lens circles side by side): values are halved to the
  per-lens image; the left half is lens a.
X5 frames -> <work>/images/x5_lens0|1/<name>.jpg (same name = same instant):
  video: both streams decoded at sample_fps; in each window the pair with the best min(sharpness) is
  kept, the window sized for about pairs_target pairs.
  stills: each still split into its two lens images.
Also: std_lens0|1.npy (per-pixel grey std over all frames, 960 px) for the static-rig mask.
Gate: at least 40 X5 frames.
"""
import csv
import glob
import inspect
import json
import os
import subprocess
import sys
import time
import zipfile

import cv2
import numpy as np

import common
import insv_calib

STAGE = 'ingest'
LOW = 960


def find_session(root):
    for r, dirs, _ in os.walk(root):
        if os.path.isdir(os.path.join(r, 'colmap', 'sparse', '0')) and os.path.isdir(os.path.join(r, 'colmap', 'images')):
            return r
    return None


def sharp(img, disc):
    g = cv2.cvtColor(cv2.resize(img, (LOW, LOW), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(g, cv2.CV_32F)[disc].var())


class Stats:
    def __init__(self):
        self.s = [np.zeros((LOW, LOW)) for _ in range(2)]
        self.q = [np.zeros((LOW, LOW)) for _ in range(2)]
        self.n = 0

    def add(self, a, b):
        for k, im in enumerate((a, b)):
            g = cv2.cvtColor(cv2.resize(im, (LOW, LOW), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY).astype(np.float64)
            self.s[k] += g
            self.q[k] += g * g
        self.n += 1

    def save(self, cfg):
        for k in range(2):
            m = self.s[k] / self.n
            np.save(common.path(cfg, f'std_lens{k}.npy'), np.sqrt(np.maximum(self.q[k] / self.n - m * m, 0)).astype(np.float32))
            cv2.imwrite(common.path(cfg, f'mean_lens{k}.png'), np.clip(m, 0, 255).astype(np.uint8))


def video_frames(cfg, insv, dirs):
    p = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'stream=width,height:format=duration', '-of', 'json',
                        insv], capture_output=True, text=True)
    info = json.loads(p.stdout)
    size = info['streams'][0]['width']
    dur = float(info['format']['duration'])
    fps = float(cfg['sample_fps'])
    n_cand = int(dur * fps)
    window = max(1, int(round(n_cand / float(cfg['pairs_target']))))
    print(f'video {dur:.0f} s, {size}^2 per lens: {n_cand} candidate pairs at {fps} fps, window {window} '
          f'({window / fps:.2f} s)', flush=True)
    hw = ['-hwaccel', cfg['ffmpeg_hwaccel']] if cfg.get('ffmpeg_hwaccel') else []
    procs = [subprocess.Popen(['ffmpeg', '-v', 'error', *hw, '-i', insv, '-map', f'0:v:{k}', '-vf', f'fps={fps}',
                               '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-'], stdout=subprocess.PIPE,
                              bufsize=size * size * 3) for k in (0, 1)]
    yy, xx = np.indices((LOW, LOW))
    disc = np.hypot(xx + 0.5 - LOW / 2, yy + 0.5 - LOW / 2) <= 0.3 * LOW
    st, rows, win, idx, t0 = Stats(), [], [], 0, time.time()

    def flush():
        if not win:
            return
        best = max(win, key=lambda w: min(w[2], w[3]))
        name = f'f_{len(rows) + 1:04d}.jpg'
        for d, im in zip(dirs, best[1]):
            cv2.imwrite(os.path.join(d, name), im, [cv2.IMWRITE_JPEG_QUALITY, int(cfg['jpeg_quality'])])
        rows.append((name, round(best[0], 3), round(best[2], 1), round(best[3], 1), len(win)))
        win.clear()

    while True:
        bufs = [pr.stdout.read(size * size * 3) for pr in procs]
        if any(len(b) < size * size * 3 for b in bufs):
            break
        a, b = (np.frombuffer(x, np.uint8).reshape(size, size, 3) for x in bufs)
        st.add(a, b)
        win.append((idx / fps, (a.copy(), b.copy()), sharp(a, disc), sharp(b, disc)))
        idx += 1
        if len(win) == window:
            flush()
            if len(rows) % 25 == 0:
                print(f'  {len(rows)} pairs, t={idx / fps:.0f} s ({time.time() - t0:.0f} s)', flush=True)
    flush()
    for pr in procs:
        pr.kill()
    st.save(cfg)
    return rows, size


def still_frames(cfg, folder, dirs):
    files = sorted(glob.glob(os.path.join(folder, '*.jpg')) + glob.glob(os.path.join(folder, '*.JPG')))
    st, rows, size = Stats(), [], None
    for f in files:
        im = cv2.imread(f)
        h, w = im.shape[:2]
        if w != 2 * h:
            print(f'  skipped {os.path.basename(f)}: {w}x{h} is not a side-by-side dual-fisheye still')
            continue
        size = h
        name = os.path.splitext(os.path.basename(f))[0].replace('-', 'm') + '.jpg'
        a, b = im[:, :h], im[:, h:]
        for d, x in zip(dirs, (a, b)):
            cv2.imwrite(os.path.join(d, name), x, [cv2.IMWRITE_JPEG_QUALITY, int(cfg['jpeg_quality'])])
        st.add(a, b)
        rows.append((name, '', '', '', 1))
    if rows:
        st.save(cfg)
    return rows, size


def main():
    cfg = common.work_arg()
    src = cfg['session']
    if os.path.isfile(src):
        dst = os.path.join(cfg['work'], 'session')
        marker = os.path.join(cfg['work'], 'session.source')
        sig = common.file_sig(src)
        if not (common.cache_ok(marker, sig) and find_session(dst) is not None):
            print(f'unpacking {src}', flush=True)
            common.cache_reset(marker, sig, dirs=[dst])
            zipfile.ZipFile(src).extractall(dst)
        src = dst
    sess = find_session(src)
    common.gate(sess is not None, STAGE, f'no colmap/sparse/0 + colmap/images in {cfg["session"]}')
    iph = os.path.join(sess, 'colmap', 'images', 'face_iphone')
    n_iph = len(glob.glob(os.path.join(iph, '*.jpg')))
    common.gate(n_iph >= 20, STAGE, f'only {n_iph} iPhone images in {iph}')

    x5 = cfg['x5']
    if os.path.isdir(x5):
        stills = sorted(glob.glob(os.path.join(x5, '*.jpg')) + glob.glob(os.path.join(x5, '*.JPG')))
        common.gate(len(stills) > 0, STAGE, f'no .jpg stills in {x5}')
        calib_src, kind = stills[0], 'stills'
    else:
        calib_src, kind = x5, 'video'
    fac = insv_calib.calibration(calib_src)
    if kind == 'stills':      # values refer to the full side-by-side picture
        for L in ('a', 'b'):
            for k in ('fx', 'fy', 'cx', 'cy'):
                fac[L][k] /= 2.0
        fac['source']['note'] = 'dual-fisheye still split into two lens images; fx, fy, cx, cy halved'
    print(f'X5 {fac["serial"]} fw {fac["firmware"]} ({kind}): lens a fx {fac["a"]["fx"]:.1f} c ({fac["a"]["cx"]:.1f}, '
          f'{fac["a"]["cy"]:.1f}); lens b fx {fac["b"]["fx"]:.1f} c ({fac["b"]["cx"]:.1f}, {fac["b"]["cy"]:.1f}); '
          f'stream 0 = lens {fac["source"]["stream0_is_lens"]}', flush=True)
    json.dump(fac, open(common.path(cfg, 'lens_factory.json'), 'w'), indent=1)

    dirs = [os.path.join(cfg['work'], 'images', f'x5_lens{k}') for k in (0, 1)]
    fcsv = common.path(cfg, 'frames.csv')
    # the extracted frames are reused only if they come from this X5 input, with these settings and this
    # frame-picking code (the source of the functions below)
    code = ''.join(inspect.getsource(f) for f in (sharp, Stats, video_frames, still_frames))
    fp = common.fingerprint(cfg, keys=('pairs_target', 'sample_fps', 'jpeg_quality'),
                            extra=(common.file_sig(x5), kind, code))
    marker = os.path.join(cfg['work'], 'images', 'frames.inputs')
    if common.cache_ok(marker, fp) and os.path.isfile(fcsv):
        rows = list(csv.reader(open(fcsv)))[1:]
        size = cv2.imread(os.path.join(dirs[0], rows[0][0])).shape[0]
        print(f'reusing {len(rows)} X5 frames')
    else:
        common.cache_reset(marker, fp, dirs=dirs, files=[fcsv])
        for d in dirs:
            os.makedirs(d, exist_ok=True)
        rows, size = video_frames(cfg, x5, dirs) if kind == 'video' else still_frames(cfg, x5, dirs)
        with open(common.path(cfg, 'frames.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['name', 'time_s', 'sharp_lens0', 'sharp_lens1', 'candidates'])
            w.writerows(rows)
    common.gate(len(rows) >= 40, STAGE, f'only {len(rows)} X5 frames')
    json.dump(dict(session=sess, iphone_images=iph, depths=os.path.join(sess, 'colmap', 'depths'),
                   arkit_model=os.path.join(sess, 'colmap', 'sparse', '0'), x5_kind=kind, x5_size=size,
                   x5_frames=[r[0] for r in rows]),
              open(common.path(cfg, 'inputs.json'), 'w'), indent=1)
    common.report(cfg, STAGE, dict(iphone=n_iph, x5_frames=len(rows), x5_kind=kind, x5_size=size,
                                   serial=fac['serial']))


if __name__ == '__main__':
    main()
