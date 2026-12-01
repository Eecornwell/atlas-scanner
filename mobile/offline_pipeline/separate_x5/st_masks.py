#!/usr/bin/env python3
"""Stage masks (255 = use, 0 = ignore) for the iPhone photos and the X5 lens images.

X5 lens image: inside the lens field (angle from the lens axis <= disc_deg, factory model)
  AND NOT static rig (pixels whose grey value barely changes over all frames: std < static_std at
  960 px, inside the field; blobs >= 0.2% of the image, holes filled, dilated 1.2%) -- the selfie
  stick, hand or a mount move with the camera, the room does not
  AND NOT person (yolo11x-seg class 0, dilated 0.4%).
iPhone: NOT person.
Writes masks/<g>/<stem>.png (training) and masks_colmap/<g>/<image>.png (COLMAP), static_lensK.png and
masks_check.jpg. Gate: the static mask covers less than max_static of the lens field.
"""
import glob
import json
import os
import sys

import cv2
import numpy as np
from ultralytics import YOLO

import common
import x5lens

STAGE = 'masks'


def field(L, size, disc_deg):
    """Pixels whose ray is within disc_deg of the lens axis (radius = min over azimuths)."""
    az = np.linspace(0, 2 * np.pi, 360, endpoint=False)
    th = np.radians(disc_deg)
    d = np.stack([np.sin(th) * np.cos(az), np.sin(th) * np.sin(az), np.full_like(az, np.cos(th))], 1)
    u, v, _ = x5lens.mei_project(d, dict(L, fov_deg=max(L.get('fov_deg', 100), disc_deg + 1)))
    ok = u >= 0
    r = np.hypot(u[ok] - L['cx'], v[ok] - L['cy']).min()
    yy, xx = np.indices((size, size))
    return np.hypot(xx - L['cx'], yy - L['cy']) <= r


def static_mask(std, fld_lo, size, thr):
    st = ((std < thr) & fld_lo).astype(np.uint8)
    st = cv2.morphologyEx(st, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(st)
    keep = np.zeros_like(st)
    S = st.shape[0]
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] >= 0.002 * S * S:
            keep[lab == i] = 1
    ff = keep.copy()
    cv2.floodFill(ff, np.zeros((S + 2, S + 2), np.uint8), (0, 0), 1)
    keep |= (1 - ff)
    r = max(1, int(0.012 * S))
    keep = cv2.dilate(keep, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))
    return cv2.resize(keep, (size, size), interpolation=cv2.INTER_NEAREST) > 0


ROTS = (None, cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_180, cv2.ROTATE_90_COUNTERCLOCKWISE)
UNROT = {None: None, cv2.ROTATE_90_CLOCKWISE: cv2.ROTATE_90_COUNTERCLOCKWISE, cv2.ROTATE_180: cv2.ROTATE_180,
         cv2.ROTATE_90_COUNTERCLOCKWISE: cv2.ROTATE_90_CLOCKWISE}


def person(model, im, rotations=(None,), conf=0.25):
    """Union of yolo11x-seg person masks over the given image rotations. Fisheye frames need all four:
    a person near the lens edge is squeezed and tilted, and one upright pass missed the operator."""
    p = np.zeros(im.shape[:2], np.uint8)
    for rot in rotations:
        x = im if rot is None else cv2.rotate(im, rot)
        r = model.predict(x, imgsz=1280, classes=[0], conf=conf, retina_masks=True, verbose=False)[0]
        if r.masks is not None:
            m = (r.masks.data.cpu().numpy() > 0.5).any(0).astype(np.uint8)
            p |= m if rot is None else cv2.rotate(m, UNROT[rot])
    d = max(1, int(0.004 * max(im.shape[:2])))
    return cv2.dilate(p, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * d + 1, 2 * d + 1))) > 0


def write(cfg, g, name, m):
    m = np.where(m, 255, 0).astype(np.uint8)
    cv2.imwrite(common.path(cfg, 'masks', g, os.path.splitext(name)[0] + '.png'), m)
    cv2.imwrite(common.path(cfg, 'masks_colmap', g, name + '.png'), m)


def main():
    cfg = common.work_arg()
    I = common.inputs(cfg)
    fac = json.load(open(common.path(cfg, 'lens_factory.json')))
    disc_deg = float(cfg.get('disc_deg', 92.0))
    thr = float(cfg.get('static_std', 8.0))
    model = YOLO(common.yolo_weights(cfg))
    size = I['x5_size']
    stats, checks = {}, []
    for k, L in ((0, 'a'), (1, 'b')):
        fld = field(fac[L], size, disc_deg)
        fld_lo = cv2.resize(fld.astype(np.uint8), (960, 960), interpolation=cv2.INTER_NEAREST) > 0
        st = static_mask(np.load(common.path(cfg, f'std_lens{k}.npy')), fld_lo, size, thr)
        cv2.imwrite(common.path(cfg, f'static_lens{k}.png'), cv2.resize((st * 255).astype(np.uint8), (960, 960)))
        frac = float(st[fld].mean())
        stats[f'static_lens{k}'] = round(frac, 4)
        print(f'x5_lens{k}: lens field r(<= {disc_deg:.0f} deg), static rig {100 * frac:.1f}% of the field', flush=True)
        common.gate(frac < float(cfg.get('max_static', 0.35)), STAGE,
                    f'static mask covers {100 * frac:.0f}% of lens {k}: the camera barely moved, or '
                    f'static_std ({thr}) is too high; check static_lens{k}.png')
        base = fld & ~st
        pa = []
        for n, name in enumerate(I['x5_frames']):
            im = cv2.imread(os.path.join(cfg['work'], 'images', f'x5_lens{k}', name))
            p = person(model, im, ROTS, conf=float(cfg.get('person_conf_fisheye', 0.15)))
            pa.append(float(p[base].mean()))
            write(cfg, f'x5_lens{k}', name, base & ~p)
            if n in (len(I['x5_frames']) // 4, len(I['x5_frames']) // 2, 3 * len(I['x5_frames']) // 4):
                v = im.copy()
                v[~(base & ~p)] = (v[~(base & ~p)] * 0.3).astype(np.uint8)
                checks.append(cv2.resize(v, (640, 640)))
        stats[f'person_lens{k}_median'] = round(float(np.median(pa)), 4)
    pi = []
    for f in sorted(glob.glob(os.path.join(I['iphone_images'], '*.jpg'))):
        im = cv2.imread(f)
        p = person(model, im)
        pi.append(float(p.mean()))
        write(cfg, 'face_iphone', os.path.basename(f), ~p)
    stats['iphone_with_person'] = int(sum(x > 0 for x in pi))
    # rows: lens 0 then lens 1, three frames each (quarter, middle, three quarters)
    cv2.imwrite(common.path(cfg, 'masks_check.jpg'), np.vstack([np.hstack(checks[:3]), np.hstack(checks[3:6])]),
                [cv2.IMWRITE_JPEG_QUALITY, 88])
    common.report(cfg, STAGE, stats)


if __name__ == '__main__':
    main()
