"""Upright X5 pinhole views from the two fisheye lens images (bathroom-remodel v3 rules).

A view is rendered from its primary lens, 2x supersampled (bicubic, then INTER_AREA). Rays outside the
primary lens field are filled from the other lens so the image looks natural everywhere (those pixels
are never trained). base_mask = inside the lens field AND the fisheye mask AND the view's exclusive
cell (each lens ray trained by the view whose axis is nearest, + overlap).
"""
import cv2
import numpy as np

import x5lens

GROUP = {'a': 'x5_lens0', 'b': 'x5_lens1'}
OTHER = {'a': 'b', 'b': 'a'}
W, H = x5lens.VIEW_W, x5lens.VIEW_H


def maps2x(L, R_v, f, ss=2):
    u = ((np.arange(W * ss, dtype=np.float32) + 0.5) / ss - W / 2) / f
    v = ((np.arange(H * ss, dtype=np.float32) + 0.5) / ss - H / 2) / f
    uu, vv = np.meshgrid(u, v)
    d = np.stack([uu, vv, np.ones_like(uu)], -1)
    d /= np.linalg.norm(d, axis=-1, keepdims=True)
    mu, mv, _ = x5lens.mei_project(d @ R_v.T.astype(np.float32), L)
    return mu.astype(np.float32), mv.astype(np.float32)


def render(imgs, fac, lens, R_v, f):
    """imgs: {'a': fisheye BGR, 'b': ...} -> view image, unit lens rays (H, W, 3), (u1, v1) fisheye
    pixels at 1x, inside-primary-field mask."""
    R_b_a = np.array(fac['R_b_a'])
    R_o_p = R_b_a if lens == 'a' else R_b_a.T
    mu, mv = maps2x(fac[lens], R_v, f)
    img = cv2.remap(imgs[lens], mu, mv, cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
    del mu, mv
    img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
    rays = x5lens.view_rays(f) @ R_v.T
    u1, v1, _ = x5lens.mei_project(rays, fac[lens])
    inside = (u1 >= 0) & (v1 >= 0)
    if (~inside).any():
        uo, vo, _ = x5lens.mei_project(rays[~inside] @ R_o_p.T, fac[OTHER[lens]])
        fu = np.full(inside.shape, -1, np.float32)
        fv = np.full(inside.shape, -1, np.float32)
        fu[~inside], fv[~inside] = uo, vo
        fill = cv2.remap(imgs[OTHER[lens]], fu, fv, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REFLECT)
        img[~inside] = fill[~inside]
    return img, rays, u1.astype(np.float32), v1.astype(np.float32), inside


def base_mask(fmask, u1, v1, inside, rays, tilt, key, overlap):
    m = cv2.remap(fmask, u1, v1, cv2.INTER_NEAREST, borderValue=0)
    cell = x5lens.cell_mask(rays, x5lens.view_axes(tilt), key, overlap)
    return (m > 127) & inside & cell


def view_pose(P, v):
    """world -> view (R, t) for a selection entry."""
    from colmap_io import qvec_to_R
    fr = P['x5']['frames'][v['frame']]
    Rl, tl = qvec_to_R(np.array(fr['q_a'])), np.array(fr['t_a'])
    if v['lens'] == 'b':
        R_b_a, t_b_a = np.array(P['x5']['R_b_a']), np.array(P['x5']['t_b_a'])
        Rl, tl = R_b_a @ Rl, R_b_a @ tl + t_b_a
    Rv = np.array(v['R_v'])
    return Rv.T @ Rl, Rv.T @ tl
