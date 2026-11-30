"""X5 factory lens model (Insta360 MEI V6, from insv_calib.py) and the pinhole view set.

Conventions
  lens frames and views: COLMAP/OpenCV (x right, y down, z forward).
  fisheye pixels from mei_project: index convention (pixel centre = integer), as cv2.remap wants;
  view pixels: COLMAP convention (pixel centre = +0.5), principal point at the view centre.
  lens a = insv stream 0 = x5_lens0, lens b = stream 1 = x5_lens1.
  lens_from_view R_v: columns are the view axes in the lens frame. 'c' looks along the lens axis;
  'rAAA' is tilted by TILT from the axis towards azimuth AAA (rot_z(az) @ rot_x(-tilt), the old
  tile convention), so its long (y) image axis is radial.
"""
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FACTORY = os.path.join(HERE, 'lens_factory.json')
VIEW_W, VIEW_H = 1440, 1920
RING_AZ = (30, 90, 150, 210, 270, 330)


def load_rig(path=FACTORY):
    fac = json.load(open(path))
    return fac


def mei_project(d, L):
    """render_views.mei_project: rays (...,3) in the lens frame -> fisheye pixel (u, v), angle.
    Rays beyond the lens field limit map to (-1, -1)."""
    x, y, z = d[..., 0], d[..., 1], d[..., 2]
    n = np.sqrt(x * x + y * y + z * z)
    th = np.arccos(np.clip(z / n, -1, 1))
    den = L["xi"] * n + z
    ok = (z / n >= np.cos(np.radians(L.get("fov_deg", 100.0))) - 0.01) & (den > 1e-9)
    den = np.where(ok, den, 1.0)
    mx, my = x / den, y / den
    r2 = mx * mx + my * my
    c = L["d"]
    R = 1 + r2 * (c[0] + r2 * (c[1] + r2 * (c[2] + r2 * (c[3] + r2 * c[4]))))
    ta, tb = c[5] + c[7] * r2, c[6] + c[8] * r2
    xd = mx * R + (r2 + 2 * mx * mx) * ta + 2 * mx * my * tb + c[9] * r2 + c[11] * r2 * r2
    yd = my * R + (r2 + 2 * my * my) * tb + 2 * mx * my * ta + c[10] * r2 + c[12] * r2 * r2
    u = np.where(ok, L["cx"] + L["fx"] * xd, -1.0)
    v = np.where(ok, L["cy"] + L["fy"] * yd, -1.0)
    return u, v, th


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def view_set(tilt_deg):
    out = {'c': np.eye(3)}
    for az in RING_AZ:
        out[f'r{az:03d}'] = rot_z(np.radians(az)) @ rot_x(-np.radians(tilt_deg))
    return out


def view_rays(f, w=VIEW_W, h=VIEW_H, step=1.0, offset=0.5):
    """Unit rays (h', w', 3) of a centred pinhole view sampled every `step` view pixels;
    sample k sits at view coordinate (k + offset) * step (COLMAP convention)."""
    nw, nh = int(round(w / step)), int(round(h / step))
    u = (np.arange(nw) + offset) * step
    v = (np.arange(nh) + offset) * step
    uu, vv = np.meshgrid(u, v)
    d = np.stack([(uu - w / 2) / f, (vv - h / 2) / f, np.ones_like(uu)], -1)
    return d / np.linalg.norm(d, axis=-1, keepdims=True)


def view_map(L, R_v, f, step=1.0, offset=0.5, w=VIEW_W, h=VIEW_H):
    """Fisheye sampling map (index convention, float32) and the ray angle from the lens axis."""
    d = view_rays(f, w, h, step, offset) @ R_v.T
    u, v, th = mei_project(d, L)
    return u.astype(np.float32), v.astype(np.float32), th


class ViewRenderer:
    """Pinhole views from one X5 fisheye: image maps at ss x the view size (bicubic, then
    INTER_AREA down: anti-aliased), mask maps at 1x (nearest). Keeps the maps of the last
    `keep` (lens, view) keys (~110 MB each at ss=2)."""

    def __init__(self, fac, f, tilt, ss=2, keep=2):
        self.fac, self.f, self.ss, self.keep = fac, f, ss, keep
        self.views = view_set(tilt)
        self._cache = {}

    def maps(self, lens, key):
        k = (lens, key)
        if k not in self._cache:
            if len(self._cache) >= self.keep:
                self._cache.pop(next(iter(self._cache)))
            L, Rv = self.fac[lens], self.views[key]
            u2, v2, _ = view_map(L, Rv, self.f, step=1.0 / self.ss)
            u1, v1, th = view_map(L, Rv, self.f)
            self._cache[k] = (u2, v2, u1, v1, (u1 >= 0) & (v1 >= 0), th.astype(np.float32))
        return self._cache[k]

    def theta(self, lens, key):
        """Per view pixel angle (rad) from the lens axis."""
        return self.maps(lens, key)[5]

    def image(self, img, lens, key):
        import cv2
        u2, v2 = self.maps(lens, key)[:2]
        out = cv2.remap(img, u2, v2, cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
        if self.ss > 1:
            out = cv2.resize(out, (VIEW_W, VIEW_H), interpolation=cv2.INTER_AREA)
        return out

    def mask(self, m, lens, key):
        """Fisheye mask (0/255) -> view mask (0/255); rays outside the lens field are 0."""
        import cv2
        _, _, u1, v1, inside = self.maps(lens, key)[:5]
        out = cv2.remap(m, u1, v1, cv2.INTER_NEAREST, borderValue=0)
        out[~inside] = 0
        return np.where(out > 127, 255, 0).astype(np.uint8)


def lens_poses(P):
    """frame name -> {'a': (R, t), 'b': (R, t)} world->lens from poses.json-style data."""
    from colmap_io import qvec_to_R
    R_b_a, t_b_a = np.array(P['x5']['R_b_a']), np.array(P['x5']['t_b_a'])
    out = {}
    for fn, fr in P['x5']['frames'].items():
        Ra, ta = qvec_to_R(np.array(fr['q_a'])), np.array(fr['t_a'])
        out[fn] = {'a': (Ra, ta), 'b': (R_b_a @ Ra, R_b_a @ ta + t_b_a)}
    return out


def initial_poses(P, S):
    """image name -> (R, t, K) world->camera for the iPhone images and the selected X5 views."""
    from colmap_io import qvec_to_R
    out = {}
    ip = np.array(P['iphone']['camera']['p'])
    for n in S['iphone']:
        v = P['iphone']['images'][n.split('/')[1]]
        out[n] = (qvec_to_R(np.array(v['q'])), np.array(v['t']), ip)
    views = view_set(S['params']['tilt'])
    f = S['params']['f']
    K5 = np.array([f, f, VIEW_W / 2, VIEW_H / 2])
    lp = lens_poses(P)
    for v in S['x5']:
        Rl, tl = lp[v['frame']][v['lens']]
        Rv = views[v['view']]
        out[v['name']] = (Rv.T @ Rl, Rv.T @ tl, K5)
    return out


# ---------------------------------------------------------------------------
# v3: upright views with exclusive nearest-axis training cells
# ---------------------------------------------------------------------------

def view_axes(tilt_deg):
    """{key: unit axis in the lens frame} for the centre + ring views."""
    return {k: R[:, 2].copy() for k, R in view_set(tilt_deg).items()}


def upright_rotation(R_wl, axis_l, down_w, fallback_Rv):
    """lens_from_view (columns = view axes in the lens frame) for a view along axis_l whose image
    y axis (down) is world-down projected onto the image plane. Near the vertical (projection
    shorter than 0.15) the roll of fallback_Rv is kept."""
    z = axis_l / np.linalg.norm(axis_l)
    d = R_wl @ down_w
    y = d - (d @ z) * z
    if np.linalg.norm(y) < 0.15:
        y = fallback_Rv[:, 1] - (fallback_Rv[:, 1] @ z) * z
    y = y / np.linalg.norm(y)
    x = np.cross(y, z)
    return np.stack([x, y, z], 1)


def cell_mask(rays_l, axes, key, overlap_deg):
    """Rays (..., 3, unit, lens frame) whose angle to axes[key] is within overlap_deg of the
    angle to the nearest axis: each lens ray is trained by one view (+ a thin overlap band)."""
    A = np.stack(list(axes.values()))
    k = list(axes).index(key)
    c = np.clip(rays_l @ A.T, -1, 1)
    best = np.arccos(c.max(-1))
    own = np.arccos(c[..., k])
    return own <= best + np.radians(overlap_deg)


def render_upright(img_p, img_o, Lp, Lo, R_o_p, R_v, f, ss=2):
    """Pinhole view (VIEW_W x VIEW_H, focal f) from the primary fisheye img_p along R_v
    (lens_from_view, primary lens frame), ss x supersampled (bicubic, then INTER_AREA). Pixels
    outside the primary lens field are filled from the other lens (img_o, R_o_p = other-from-
    primary rotation) at 1x, so the image has natural content everywhere (they are never trained).
    -> image, unit lens rays at 1x (H, W, 3), primary-valid mask (H, W)."""
    import cv2
    u2, v2, _ = view_map(Lp, R_v, f, step=1.0 / ss)
    out = cv2.remap(img_p, u2, v2, cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
    del u2, v2
    if ss > 1:
        out = cv2.resize(out, (VIEW_W, VIEW_H), interpolation=cv2.INTER_AREA)
    rays = view_rays(f) @ R_v.T
    u1, v1, _ = mei_project(rays, Lp)
    inside = (u1 >= 0) & (v1 >= 0)
    if img_o is not None and (~inside).any():
        ro = rays[~inside] @ R_o_p.T
        uo, vo, _ = mei_project(ro, Lo)
        mu = np.full(rays.shape[:2], -1, np.float32)
        mv = np.full(rays.shape[:2], -1, np.float32)
        mu[~inside], mv[~inside] = uo, vo
        fill = cv2.remap(img_o, mu, mv, cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
        out[~inside] = fill[~inside]
    return out, rays, inside
