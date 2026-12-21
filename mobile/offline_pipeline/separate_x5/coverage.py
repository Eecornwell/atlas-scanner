"""LiDAR-mesh surface coverage of a camera view (from bathroom-remodel before_v2 s3_screen.py)."""
import cv2
import numpy as np
import open3d as o3d

CANVAS_W, CANVAS_H = 1440, 1920
SEL_STEP = 8
SEL_W, SEL_H = CANVAS_W // SEL_STEP, CANVAS_H // SEL_STEP
VOXEL = 0.03
BYTES_PER_PX = 29
MIN_COS = 0.1
HOLE_REL = 1.15


def direction_bins():
    p = (1 + 5 ** 0.5) / 2
    v = np.array([[-1, p, 0], [1, p, 0], [-1, -p, 0], [1, -p, 0], [0, -1, p], [0, 1, p], [0, -1, -p], [0, 1, -p],
                  [p, 0, -1], [p, 0, 1], [-p, 0, -1], [-p, 0, 1]], float)
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6),
         (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10),
         (8, 6, 7), (9, 8, 1)]
    c = np.array([v[list(t)].mean(0) for t in f])
    return c / np.linalg.norm(c, axis=1, keepdims=True)


def render(scene, R, t, K, W, H):
    fx, fy, cx, cy = K
    sx, sy = CANVAS_W / W, CANVAS_H / H
    j, i = np.meshgrid((np.arange(W) + 0.5) * sx, (np.arange(H) + 0.5) * sy)
    d_cam = np.stack([(j - cx) / fx, (i - cy) / fy, np.ones_like(j)], -1).reshape(-1, 3)
    d_w = d_cam @ R
    o_w = -R.T @ t
    ans = scene.cast_rays(o3d.core.Tensor(np.hstack([np.broadcast_to(o_w, d_w.shape), d_w]).astype(np.float32)))
    z = ans['t_hit'].numpy()
    n = ans['primitive_normals'].numpy()
    cosang = np.abs((n * d_w).sum(1)) / np.linalg.norm(d_w, axis=1)
    z[~np.isfinite(z) | (cosang < MIN_COS)] = 0
    z = z.reshape(H, W).astype(np.float32)
    near = cv2.erode(np.where(z > 0, z, 1e6).astype(np.float32), np.ones((9, 9), np.uint8))
    z[z > HOLE_REL * near] = 0
    return z, d_w.reshape(H, W, 3), cosang.reshape(H, W), o_w


def coverage(scene, bins, R, t, K, valid_lo, quality):
    z, d_w, cosang, o_w = render(scene, R, t, K, SEL_W, SEL_H)
    ok = (z > 0.1) & valid_lo
    if ok.sum() < 50:
        return None
    X = o_w + d_w[ok] * z[ok][:, None]
    vox = np.floor(X / VOXEL).astype(np.int64)
    key = (vox[:, 0] * 73856093) ^ (vox[:, 1] * 19349663) ^ (vox[:, 2] * 83492791)
    res = quality * (K[0] * VOXEL / z[ok]) ** 2 * cosang[ok]
    db = np.argmax((-d_w[ok] / np.linalg.norm(d_w[ok], axis=1, keepdims=True)) @ bins.T, 1)
    uk, inv = np.unique(key, return_inverse=True)
    best = np.zeros(len(uk))
    np.maximum.at(best, inv, res)
    first = np.zeros(len(uk), int)
    first[inv[::-1]] = np.arange(len(inv))[::-1]
    return dict(vox=uk, res=best, dbin=db[first])
