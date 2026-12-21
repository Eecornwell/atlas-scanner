"""Colour samples and the colour model (bathroom-remodel demo v3 s8_color.py).

Samples: LiDAR-mesh vertices on a 3 cm grid, visible in an image (ray-cast depth), facing it, inside its
eroded mask; linear-sRGB mean of a 7x7 patch; textured, clipped or very dark patches dropped.
Model per X5 lens: pred = e_i * (M c) / V(theta); e_i per frame and lens (auto-exposure), M diagonal
(a full 3x3 only when its cross terms stay small and it beats the diagonal by > 1 level), V vignetting.
Reference: per-point iPhone colour with per-photo exposure gains (used for the reference only; the
iPhone images are not changed).
"""
import cv2
import numpy as np
import open3d as o3d

LUMA = np.array([0.2126, 0.7152, 0.0722])
SAMPLE_VOXEL, PATCH, MAX_STD = 0.03, 7, 0.03


def s2l(x):
    return np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def l2s(x):
    x = np.clip(x, 0, None)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def mesh_points(mesh):
    mesh.compute_vertex_normals()
    pc = o3d.geometry.PointCloud(mesh.vertices)
    pc.normals = mesh.vertex_normals
    pc = pc.voxel_down_sample(SAMPLE_VOXEL)
    return np.asarray(pc.points), np.asarray(pc.normals)


def depth_map(scene, R, t, K, w, h, W, H):
    fx, fy, cx, cy = K
    j, i = np.meshgrid((np.arange(w) + 0.5) * W / w, (np.arange(h) + 0.5) * H / h)
    d = np.stack([(j - cx) / fx, (i - cy) / fy, np.ones_like(j)], -1).reshape(-1, 3) @ R
    o = -R.T @ t
    z = scene.cast_rays(o3d.core.Tensor(np.hstack([np.broadcast_to(o, d.shape), d]).astype(np.float32)))['t_hit'].numpy()
    z[~np.isfinite(z)] = 0
    return z.reshape(h, w)


def sample(scene, X, N, R, t, K, img, mask, R_v=None):
    """-> point ids, linear colours (n, 3), angle from the lens axis (0 for pinhole photos)."""
    H, W = img.shape[:2]
    fx, fy, cx, cy = K
    Pc = X @ R.T + t
    z = Pc[:, 2]
    ok = z > 0.2
    u = np.full(len(X), -1.0)
    v = np.full(len(X), -1.0)
    u[ok], v[ok] = fx * Pc[ok, 0] / z[ok] + cx, fy * Pc[ok, 1] / z[ok] + cy
    C = -R.T @ t
    vd = (X - C) / np.linalg.norm(X - C, axis=1, keepdims=True)
    ok &= (u >= PATCH) & (v >= PATCH) & (u < W - PATCH) & (v < H - PATCH) & (np.abs((N * vd).sum(1)) > 0.3)
    ii = np.flatnonzero(ok)
    empty = (np.zeros(0, np.int64), np.zeros((0, 3), np.float32), np.zeros(0, np.float32))
    if not len(ii):
        return empty
    dw, dh = W // 4, H // 4
    zd = depth_map(scene, R, t, K, dw, dh, W, H)
    zz = zd[np.clip((v[ii] * dh / H).astype(int), 0, dh - 1), np.clip((u[ii] * dw / W).astype(int), 0, dw - 1)]
    ii = ii[(zz > 0) & (np.abs(z[ii] - zz) < 0.02 * zz + 0.01)]
    m = cv2.erode(mask.astype(np.uint8) * 255, np.ones((15, 15), np.uint8))
    ui, vi = u[ii].astype(int), v[ii].astype(int)
    sel = m[vi, ui] > 0
    ii, ui, vi = ii[sel], ui[sel], vi[sel]
    if not len(ii):
        return empty
    im = img[..., ::-1].astype(np.float32) / 255.0
    lin = s2l(im).astype(np.float32)
    luma = im @ LUMA.astype(np.float32)
    col = cv2.blur(lin, (PATCH, PATCH))[vi, ui]
    m1 = cv2.blur(luma, (PATCH, PATCH))[vi, ui]
    m2 = cv2.blur(luma * luma, (PATCH, PATCH))[vi, ui]
    std = np.sqrt(np.maximum(m2 - m1 ** 2, 0))
    keep = (std < MAX_STD) & (cv2.dilate(im.max(2), np.ones((PATCH, PATCH)))[vi, ui] < 0.97) & (col.min(1) > 0.003)
    ii, ui, vi, col = ii[keep], ui[keep], vi[keep], col[keep]
    th = np.zeros(len(ii), np.float32)
    if R_v is not None:
        d = np.stack([(ui + 0.5 - W / 2) / fx, (vi + 0.5 - H / 2) / fy, np.ones(len(ii))], 1) @ np.asarray(R_v).T
        th = np.arccos(np.clip(d[:, 2] / np.linalg.norm(d, axis=1), -1, 1)).astype(np.float32)
    return ii.astype(np.int64), col.astype(np.float32), th


def gmed(key, val, n):
    o = np.argsort(key, kind='stable')
    k, v = key[o], val[o]
    out = np.full((n,) + val.shape[1:], np.nan)
    if len(k):
        s = np.r_[0, np.flatnonzero(np.diff(k)) + 1]
        for a, b in zip(s, np.r_[s[1:], len(k)]):
            out[k[a]] = np.median(v[a:b], axis=0)
    return out


def reference(D, sel):
    pu, pinv = np.unique(D['pid'], return_inverse=True)
    iu, iinv = np.unique(D['img'], return_inverse=True)
    iph = (D['grp'] == 'iphone') & sel
    g = np.ones(len(iu))
    for _ in range(5):
        cc = D['c'] * g[iinv][:, None]
        T = gmed(pinv[iph], cc[iph], len(pu))[pinv]
        r = gmed(iinv[iph], (T[iph] @ LUMA) / np.maximum(cc[iph] @ LUMA, 1e-6), len(iu))
        g = np.where(np.isfinite(r), g * r, g)
        ids = np.unique(iinv[iph])
        g[ids] /= np.median(g[ids])
    return T


def fit(D, train, groups, full_M):
    iu, iinv = np.unique(D['img'], return_inverse=True)
    T = reference(D, train)
    has = np.isfinite(T[:, 0])
    model, gain = {}, np.ones(len(iu))
    for g in groups:
        s = (D['grp'] == g) & has & train
        x0, y, th = D['c'][s], T[s], D['th'][s]
        M, V, e = np.eye(3), np.zeros(2), np.ones(len(iu))
        for _ in range(8):
            vig = 1 + V[0] * th ** 2 + V[1] * th ** 4
            pm = (x0 @ M.T) / vig[:, None]
            r = gmed(iinv[s], (y @ LUMA) / np.maximum(pm @ LUMA, 1e-6), len(iu))
            e = np.clip(np.where(np.isfinite(r), r, e), 0.2, 5.0)
            x = x0 / vig[:, None] * e[iinv[s]][:, None]
            w = np.ones(len(x))
            for _ in range(3):
                if full_M:
                    M = ((y * w[:, None]).T @ x) @ np.linalg.inv((x * w[:, None]).T @ x)
                else:
                    M = np.diag([(w * x[:, c] * y[:, c]).sum() / (w * x[:, c] ** 2).sum() for c in range(3)])
                res = np.linalg.norm(x @ M.T - y, axis=1)
                w = np.minimum(1.0, 2 * 1.4826 * np.median(res) / np.maximum(res, 1e-12))
            med = np.median(e[np.unique(iinv[s])])
            e /= med
            M *= med
            q = ((x0 @ M.T) * e[iinv[s]][:, None]) @ LUMA / np.maximum(y @ LUMA, 1e-6)
            good = np.isfinite(q) & (q > 0.3) & (q < 3)
            V = np.linalg.lstsq(np.stack([th ** 2, th ** 4], 1)[good], q[good] - 1, rcond=None)[0]
        model[g] = dict(M=M, V=V)
        gs = np.unique(iinv[D['grp'] == g])
        gain[gs] = e[gs]
    return model, dict(zip(iu.tolist(), gain.tolist()))


def score(D, test, model, gains):
    T = reference(D, test)
    out = {}
    for g in model:
        s = (D['grp'] == g) & test & np.isfinite(T[:, 0])
        th = D['th'][s]
        M, V = model[g]['M'], model[g]['V']
        e = np.array([gains.get(k, 1.0) for k in D['img'][s]])
        pred = (D['c'][s] @ M.T) / (1 + V[0] * th ** 2 + V[1] * th ** 4)[:, None] * e[:, None]
        out[g] = (float((np.median(np.abs(l2s(D['c'][s]) - l2s(T[s])), 0) * 255).mean()),
                  float((np.median(np.abs(l2s(pred) - l2s(T[s])), 0) * 255).mean()), int(s.sum()))
    return out
