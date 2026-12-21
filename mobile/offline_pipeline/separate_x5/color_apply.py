"""Apply color_model.json to one image (BGR uint8) -> BGR uint8. Shared by the preview and the packager."""
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
_M = None


_PATH = os.path.join(HERE, 'color_model.json')


def set_model(path):
    global _M, _PATH
    _PATH, _M = path, None


def model():
    global _M
    if _M is None:
        _M = json.load(open(_PATH))
    return _M


def s2l(x):
    return np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def l2s(x):
    x = np.clip(x, 0, None)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def knee(y, k):
    """identity below k, then a smooth roll-off that approaches 1 but never reaches it."""
    hi = y > k
    out = y.copy()
    out[hi] = k + (1 - k) * np.tanh((y[hi] - k) / (1 - k))
    return out


def apply(bgr, group, img_key, theta=None):
    m = model()
    if group == 'iphone':
        return bgr
    g = m['groups'][group]
    lin = s2l(bgr[..., ::-1].astype(np.float32) / 255.0)
    lin = lin @ np.array(g['M'], np.float32).T * np.float32(m['gain'].get(img_key, 1.0))
    if theta is not None:
        v1, v2 = g['V']
        # fitted on samples up to ~86 deg; beyond (other-lens fill, never trained) the polynomial
        # extrapolates and can go negative, so hold it at the fitted edge
        theta = np.minimum(theta, np.float32(np.radians(85.0)))
        lin /= (1 + v1 * theta ** 2 + v2 * theta ** 4)[..., None].astype(np.float32)
    s = knee(l2s(lin).astype(np.float32), m['knee'])
    return np.clip(np.round(s[..., ::-1] * 255), 0, 255).astype(np.uint8)


def x5_theta(R_v, f, w, h):
    """angle from the lens axis per view pixel."""
    j, i = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    d = np.stack([(j - w / 2) / f, (i - h / 2) / f, np.ones_like(j)], -1) @ np.asarray(R_v).T
    return np.arccos(np.clip(d[..., 2] / np.linalg.norm(d, axis=-1), -1, 1)).astype(np.float32)
