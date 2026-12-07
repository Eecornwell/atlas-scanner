"""Apply a 4x4 similarity (from align.py) to a 3DGS PLY: positions, rotations, scales and SH bands 1-3.

Usage: python bake.py <in.ply> <transform.json> <out.ply>
"""
import json
import sys

import numpy as np

from plyio import read_ply, write_ply

C1 = 0.4886025119029199
C2 = [1.0925484305920792, -1.0925484305920792, 0.31539156525252005, -1.0925484305920792, 0.5462742152960396]
C3 = [-0.5900435899266435, 2.890611442640554, -0.4570457994644658, 0.3731763325901154,
      -0.4570457994644658, 1.445305721320277, -0.5900435899266435]


def sh_basis(d):
    """Real SH bands 1..3 exactly as the reference 3DGS renderer evaluates them (15 columns)."""
    x, y, z = d[:, 0], d[:, 1], d[:, 2]
    xx, yy, zz = x * x, y * y, z * z
    return np.stack([
        -C1 * y, C1 * z, -C1 * x,
        C2[0] * x * y, C2[1] * y * z, C2[2] * (2 * zz - xx - yy), C2[3] * x * z, C2[4] * (xx - yy),
        C3[0] * y * (3 * xx - yy), C3[1] * x * y * z, C3[2] * y * (4 * zz - xx - yy),
        C3[3] * z * (2 * zz - 3 * xx - 3 * yy), C3[4] * x * (4 * zz - xx - yy),
        C3[5] * z * (xx - yy), C3[6] * x * (xx - 3 * yy),
    ], 1)


def sh_rotation(R):
    """15x15 block-diagonal D with c_new = D @ c_old for a world rotation R (f_new(R d) = f_old(d))."""
    rng = np.random.default_rng(1)
    d = rng.normal(size=(400, 3)); d /= np.linalg.norm(d, axis=1, keepdims=True)
    B_new = sh_basis(d)             # basis at new directions d
    B_old = sh_basis(d @ R)         # same directions seen in the old frame: R^T d
    D = np.zeros((15, 15))
    for a, b in ((0, 3), (3, 8), (8, 15)):
        # Y(d) X = Y(R^T d) for all d  =>  f_old(R^T d) = Y(d) (X c), so c_new = X c
        D[a:b, a:b] = np.linalg.lstsq(B_new[:, a:b], B_old[:, a:b], rcond=None)[0]
    # self-check
    c = rng.normal(size=15)
    assert np.allclose(sh_basis(d @ R.T) @ (D @ c), sh_basis(d) @ c, atol=1e-9), "SH rotation self-check failed"
    return D


def quat_mul(a, b):
    w1, x1, y1, z1 = a.T
    w2, x2, y2, z2 = b.T
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], 1)


def mat_to_quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    x = np.copysign(x, R[2, 1] - R[1, 2]); y = np.copysign(y, R[0, 2] - R[2, 0]); z = np.copysign(z, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def bake(data, M):
    A = M[:3, :3]
    s = np.cbrt(np.linalg.det(A))
    R = A / s
    U, _, Vt = np.linalg.svd(R)  # re-orthonormalise
    R = U @ Vt
    out = data.copy()
    P = np.stack([data["x"], data["y"], data["z"]], 1).astype(np.float64)
    P = P @ (s * R).T + M[:3, 3]
    out["x"], out["y"], out["z"] = P[:, 0], P[:, 1], P[:, 2]
    qR = mat_to_quat(R)
    assert np.allclose(quat_to_mat(qR), R, atol=1e-9)
    q = np.stack([data[f"rot_{i}"] for i in range(4)], 1).astype(np.float64)
    q = quat_mul(np.broadcast_to(qR, q.shape), q)
    for i in range(4):
        out[f"rot_{i}"] = q[:, i]
    for i in range(3):
        out[f"scale_{i}"] = data[f"scale_{i}"] + np.log(s)  # log-space scales
    rest = [n for n in data.dtype.names if n.startswith("f_rest_")]
    if rest:
        k = len(rest) // 3
        assert k == 15, f"expected SH degree 3 (45 f_rest), got {len(rest)}"
        D = sh_rotation(R)
        for ch in range(3):
            C = np.stack([data[f"f_rest_{ch * k + j}"] for j in range(k)], 1).astype(np.float64)
            C = C @ D.T
            for j in range(k):
                out[f"f_rest_{ch * k + j}"] = C[:, j]
    return out


if __name__ == "__main__":
    src, tf, dst = sys.argv[1:4]
    M = np.array(json.loads(open(tf).read())["matrix"], float)
    data, _ = read_ply(src)
    out = bake(data, M)
    write_ply(dst, out)
    print(f"wrote {dst}: {len(out):,} splats, scale {np.cbrt(np.linalg.det(M[:3, :3])):.4f}")
