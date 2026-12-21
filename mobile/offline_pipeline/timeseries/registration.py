"""Room-scan registration core used by align_series.py.

Clouds are open3d point clouds with normals. Steps:
  level_and_walls  level a cloud from its floor/ceiling normals and find the wall directions
  coarse           4 x 90-degree yaw x scale x plan translation (FFT correlation of wall occupancy),
                   vertical offset from the ceiling plane
  fine             ICP at 8, 4, 2 cm (similarity with scale, or rigid point-to-plane)
  overlay          plan/side plot of two clouds in the reference room frame
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d

UP0 = np.array([0, -1.0, 0])


def level_and_walls(pc, up0=None):
    """Return R (rows = room x, up, room z) for this cloud. up0: rough up direction (default -Y)."""
    N = np.asarray(pc.normals)
    up = (UP0 if up0 is None else np.asarray(up0, float)).copy()
    up /= np.linalg.norm(up)
    for _ in range(3):
        v = N[np.abs(N @ up) > 0.95]
        up = (v * np.sign(v @ up)[:, None]).mean(0)
        up /= np.linalg.norm(up)
    helper = np.eye(3)[np.argmin(np.abs(up))]  # axis least aligned with up
    e1 = np.cross(up, helper); e1 /= np.linalg.norm(e1)
    e2 = np.cross(up, e1)
    P = np.asarray(pc.points)
    h = P @ up
    W = P[(h > np.percentile(h, 3) + 0.3) & (h < np.percentile(h, 97) - 0.3)]
    W2 = np.stack([W @ e1, W @ e2], 1)

    def sharp(t):
        s = 0.0
        for a in (t, t + np.pi / 2):
            v = W2 @ [np.cos(a), np.sin(a)]
            c, _ = np.histogram(v, bins=np.arange(v.min(), v.max() + 0.01, 0.01))
            s += (c.astype(float) ** 2).sum()
        return s

    th = np.radians(np.arange(0, 90, 0.25))
    t = th[np.argmax([sharp(x) for x in th])]
    th = t + np.radians(np.arange(-0.5, 0.5, 0.02))
    t = th[np.argmax([sharp(x) for x in th])]
    ax = np.cos(t) * e1 + np.sin(t) * e2
    az = np.cross(ax, up)
    return np.stack([ax, up, az])


def plane_peak(v, step=0.005):
    c, ed = np.histogram(v, bins=np.arange(v.min(), v.max() + step, step))
    i = np.argmax(np.convolve(c, [1, 2, 1], "same"))
    return ed[i] + step / 2


def occupancy(Q, origin, shape, res):
    idx = np.floor((Q - origin) / res).astype(int)
    ok = np.all((idx >= 0) & (idx < shape), 1)
    img = np.zeros(shape, np.float32)
    np.add.at(img, (idx[ok, 0], idx[ok, 1]), 1.0)
    img = np.minimum(img, 5.0)  # cap dense blobs so long walls dominate
    # blur 1 px
    k = np.array([0.25, 0.5, 0.25])
    img = np.apply_along_axis(lambda r: np.convolve(r, k, "same"), 0, img)
    img = np.apply_along_axis(lambda r: np.convolve(r, k, "same"), 1, img)
    return img


def coarse(src, ref, Rs, Rr, scales, res=0.02):
    """Search yaw (4 x 90 deg) x scale x plan translation. Returns 4x4 in splat frame and score table."""
    Ps, Pr = np.asarray(src.points) @ Rs.T, np.asarray(ref.points) @ Rr.T  # room frames
    def walls(P):
        h = P[:, 1]
        return P[(h > np.percentile(h, 3) + 0.3) & (h < np.percentile(h, 97) - 0.3)][:, [0, 2]]
    Ws, Wr = walls(Ps), walls(Pr)
    ceil_s = plane_peak(Ps[Ps[:, 1] > np.percentile(Ps[:, 1], 90), 1])
    ceil_r = plane_peak(Pr[Pr[:, 1] > np.percentile(Pr[:, 1], 90), 1])
    lo = np.percentile(Wr, 1, 0) - 1.5
    hi = np.percentile(Wr, 99, 0) + 1.5
    shape = tuple(np.ceil((hi - lo) / res).astype(int) * 2)
    origin = lo - (hi - lo) / 2
    Ir = occupancy(Wr, origin, shape, res)
    Fr = np.fft.rfft2(Ir)
    cs = np.median(Ws, 0)
    results = []
    for k in range(4):
        a = k * np.pi / 2
        R2 = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        for s in scales:
            Q = (Ws - cs) @ R2.T * s + np.median(Wr, 0)
            Is = occupancy(Q, origin, shape, res)
            corr = np.fft.irfft2(Fr * np.conj(np.fft.rfft2(Is)), s=shape)
            j = np.unravel_index(np.argmax(corr), shape)
            shift = np.array([j[0] if j[0] < shape[0] // 2 else j[0] - shape[0],
                              j[1] if j[1] < shape[1] // 2 else j[1] - shape[1]]) * res
            score = corr[j] / np.sqrt((Is ** 2).sum() * (Ir ** 2).sum())
            results.append((score, k, s, shift))
    results.sort(key=lambda r: -r[0])
    score, k, s, shift = results[0]
    # Build similarity: room_s -> rotate yaw about up -> scale -> translate (plan + vertical)
    a = k * np.pi / 2
    # In room frame coordinates (x, up, z) the plan is (x, z): yaw rotation acting on (x, z)
    Ryaw = np.array([[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]])
    t_room = np.zeros(3)
    c3 = np.array([cs[0], 0, cs[1]])
    m3 = np.array([np.median(Wr, 0)[0], 0, np.median(Wr, 0)[1]])
    t_room = m3 - s * (Ryaw @ c3) + np.array([shift[0], 0, shift[1]])
    t_room[1] = ceil_r - s * ceil_s
    # splat-frame: x_r = Rr^T ( s Ryaw Rs x_s + t_room )
    M = np.eye(4)
    M[:3, :3] = s * Rr.T @ Ryaw @ Rs
    M[:3, 3] = Rr.T @ t_room
    return M, results


def fine(src, ref, M0, with_scale):
    M = M0.copy()
    log = []
    for d in (0.08, 0.04, 0.02):
        if with_scale:
            est = o3d.pipelines.registration.TransformationEstimationPointToPoint(with_scaling=True)
        else:
            est = o3d.pipelines.registration.TransformationEstimationPointToPlane(
                o3d.pipelines.registration.TukeyLoss(k=d))
        r = o3d.pipelines.registration.registration_icp(
            src, ref, d, M, est, o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
        M = r.transformation
        log.append({"max_dist_m": d, "fitness": r.fitness, "inlier_rmse_m": r.inlier_rmse})
    return M, log


def overlay(src, ref, M, Rr, path, title):
    Ps = (np.asarray(src.points) @ M[:3, :3].T + M[:3, 3]) @ Rr.T
    Pr = np.asarray(ref.points) @ Rr.T
    lo, hi = np.percentile(Pr, 1, 0) - 0.5, np.percentile(Pr, 99, 0) + 0.5
    fig, ax = plt.subplots(1, 3, figsize=(27, 9))
    for P, c in ((Pr, "tab:blue"), (Ps, "tab:red")):
        h = P[:, 1]
        sel = (h > np.percentile(Pr[:, 1], 3) + 0.3) & (h < np.percentile(Pr[:, 1], 97) - 0.3)
        ax[0].scatter(P[sel, 0], P[sel, 2], s=0.05, c=c, alpha=0.4)
        ax[1].scatter(P[:, 0], P[:, 1], s=0.05, c=c, alpha=0.2)
        ax[2].scatter(P[:, 2], P[:, 1], s=0.05, c=c, alpha=0.2)
    ax[0].set_xlim(lo[0], hi[0]); ax[0].set_ylim(lo[2], hi[2]); ax[0].set_title(f"{title}: plan, wall heights (blue = ref, red = aligned)")
    ax[1].set_xlim(lo[0], hi[0]); ax[1].set_ylim(lo[1], hi[1]); ax[1].set_title("side (room x vs up)")
    ax[2].set_xlim(lo[2], hi[2]); ax[2].set_ylim(lo[1], hi[1]); ax[2].set_title("side (room z vs up)")
    for a in ax:
        a.set_aspect("equal"); a.grid(True, alpha=0.3)
    fig.savefig(path, dpi=70)
    plt.close(fig)
