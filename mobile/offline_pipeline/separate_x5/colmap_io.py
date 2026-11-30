"""Minimal COLMAP binary model I/O (cameras/images/points3D), no pycolmap needed.

Works for COLMAP 3.x models and for the images/cameras/points3D files of COLMAP 4
models (rigs.bin/frames.bin are ignored; images.bin still carries per-image poses).
"""
import os
import struct

import numpy as np

CAM_MODELS = {0: ('SIMPLE_PINHOLE', 3), 1: ('PINHOLE', 4), 2: ('SIMPLE_RADIAL', 4), 3: ('RADIAL', 5),
              4: ('OPENCV', 8), 5: ('OPENCV_FISHEYE', 8), 6: ('FULL_OPENCV', 12), 7: ('FOV', 5),
              8: ('SIMPLE_RADIAL_FISHEYE', 4), 9: ('RADIAL_FISHEYE', 5), 10: ('THIN_PRISM_FISHEYE', 12)}
MODEL_ID = {v[0]: k for k, v in CAM_MODELS.items()}
PT2D = np.dtype([('x', '<f8'), ('y', '<f8'), ('id', '<u8')])
NO_POINT = np.iinfo(np.uint64).max


def read_cameras(path):
    b = open(path, 'rb').read()
    n, = struct.unpack_from('<Q', b, 0)
    off, cams = 8, {}
    for _ in range(n):
        cid, model, w, h = struct.unpack_from('<IiQQ', b, off)
        name, k = CAM_MODELS[model]
        cams[cid] = dict(model=name, w=int(w), h=int(h), p=np.array(struct.unpack_from(f'<{k}d', b, off + 24)))
        off += 24 + 8 * k
    return cams


def write_cameras(path, cams):
    with open(path, 'wb') as f:
        f.write(struct.pack('<Q', len(cams)))
        for cid in sorted(cams):
            c = cams[cid]
            f.write(struct.pack('<IiQQ', cid, MODEL_ID[c['model']], c['w'], c['h']))
            f.write(struct.pack(f'<{len(c["p"])}d', *c['p']))


def read_images(path):
    b = open(path, 'rb').read()
    n, = struct.unpack_from('<Q', b, 0)
    off, ims = 8, []
    for _ in range(n):
        iid, = struct.unpack_from('<I', b, off)
        q = np.array(struct.unpack_from('<4d', b, off + 4))
        t = np.array(struct.unpack_from('<3d', b, off + 36))
        cam, = struct.unpack_from('<I', b, off + 60)
        end = b.index(b'\x00', off + 64)
        name = b[off + 64:end].decode()
        npts, = struct.unpack_from('<Q', b, end + 1)
        pts = np.frombuffer(b, PT2D, npts, end + 9).copy()
        ims.append(dict(id=iid, q=q, t=t, cam=cam, name=name, pts=pts))
        off = end + 9 + npts * 24
    return ims


def write_images(path, ims):
    with open(path, 'wb') as f:
        f.write(struct.pack('<Q', len(ims)))
        for im in ims:
            f.write(struct.pack('<I', im['id']) + struct.pack('<4d', *im['q']) + struct.pack('<3d', *im['t'])
                    + struct.pack('<I', im['cam']) + im['name'].encode() + b'\x00'
                    + struct.pack('<Q', len(im['pts'])) + im['pts'].astype(PT2D).tobytes())


def read_points(path):
    """Returns dict pid -> dict(xyz, rgb, err, track (N,2) uint32 [image_id, point2D_idx])."""
    b = open(path, 'rb').read()
    n, = struct.unpack_from('<Q', b, 0)
    off, pts = 8, {}
    for _ in range(n):
        pid, = struct.unpack_from('<Q', b, off)
        xyz = np.array(struct.unpack_from('<3d', b, off + 8))
        rgb = np.frombuffer(b, np.uint8, 3, off + 32).copy()
        err, = struct.unpack_from('<d', b, off + 35)
        tl, = struct.unpack_from('<Q', b, off + 43)
        tr = np.frombuffer(b, '<u4', tl * 2, off + 51).reshape(-1, 2).copy()
        pts[pid] = dict(xyz=xyz, rgb=rgb, err=err, track=tr)
        off += 51 + tl * 8
    return pts


def write_points(path, pts):
    with open(path, 'wb') as f:
        f.write(struct.pack('<Q', len(pts)))
        for pid in sorted(pts):
            p = pts[pid]
            tr = np.asarray(p['track'], '<u4').reshape(-1, 2)
            f.write(struct.pack('<Q', pid) + struct.pack('<3d', *p['xyz']) + bytes(np.asarray(p['rgb'], np.uint8))
                    + struct.pack('<d', p['err']) + struct.pack('<Q', len(tr)) + tr.tobytes())


def read_model(d):
    return (read_cameras(os.path.join(d, 'cameras.bin')), read_images(os.path.join(d, 'images.bin')),
            read_points(os.path.join(d, 'points3D.bin')))


def write_model(d, cams, ims, pts):
    os.makedirs(d, exist_ok=True)
    write_cameras(os.path.join(d, 'cameras.bin'), cams)
    write_images(os.path.join(d, 'images.bin'), ims)
    write_points(os.path.join(d, 'points3D.bin'), pts)


def verify(cams, ims, pts):
    """Every observation <-> track entry consistent, every image's camera exists."""
    by_id = {im['id']: im for im in ims}
    for im in ims:
        assert im['cam'] in cams, (im['name'], im['cam'])
        ok = im['pts']['id'] != NO_POINT
        for idx in np.nonzero(ok)[0]:
            pid = int(im['pts']['id'][idx])
            assert pid in pts, (im['name'], pid)
    for pid, p in pts.items():
        for iid, idx in p['track']:
            assert int(by_id[int(iid)]['pts']['id'][int(idx)]) == pid, (pid, iid, idx)
    return True


def qvec_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_qvec(R):
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    q = np.array([w, x, y, z])
    return q if q[0] >= 0 else -q


def centre(im):
    return -qvec_to_R(im['q']).T @ im['t']
