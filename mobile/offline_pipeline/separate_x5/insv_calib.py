"""Read the Insta360 factory lens calibration from an .insv file.

Every X-series .insv carries the camera's own calibration in its trailer: the
`offset` string in the INFO record (a protobuf). This tool turns it into a
lens.json that render_views.py, sync_check.py and seam_check.py read, in video
pixels, for insv stream 0 (lens "a") and stream 1 (lens "b").

Format, as documented by telemetry-parser (github.com/AdrianEddy/telemetry-parser,
MIT; src/insta360/rig.rs) and video-types (geometry.rs, LensModel::Mei):

  offset = <num lenses>_ <27 fields per lens> ... _<tail>
  tail   = (version << 16) | (X << 8); version 6 = "RadtanDistortPro"; X = 5
           means lens 0 is mirrored (not seen on the X6, which writes 4)
  lens   = xi fx fy cx cy yaw pitch roll tx ty tz d0..d12 W H lens_type
           pixels in the side-by-side calibration frame (W = both lenses),
           angles in degrees, translation in metres
  model  = unified sphere (Mei):  m = (X, Y) / (xi*|P| + Z), then
           R  = 1 + d0 r2 + d1 r4 + d2 r6 + d3 r8 + d4 r10
           xd = mx R + (r2 + 2mx2)(d5 + d7 r2) + 2 mx my (d6 + d8 r2) + d9 r2 + d11 r4
           yd = my R + (r2 + 2my2)(d6 + d8 r2) + 2 mx my (d5 + d7 r2) + d10 r2 + d12 r4
           u = cx + fx xd,  v = cy + fy yd
  rotation (vendor, world -> camera) = Ry(pitch + 90) Rz(yaw) Rx(roll), with an
           extra Rz(180) on lens 0 of a two-lens body
  window   window_crop_info (field 27) is the sensor window the string describes
           and the part the camera recorded: centres move by -(src - dst)/2 -
           offset, then calibration pixels scale onto the picture by
           picture_w / (dst_w - 1)
  tracks   pano_record_multi_track_order (field 80) = 1 (TRACK0_STREAM10) means
           the tracks are in reverse lens order: stream 0 holds lens 1

    python insv_calib.py VID_..._00_..insv --out lens.json [--vehicle-lens vehicles/<v>/lens.json]
"""
import argparse
import json
import os
import struct

import numpy as np
from scipy.spatial.transform import Rotation

MAGIC = b"8db42d694ccc418790edff439fe026bf"
FIELDS_PER_LENS = {6: 27, 3: 19}
INFO_RECORD = 0x101


def _varint(b, i):
    r = s = 0
    while True:
        c = b[i]
        i += 1
        r |= (c & 0x7F) << s
        s += 7
        if c < 0x80:
            return r, i


def _fields(b):
    """Top-level protobuf fields: {number: [values]} (varints as int, bytes as bytes)."""
    out, i = {}, 0
    while i < len(b):
        key, i = _varint(b, i)
        fn, wt = key >> 3, key & 7
        if wt == 0:
            v, i = _varint(b, i)
        elif wt == 2:
            n, i = _varint(b, i)
            v, i = b[i:i + n], i + n
        elif wt == 1:
            v, i = struct.unpack("<d", b[i:i + 8])[0], i + 8
        elif wt == 5:
            v, i = struct.unpack("<f", b[i:i + 4])[0], i + 4
        else:
            raise ValueError(f"protobuf wire type {wt} at {i}")
        out.setdefault(fn, []).append(v)
    return out


def read_info(insv):
    """The INFO record (protobuf bytes) from the .insv trailer."""
    size = os.path.getsize(insv)
    with open(insv, "rb") as f:
        f.seek(size - 32)
        if f.read(32) != MAGIC:
            raise SystemExit(f"{insv}: no Insta360 trailer")
        f.seek(size - 40)
        total, _ver = struct.unpack("<II", f.read(8))
        f.seek(size - total)
        tr = f.read(total)
    pos = len(tr) - 72  # records end before the 72-byte footer
    while pos > 6:
        rid, rsz = struct.unpack("<HI", tr[pos - 6:pos])
        if rsz == 0 or rsz > pos - 6:
            break
        if rid == INFO_RECORD:
            return tr[pos - 6 - rsz:pos - 6]
        pos -= 6 + rsz
    raise SystemExit(f"{insv}: no INFO record in the trailer")


def parse_offset(s):
    tok = s.split("_")
    tail = int(tok[-1])
    version, x = tail >> 16, (tail >> 8) & 0xFF
    if version not in FIELDS_PER_LENS:
        return None
    n, per = int(tok[0]), FIELDS_PER_LENS[version]
    if len(tok) != n * per + 2:
        return None
    nd = 13 if version == 6 else 5
    lenses = []
    for i in range(n):
        v = [float(t) for t in tok[1 + i * per:1 + (i + 1) * per]]
        lenses.append(dict(xi=v[0], fx=v[1], fy=v[2], cx=v[3], cy=v[4], ypr=v[5:8], t=v[8:11],
                           d=v[11:11 + nd], W=v[11 + nd], H=v[12 + nd], lens_type=int(v[13 + nd])))
    return dict(version=version, x=x, lenses=lenses)


def vendor_rotation(ypr, index, n):
    """World -> camera, the vendor's composition."""
    yaw, pitch, roll = np.radians(ypr)
    R = (Rotation.from_rotvec([0, pitch + np.pi / 2, 0]) * Rotation.from_rotvec([0, 0, yaw])
         * Rotation.from_rotvec([roll, 0, 0]))
    if index == 0 and n == 2:
        R = R * Rotation.from_rotvec([0, 0, np.pi])
    return R


def calibration(insv):
    info = _fields(read_info(insv))
    model = info.get(2, [b""])[0].decode(errors="replace")
    serial = info.get(1, [b""])[0].decode(errors="replace")
    fw = info.get(3, [b""])[0].decode(errors="replace")
    offsets = []
    for fn in (111, 112, 4, 5, 6):  # extended (v6) strings first, then older forms
        for v in info.get(fn, []):
            if isinstance(v, bytes):
                o = parse_offset(v.decode(errors="replace"))
                if o:
                    offsets.append((fn, o, v.decode()))
    if not offsets:
        raise SystemExit(f"{insv}: no usable offset string")
    fn, off, raw = max(offsets, key=lambda t: t[1]["version"])
    if off["x"] == 5:
        raise SystemExit("lens 0 is mirrored (X = 5): not handled")
    crop = _fields(info[27][0]) if 27 in info else {}
    src_w = crop.get(1, [0])[0]; src_h = crop.get(2, [0])[0]
    dst_w = crop.get(3, [0])[0]; dst_h = crop.get(4, [0])[0]
    ox = crop.get(5, [0])[0]; oy = crop.get(6, [0])[0]
    order = info.get(80, [0])[0]
    n = len(off["lenses"])
    frame_w = off["lenses"][0]["W"] / n
    frame_h = off["lenses"][0]["H"]
    if not (src_w and dst_w) or frame_w * src_h != frame_h * src_w:
        src_w = dst_w = frame_w; src_h = dst_h = frame_h; ox = oy = 0
    scale = src_w / frame_w
    res = info.get(19, [b""])[0]
    pic = _fields(res) if res else {}
    pic_w = pic.get(1, [0])[0]
    if not pic_w:
        raise SystemExit("no picture resolution in the INFO record")
    to_pic = pic_w / (dst_w - 1)

    lenses = []
    for i, L in enumerate(off["lenses"]):
        cx = scale * (L["cx"] - frame_w * i + 0.5) - 0.5 - (src_w - dst_w) * 0.5 - ox
        cy = scale * (L["cy"] + 0.5) - 0.5 - (src_h - dst_h) * 0.5 - oy
        lenses.append(dict(
            xi=L["xi"], fx=L["fx"] * scale * to_pic, fy=L["fy"] * scale * to_pic,
            cx=cx * to_pic, cy=cy * to_pic, d=L["d"],
            fov_deg=100.0 if L["lens_type"] in (19, 33, 38, 40, 41, 44, 70, 71, 85, 113, 131, 142, 149, 150, 193) else 95.0,
            R_world_cam=vendor_rotation(L["ypr"], i, n), t=np.array(L["t"]), lens_type=L["lens_type"]))
    # stream k holds lens k, or lens n-1-k when the tracks are reversed
    stream_lens = [n - 1 - k for k in range(n)] if order == 1 and n == 2 else list(range(n))
    a, b = lenses[stream_lens[0]], lenses[stream_lens[1]]
    # cam_b_from_cam_a = vendor_b * vendor_a^-1 (the shared base cancels)
    R_b_a = (b["R_world_cam"] * a["R_world_cam"].inv()).as_matrix()
    # lens origins are stated in the rig frame (rig_from_cam = base * vendor^-1)
    base = vendor_rotation([0.0, 0.0, 90.0], 0, n)
    rig_from_a = base * a["R_world_cam"].inv()
    C_b_in_a = rig_from_a.inv().apply(b["t"] - a["t"])
    keep = ("xi", "fx", "fy", "cx", "cy", "d", "fov_deg", "lens_type")
    return dict(
        camera=model, serial=serial, firmware=fw,
        lens=dict(model="INSTA360_MEI_V6" if off["version"] == 6 else "INSTA360_MEI_V3"),
        a={k: a[k] for k in keep}, b={k: b[k] for k in keep},
        R_b_a=R_b_a.tolist(), C_b_in_a_m=C_b_in_a.tolist(),
        source=dict(file=os.path.basename(insv), field=fn, offset=raw,
                    window_crop=[src_w, src_h, dst_w, dst_h, ox, oy], picture_w=pic_w,
                    track_order=order, stream0_is_lens=stream_lens[0],
                    note="Insta360 factory calibration from the .insv INFO record, in video pixels; "
                         "a = insv stream 0 (front), b = stream 1 (rear)"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("insv")
    ap.add_argument("--out", required=True)
    ap.add_argument("--vehicle-lens", help="vehicle lens.json; its mask/circle fields are carried over")
    args = ap.parse_args()
    cal = calibration(args.insv)
    if args.vehicle_lens:
        v = json.load(open(args.vehicle_lens))
        for k in ("a", "b"):
            if "radius" in v.get(k, {}):
                cal[k]["radius"] = v[k]["radius"]
    json.dump(cal, open(args.out, "w"), indent=1)
    rv = Rotation.from_matrix(np.array(cal["R_b_a"])).as_rotvec()
    print(f"{cal['camera']} {cal['serial']} fw {cal['firmware']}: {cal['lens']['model']}, "
          f"stream 0 = lens {cal['source']['stream0_is_lens']}")
    for k in ("a", "b"):
        L = cal[k]
        print(f"  {k}: xi {L['xi']:.4f} fx {L['fx']:.2f} fy {L['fy']:.2f} cx {L['cx']:.2f} cy {L['cy']:.2f}")
    print(f"  b from a: {np.degrees(np.linalg.norm(rv)):.3f} deg about {np.round(rv / np.linalg.norm(rv), 4)}; "
          f"b centre in a: {np.round(np.array(cal['C_b_in_a_m']) * 1000, 2)} mm")


if __name__ == "__main__":
    main()
