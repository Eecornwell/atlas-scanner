#!/usr/bin/env python3
"""Preflight check for an upload zip, before a long pipeline run. Standard
library only, so it runs on the laptop and on the EC2 box (python3
check_upload.py <zip>). Reads only the zip directory and the small model files,
so it takes seconds even for a 23 GB zip.

Checks, for the pipeline's uploaded-model path (RUN_RECON=false, RUN_TRAIN=true):
  * sparse/0/cameras.bin, images.bin, points3D.bin present (that path reads
    only binary: colmap_to_nerfstudio_cam.py opens cameras.bin), and parse
  * no text model next to it (two models that can drift apart)
  * every images.bin name exists under images/, and every image is in the model
  * a mask for every image (masks/<image>.png), if masks/ exists
  * a depth map for every image (depth/<view>_<idx>.png), if depth/ exists
  * camera ids referenced by images exist; point count
For an archive A zip (no sparse/): images, masks, rig_config.json, priors.

Prints a fingerprint (size, entry count, CRC of sparse/0/cameras.bin and
images.bin) to compare the laptop and EC2 copies. Exit 1 on any error.
"""
import json
import os
import struct
import sys
import zipfile


def read_cameras(b):
    n = struct.unpack_from("<Q", b, 0)[0]
    off, cams = 8, {}
    nparams = {0: 3, 1: 4, 2: 4, 3: 5, 4: 8, 5: 8, 6: 12, 7: 5, 8: 4, 9: 5, 10: 12}
    for _ in range(n):
        cid, model, w, h = struct.unpack_from("<iiQQ", b, off)
        off += 24
        k = nparams[model]
        cams[cid] = (model, w, h, struct.unpack_from(f"<{k}d", b, off))
        off += 8 * k
    return cams, off == len(b)


def read_images(b):
    n = struct.unpack_from("<Q", b, 0)[0]
    off, out = 8, []
    for _ in range(n):
        iid, *pose, cid = struct.unpack_from("<I7dI", b, off)
        off += 64
        end = b.index(b"\0", off)
        name = b[off:end].decode()
        off = end + 1
        n2 = struct.unpack_from("<Q", b, off)[0]
        off += 8 + 24 * n2
        out.append((iid, cid, name))
    return out, off == len(b)


class Folder:
    """The zip interface used below, over an unpacked folder (the pipeline also takes one)."""

    def __init__(self, root):
        self.root = root
        self.names = []
        for r, _, fs in os.walk(root):
            for f in fs:
                self.names.append(os.path.relpath(os.path.join(r, f), root).replace(os.sep, "/"))

    def read(self, name):
        with open(os.path.join(self.root, name), "rb") as f:
            return f.read()

    def open(self, name):
        return open(os.path.join(self.root, name), "rb")


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    if os.path.isdir(path):
        z = Folder(path)
        names = set(z.names)
        infos = {}
        size = sum(os.path.getsize(os.path.join(path, n)) for n in names if n.startswith("sparse/"))
        print(f"(folder; this is what the pipeline uses when FILENAME has no .zip and "
              f"<DATASET_PATH>/<FILENAME>.zip does not exist)")
    else:
        z = zipfile.ZipFile(path)
        infos = {i.filename: i for i in z.infolist()}
        names = set(infos)
        size = os.path.getsize(path)
    err, warn = [], []
    images = {n[len("images/"):] for n in names if n.startswith("images/") and not n.endswith("/")}
    print(f"{os.path.basename(path.rstrip('/'))}: {size / 2 ** 30:.2f} GB, {len(names)} entries, "
          f"{len(images)} images")
    if not images:
        err.append("no images/ entries")

    sp = "sparse/0/"
    has_bin = [f"{sp}{f}.bin" in names for f in ("cameras", "images", "points3D")]
    has_txt = [f"{sp}{f}.txt" in names for f in ("cameras", "images", "points3D")]
    model = any(has_bin) or any(has_txt) or any(n.startswith("colmap/sparse/") for n in names)
    if any(n.startswith("colmap/sparse/") for n in names):
        warn.append("model under colmap/sparse/ (checked layout is sparse/0/)")
    if model:
        print("kind: archive B (uploaded COLMAP model) -> RUN_RECON=false, RUN_TRAIN=true")
        if not all(has_bin):
            err.append("sparse/0 needs cameras.bin, images.bin and points3D.bin; the RUN_RECON=false path "
                       f"does not convert text models (found bin {has_bin}, txt {has_txt})")
        if any(has_txt):
            warn.append("text model next to the binary one; remove it so only one model exists")
        if all(has_bin):
            cams, ok_c = read_cameras(z.read(sp + "cameras.bin"))
            imgs, ok_i = read_images(z.read(sp + "images.bin"))
            npts = struct.unpack_from("<Q", z.open(sp + "points3D.bin").read(8))[0]
            if not ok_c or not ok_i:
                err.append("cameras.bin or images.bin did not parse to the end of the file")
            print(f"model: {len(cams)} camera(s) {[(c[0], c[1], c[2]) for c in cams.values()]}, "
                  f"{len(imgs)} images, {npts} points3D")
            in_model = {n for _, _, n in imgs}
            missing = sorted(in_model - images)
            extra = sorted(images - in_model)
            if missing:
                err.append(f"{len(missing)} model images not in images/, e.g. {missing[:3]}")
            if extra:
                warn.append(f"{len(extra)} images not in the model (not trained), e.g. {extra[:3]}")
            bad_cam = [n for _, c, n in imgs if c not in cams]
            if bad_cam:
                err.append(f"{len(bad_cam)} images reference a missing camera id")
            if npts == 0:
                warn.append("points3D is empty; every trainer initialises from it")
            import zlib
            for f in ("cameras.bin", "images.bin"):
                crc = infos[sp + f].CRC if infos else zlib.crc32(z.read(sp + f))
                print(f"fingerprint {sp}{f}: crc32 {crc:08x}")
    else:
        print("kind: archive A (images only) -> RUN_RECON=true")
        if "rig_config.json" not in names:
            warn.append("no rig_config.json")

    if any(n.startswith("masks/") for n in names):
        stem = lambda i: os.path.splitext(i)[0] + ".png"
        if model:
            # RUN_RECON=false: main.py renames <image>.png only when the two extensions match
            # (x.png.png), then writes an all-white masks/<stem>.png for every image whose
            # <stem>.png is missing, and the trainer picks that blank one. So the mask must
            # already be masks/<stem>.png (y000/000000.png for images/y000/000000.webp).
            miss = [i for i in images if f"masks/{stem(i)}" not in names]
            if miss:
                n_colmap = sum(f"masks/{i}.png" in names for i in miss)
                err.append(f"{len(miss)} images without masks/<view>/<stem>.png, e.g. {[stem(i) for i in miss[:2]]}"
                           + (f"; {n_colmap} have COLMAP-style <image>.png masks, which this pipeline path "
                              "replaces with blank masks (rename *.webp.png / *.jpg.png -> *.png)" if n_colmap else ""))
        else:
            miss = [i for i in images if f"masks/{i}.png" not in names]
            if miss:
                err.append(f"{len(miss)} images without masks/<image>.png, e.g. {miss[:3]}")
    if any(n.startswith("depth/") for n in names):
        # two layouts the dn-splatter preprocess matches: flat depth/<view>_<stem>.png (Rooster)
        # or nested depth/<view>/<stem>.png (bathroom datasets)
        flat = {i: "depth/" + os.path.splitext(i)[0].replace("/", "_") + ".png" for i in images}
        nested = {i: "depth/" + os.path.splitext(i)[0] + ".png" for i in images}
        miss = sorted(i for i in images if flat[i] not in names and nested[i] not in names)
        if miss:
            err.append(f"{len(miss)} images without a depth map (depth/<view>_<stem>.png or "
                       f"depth/<view>/<stem>.png), e.g. {miss[:3]}")
        else:
            n_nested = sum(nested[i] in names for i in images)
            print(f"depth: {len(images)} maps ({'nested depth/<view>/<stem>.png' if n_nested else 'flat depth/<view>_<stem>.png'})")
    if "manifest.json" in names:
        m = json.loads(z.read("manifest.json"))
        print(f"manifest: {m.get('archive', '')[:90]}")
        if m.get("pipeline"):
            print(f"settings: {m['pipeline']}")

    for w in warn:
        print("WARNING:", w)
    for e in err:
        print("ERROR:", e)
    print("PASS" if not err else "FAIL")
    sys.exit(1 if err else 0)


if __name__ == "__main__":
    main()
