"""Turn a hand alignment made in SuperSplat into an "initial" matrix for align_series.py.

Load the reference and the source splat into one SuperSplat project, move the source onto the
reference, save the project (.ssproj), then:

    python ssproj_matrix.py project.ssproj --source <part of source splat name> --reference <part of ref name> -o m.json

The matrix maps the source splat file to the reference splat file (SuperSplat entity transforms are
world = T * R(quaternion x,y,z,w) * S on the raw PLY, so M = W_ref^-1 * W_src).
"""
import argparse
import json
import zipfile

import numpy as np


def entity_matrix(s):
    x, y, z, w = s["rotation"]
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    if s.get("localFrame", [0, 0, 0, 1]) != [0, 0, 0, 1] or s.get("localFrameOrigin", [0, 0, 0]) != [0, 0, 0]:
        raise SystemExit(f"{s['name']}: pivot (localFrame) was moved; reset it in SuperSplat and save again")
    M = np.eye(4)
    M[:3, :3] = R * np.array(s["scale"])[None, :]
    M[:3, 3] = s["position"]
    return M


def pick(splats, part):
    hits = [s for s in splats if part.lower() in s["name"].lower()]
    if len(hits) != 1:
        raise SystemExit(f"'{part}' matches {len(hits)} splats: {[s['name'] for s in splats]}")
    return hits[0]


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("project")
ap.add_argument("--source", required=True)
ap.add_argument("--reference", required=True)
ap.add_argument("-o", "--out", required=True)
a = ap.parse_args()
doc = json.loads(zipfile.ZipFile(a.project).read("document.json"))
src, ref = pick(doc["splats"], a.source), pick(doc["splats"], a.reference)
M = np.linalg.inv(entity_matrix(ref)) @ entity_matrix(src)
json.dump({"source": src["name"], "reference": ref["name"], "from": a.project, "matrix": M.tolist(),
           "scale": float(np.cbrt(np.linalg.det(M[:3, :3])))}, open(a.out, "w"), indent=2)
print(f"wrote {a.out} (scale {np.cbrt(np.linalg.det(M[:3, :3])):.4f})")
