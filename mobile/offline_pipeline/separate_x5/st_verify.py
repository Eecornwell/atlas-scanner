#!/usr/bin/env python3
"""Stage verify: check_upload.py on the zip (binary model, image names, masks, depth) plus a JPEG quality
sample (all-ones quantisation tables = quality 100). Gate: both pass."""
import io
import os
import random
import subprocess
import sys
import zipfile

from PIL import Image

import common

STAGE = 'verify'


def main():
    cfg = common.work_arg()
    z = cfg['out_zip']
    r = subprocess.run([sys.executable, os.path.join(common.HERE, 'check_upload.py'), z], capture_output=True, text=True)
    print(r.stdout.strip())
    common.gate(r.returncode == 0, STAGE, 'check_upload.py failed (see above)')
    zf = zipfile.ZipFile(z)
    imgs = [n for n in zf.namelist() if n.startswith('images/')]
    random.seed(0)
    bad = []
    for n in random.sample(imgs, min(40, len(imgs))):
        q = Image.open(io.BytesIO(zf.read(n))).quantization
        if any(max(t) > 1 for t in q.values()) and int(cfg['jpeg_quality']) >= 100:
            bad.append(n)
    common.gate(not bad, STAGE, f'{len(bad)} sampled JPEGs are not quality 100, e.g. {bad[:2]}')
    common.report(cfg, STAGE, dict(zip=z, images=len(imgs), jpeg_sampled=min(40, len(imgs))))


if __name__ == '__main__':
    main()
