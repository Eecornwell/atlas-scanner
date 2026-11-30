#!/usr/bin/env python3
"""Stage colmap: register the iPhone photos and the X5 lens images in one COLMAP model (COLMAP 3.9 CUDA).

Cameras: iPhone PINHOLE with the ARKit intrinsics (one camera); each X5 lens OPENCV_FISHEYE starting
from the factory model (equidistant focal at 90 deg, factory principal point, fixed). Masks:
masks_colmap. Matching (matching=pairs): every iPhone photo with every image, X5 frames with the
frames within +-x5_window of them (both lenses); or exhaustive. Mapper: one model, focal and
distortion refined, principal points fixed. Sub-steps resume (done markers in <work>/colmap).
Images are hard-linked into <work>/colmap/images (no copy on the same drive).
"""
import glob
import json
import os
import shutil
import sqlite3
import subprocess
import time

import numpy as np

import colmap_io as cio
import common
import x5lens

STAGE = 'colmap'


def run(cfg, label, args):
    cr = cfg['colmap_root']
    env = dict(os.environ, PATH=os.path.join(cr, 'lib') + os.pathsep + os.environ['PATH'],
               QT_PLUGIN_PATH=os.path.join(cr, 'lib', 'plugins'))
    log = common.path(cfg, 'colmap', f'colmap_{label}.log')
    t0 = time.time()
    with open(log, 'w') as f:
        r = subprocess.run([os.path.join(cr, 'bin', 'colmap.exe')] + args, stdout=f, stderr=subprocess.STDOUT, env=env)
    print(f'colmap {label}: exit {r.returncode} in {time.time() - t0:.0f} s', flush=True)
    common.gate(r.returncode == 0, STAGE, f'colmap {label} failed, see {log}')


def done(cfg, step):
    return os.path.isfile(common.path(cfg, 'colmap', step + '.done'))


def mark(cfg, step):
    open(common.path(cfg, 'colmap', step + '.done'), 'w').close()


def link_tree(src, dst):
    os.makedirs(dst, exist_ok=True)
    for f in glob.glob(os.path.join(src, '*.jpg')):
        d = os.path.join(dst, os.path.basename(f))
        if not os.path.exists(d):
            try:
                os.link(f, d)
            except OSError:
                shutil.copy2(f, d)


def main():
    cfg = common.work_arg()
    I = common.inputs(cfg)
    fac = json.load(open(common.path(cfg, 'lens_factory.json')))
    root = common.path(cfg, 'colmap', 'images', '.')
    link_tree(I['iphone_images'], os.path.join(root, 'face_iphone'))
    for k in (0, 1):
        link_tree(os.path.join(cfg['work'], 'images', f'x5_lens{k}'), os.path.join(root, f'x5_lens{k}'))
    db = common.path(cfg, 'colmap', 'database.db')
    masks = os.path.join(cfg['work'], 'masks_colmap')
    lists = {}
    lists['face_iphone'] = sorted('face_iphone/' + os.path.basename(f) for f in glob.glob(os.path.join(root, 'face_iphone', '*.jpg')))
    for k in (0, 1):
        lists[f'x5_lens{k}'] = [f'x5_lens{k}/{n}' for n in I['x5_frames']]

    if not done(cfg, 'extract'):
        if os.path.exists(db):
            os.remove(db)
        cams, _, _ = cio.read_model(I['arkit_model'])
        c = next(iter(cams.values()))
        params = {'face_iphone': ('PINHOLE', ','.join(f'{v:.6f}' for v in c['p']), '3200')}
        for k, L in ((0, 'a'), (1, 'b')):
            d = np.array([[np.sin(np.pi / 2), 0, np.cos(np.pi / 2)]])
            u, _, _ = x5lens.mei_project(d, fac[L])
            f = (u[0] - fac[L]['cx']) / (np.pi / 2)       # equidistant focal matching the factory radius at 90 deg
            params[f'x5_lens{k}'] = ('OPENCV_FISHEYE', f'{f:.3f},{f:.3f},{fac[L]["cx"] + 0.5:.3f},{fac[L]["cy"] + 0.5:.3f},0,0,0,0', '4096')
        for g, (model, p, mx) in params.items():
            lp = common.path(cfg, 'colmap', f'list_{g}.txt')
            open(lp, 'w', newline='\n').write('\n'.join(lists[g]) + '\n')
            run(cfg, f'extract_{g}', ['feature_extractor', '--database_path', db, '--image_path', root,
                                      '--image_list_path', lp, '--ImageReader.single_camera', '1',
                                      '--ImageReader.camera_model', model, '--ImageReader.camera_params', p,
                                      '--ImageReader.mask_path', masks, '--SiftExtraction.max_image_size', mx,
                                      '--SiftExtraction.max_num_features', '16384', '--SiftExtraction.use_gpu', '1'])
        mark(cfg, 'extract')

    if not done(cfg, 'match'):
        if cfg['matching'] == 'exhaustive':
            run(cfg, 'match', ['exhaustive_matcher', '--database_path', db, '--SiftMatching.guided_matching', '1',
                               '--SiftMatching.use_gpu', '1'])
        else:
            iph, n = lists['face_iphone'], len(I['x5_frames'])
            x5 = lists['x5_lens0'] + lists['x5_lens1']
            pairs = set()
            for i, a in enumerate(iph):
                for b in iph[i + 1:] + x5:
                    pairs.add((a, b))
            W = int(cfg['x5_window'])
            for i in range(n):
                for j in range(i + 1, min(n, i + W + 1)):
                    for ka in (0, 1):
                        for kb in (0, 1):
                            pairs.add((lists[f'x5_lens{ka}'][i], lists[f'x5_lens{kb}'][j]))
            pp = common.path(cfg, 'colmap', 'pairs.txt')
            open(pp, 'w', newline='\n').write(''.join(f'{a} {b}\n' for a, b in sorted(pairs)))
            print(f'{len(pairs)} image pairs (exhaustive would be {(len(iph) + len(x5)) * (len(iph) + len(x5) - 1) // 2})',
                  flush=True)
            run(cfg, 'match', ['matches_importer', '--database_path', db, '--match_list_path', pp, '--match_type', 'pairs',
                               '--SiftMatching.guided_matching', '1', '--SiftMatching.use_gpu', '1'])
        mark(cfg, 'match')

    out = common.path(cfg, 'colmap', 'sparse', '.')
    if not done(cfg, 'map'):
        shutil.rmtree(out, ignore_errors=True)
        os.makedirs(out)
        run(cfg, 'map', ['mapper', '--database_path', db, '--image_path', root, '--output_path', out,
                         '--Mapper.multiple_models', '0', '--Mapper.ba_refine_focal_length', '1',
                         '--Mapper.ba_refine_extra_params', '1', '--Mapper.ba_refine_principal_point', '0'])
        mark(cfg, 'map')
    models = [d for d in glob.glob(os.path.join(out, '*')) if os.path.isfile(os.path.join(d, 'images.bin'))]
    common.gate(bool(models), STAGE, 'the mapper produced no model')
    best = max(models, key=lambda d: os.path.getsize(os.path.join(d, 'images.bin')))
    cams, ims, pts = cio.read_model(best)
    reg = {g: sum(im['name'].startswith(g + '/') for im in ims) for g in lists}
    con = sqlite3.connect(db)
    inl = con.execute('select count(*), sum(rows >= 15) from two_view_geometries').fetchone()
    con.close()
    print('registered: ' + ', '.join(f'{g} {reg[g]}/{len(lists[g])}' for g in lists) + f'; {len(pts)} points; '
          f'{inl[1]}/{inl[0]} verified pairs', flush=True)
    for cid, c in sorted(cams.items()):
        print(f'  camera {cid}: {c["model"]} {c["w"]}x{c["h"]} {np.round(c["p"], 4).tolist()}')
    common.report(cfg, STAGE, dict(model=best, points=len(pts), **{f'registered_{g}': reg[g] for g in reg},
                                   **{f'total_{g}': len(lists[g]) for g in lists}))


if __name__ == '__main__':
    main()
