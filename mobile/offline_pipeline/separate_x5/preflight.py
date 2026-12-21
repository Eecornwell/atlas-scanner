"""Preflight for build.py (standard library only): interpreters and their packages, COLMAP, ffmpeg, the
YOLO weights, the inputs and free disk space.

check(cfg, full) -> number of failures. full=False only checks that files exist and warns about disk space
(every run does that); full=True (build.py --check) also starts each interpreter, COLMAP and ffmpeg."""
import json
import os
import shutil
import subprocess
import zipfile

import common

PROBES = {
    'python_pycolmap': (
        'ingest, colmap, align, rig, verify',
        "import json, sys, numpy, scipy, cv2, PIL, pycolmap\n"
        "print(json.dumps(dict(python=sys.version.split()[0], numpy=numpy.__version__, scipy=scipy.__version__,"
        " opencv=cv2.__version__, pillow=PIL.__version__, pycolmap=pycolmap.__version__,"
        " rig_api=all(hasattr(pycolmap, n) for n in ('Rig', 'Frame', 'Sim3d', 'BundleAdjustmentGauge')))))"),
    'python_open3d': (
        'masks, lidar, select, denoise, views, color, package',
        "import json, sys, numpy, scipy, cv2, open3d, torch, ultralytics\n"
        "print(json.dumps(dict(python=sys.version.split()[0], numpy=numpy.__version__, scipy=scipy.__version__,"
        " opencv=cv2.__version__, open3d=open3d.__version__, torch=torch.__version__, cuda=torch.cuda.is_available(),"
        " ultralytics=ultralytics.__version__, dis_flow=hasattr(cv2, 'DISOpticalFlow_create'))))"),
}
# Reference run (bathroom 'after', 300 pairs, 1,339 frames): work folder 7.9 GB, denoised frames 3.1 GB, zip 2.0 GB
GB_FIXED, GB_PER_PAIR, GB_TDN_PER_PAIR, MB_PER_FRAME = 0.8, 0.021, 0.011, 1.5


class Report:
    def __init__(self):
        self.fails = 0

    def line(self, level, what, msg):
        if level == 'FAIL':
            self.fails += 1
        print(f'  [{level:4s}] {what}: {msg}', flush=True)


def run(cmd, env=None, timeout=600):
    """-> (exit code, stdout, last stderr line)"""
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=timeout, encoding='utf-8',
                           errors='replace')
        err = r.stderr.strip().splitlines()
        return r.returncode, r.stdout, err[-1] if err else ''
    except (OSError, subprocess.SubprocessError) as e:
        return -1, '', str(e)


def last(text, default=''):
    lines = text.strip().splitlines()
    return lines[-1] if lines else default


def free_gb(p):
    p = os.path.abspath(p)
    while not os.path.exists(p) and os.path.dirname(p) != p:
        p = os.path.dirname(p)
    return shutil.disk_usage(p).free / 1e9, os.path.splitdrive(p)[0].upper() or p


def check_inputs(cfg, rep, env, full):
    s = cfg.get('session')
    if not s:
        rep.line('FAIL', 'session', '--session is required on the first run')
    elif os.path.isfile(s):
        try:
            names = zipfile.ZipFile(s).namelist()
            ok = any('colmap/sparse/0/' in n for n in names) and any('colmap/images/face_iphone/' in n for n in names)
            rep.line('ok' if ok else 'FAIL', 'session', f'{s} ({os.path.getsize(s) / 1e9:.2f} GB zip)' if ok else
                     f'{s} has no colmap/sparse/0 or colmap/images/face_iphone: not an AtlasMobile session export')
        except zipfile.BadZipFile:
            rep.line('FAIL', 'session', f'{s} is not a zip file')
    elif os.path.isdir(s):
        ok = any(os.path.isdir(os.path.join(r, 'colmap', 'sparse', '0')) for r, _, _ in os.walk(s))
        rep.line('ok' if ok else 'FAIL', 'session', s if ok else f'no colmap/sparse/0 under {s}')
    else:
        rep.line('FAIL', 'session', f'{s} not found')
    x = cfg.get('x5')
    if not x:
        rep.line('FAIL', 'x5', '--x5 is required on the first run')
    elif os.path.isdir(x):
        n = len([f for f in os.listdir(x) if f.lower().endswith('.jpg')])
        rep.line('ok' if n else 'FAIL', 'x5', f'{x}: {n} .jpg stills' if n else f'no .jpg stills in {x}')
    elif os.path.isfile(x):
        if not full:
            rep.line('ok', 'x5', f'{x} ({os.path.getsize(x) / 1e9:.2f} GB)')
            return
        code, out, _ = run(['ffprobe', '-v', 'error', '-select_streams', 'v', '-show_entries', 'stream=codec_name,width,'
                            'height,r_frame_rate:format=duration', '-of', 'json', x], env=env, timeout=120)
        try:
            info = json.loads(out[out.index('{'):])
            vs = info.get('streams', [])
            dur = float(info.get('format', {}).get('duration', 0))
        except (ValueError, KeyError):
            vs, dur = [], 0
        if len(vs) == 2:
            rep.line('ok', 'x5', f'{os.path.basename(x)}: 2 lens streams {vs[0]["codec_name"]} {vs[0]["width"]}x'
                                 f'{vs[0]["height"]} at {vs[0]["r_frame_rate"]} fps, {dur:.0f} s')
        else:
            rep.line('FAIL', 'x5', f'{x}: {len(vs)} video streams; pass the VID_..._00_... .insv, which holds both '
                                   f'lenses (not the .lrv preview)')
    else:
        rep.line('FAIL', 'x5', f'{x} not found')


def check_disk(cfg, rep):
    x = cfg.get('x5') or ''
    video = os.path.isfile(x)
    pairs = int(cfg['pairs_target']) if video else (len(os.listdir(x)) if os.path.isdir(x) else int(cfg['pairs_target']))
    s = cfg.get('session') or ''
    sess_gb = os.path.getsize(s) / 1e9 if os.path.isfile(s) else 0.0
    frames = cfg['ram_gb'] * 2 ** 30 / (1440 * 1920 * 29)
    need = {}
    for p, gb in ((cfg['work'], GB_FIXED + 0.7 * sess_gb + GB_PER_PAIR * pairs),
                  (cfg.get('tdn_dir') or cfg['work'], GB_TDN_PER_PAIR * pairs if video else 0.0),
                  (cfg.get('out_zip') or cfg['work'], MB_PER_FRAME * frames / 1000)):
        f, drive = free_gb(p)
        need.setdefault(drive, [0.0, f])[0] += gb
    for drive, (gb, f) in need.items():
        rep.line('ok' if f >= gb else 'WARN', f'disk {drive}', f'{f:.1f} GB free, a full build needs about {gb:.1f} GB '
                 f'there (work folder, denoised frames, zip; less when stages are already done)')


def check(cfg, full):
    rep = Report()
    env = common.tool_env(cfg)
    print('preflight' + (' (full)' if full else '') + ':', flush=True)
    for key, (stages, probe) in PROBES.items():
        exe = cfg[key]
        if not os.path.isfile(exe):
            rep.line('FAIL', key, f'{exe} not found (stages {stages}); set {key}=<python.exe> in settings.local.json')
            continue
        if not full:
            continue
        code, out, err = run([exe, '-c', probe], env=env)
        try:
            v = json.loads(last(out))
        except ValueError:
            rep.line('FAIL', key, f'{exe}: {err or f"exit {code}"}; install requirements-{key.split("_")[1]}.txt')
            continue
        flags = {k: v.pop(k) for k in ('rig_api', 'cuda', 'dis_flow') if k in v}
        rep.line('ok', key, f'{exe}: ' + ', '.join(f'{k} {x}' for k, x in v.items()))
        if flags.get('rig_api') is False:
            rep.line('FAIL', key, 'pycolmap has no Rig/Frame/Sim3d API: needs pycolmap >= 4.2')
        if flags.get('dis_flow') is False:
            rep.line('FAIL', key, 'OpenCV has no DISOpticalFlow (denoise stage)')
        if flags.get('cuda') is False:
            rep.line('WARN', key, 'torch sees no CUDA GPU: YOLO runs on the CPU, the masks and views stages get much slower')
    cr = cfg['colmap_root']
    exe = os.path.join(cr, 'bin', 'colmap.exe')
    if not os.path.isfile(exe):
        rep.line('FAIL', 'colmap', f'{exe} not found; set colmap_root to the COLMAP 3.9.1 Windows CUDA folder')
    elif full:
        cenv = dict(env, PATH=os.path.join(cr, 'lib') + os.pathsep + env['PATH'], QT_PLUGIN_PATH=os.path.join(cr, 'lib', 'plugins'))
        code, out, _ = run([exe, 'help'], env=cenv, timeout=120)
        head = ' '.join(out.strip().splitlines()[:2])
        rep.line('ok' if code == 0 and 'COLMAP' in head else 'FAIL', 'colmap', head[:160] or f'exit {code}')
        if code == 0 and 'with CUDA' not in head:
            rep.line('WARN', 'colmap', 'not a CUDA build: SIFT extraction and matching run on the CPU (hours longer)')
    for tool in ('ffmpeg', 'ffprobe'):
        where = shutil.which(tool, path=env['PATH'])
        if not where:
            rep.line('FAIL', tool, 'not found on PATH; install ffmpeg or set ffmpeg_dir to its bin folder')
        elif full:
            code, out, _ = run([tool, '-hide_banner', '-version'], env=env, timeout=60)
            rep.line('ok' if code == 0 else 'FAIL', tool, f'{where}: {out.splitlines()[0][:90] if out else code}')
    if full and shutil.which('ffmpeg', path=env['PATH']):
        _, dec, _ = run(['ffmpeg', '-hide_banner', '-decoders'], env=env, timeout=60)
        if ' hevc ' not in dec:
            rep.line('FAIL', 'ffmpeg', 'no HEVC decoder (the X5 video is HEVC)')
        hw = cfg.get('ffmpeg_hwaccel')
        if hw:
            _, acc, _ = run(['ffmpeg', '-hide_banner', '-hwaccels'], env=env, timeout=60)
            rep.line('ok' if hw in acc.split() else 'FAIL', 'ffmpeg_hwaccel',
                     f'{hw} available' if hw in acc.split() else f'{hw} not offered by this ffmpeg; set ffmpeg_hwaccel= '
                                                                f'(empty) to decode on the CPU')
    if full and os.path.isfile(cfg['python_open3d']):
        code, out, err = run([cfg['python_open3d'], '-c', 'import sys; sys.path.insert(0, sys.argv[1]); import common; '
                              'print(common.yolo_weights({"yolo_weights": sys.argv[2]}))', common.HERE,
                              cfg['yolo_weights']], env=env, timeout=1800)
        rep.line('ok' if code == 0 else 'FAIL', 'yolo_weights', last(out, err or f'exit {code}'))
    check_inputs(cfg, rep, env, full)
    check_disk(cfg, rep)
    print(f'preflight: {rep.fails} problem(s)', flush=True)
    return rep.fails
