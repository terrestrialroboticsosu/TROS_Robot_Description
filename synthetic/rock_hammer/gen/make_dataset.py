"""Raw renders (hammer_generate.py) -> YOLO dataset, split by scene (no scene in both train and val).

    python make_dataset.py --config hammer_config.yaml [--val-frac 0.05] [--jpeg 92]

Scenes whose ground is in scene.texture_exclude (read from meta/*.jsonl) are left out, so a ground
excluded after rendering can be dropped without re-rendering.

Writes <dataset_dir>/{images,labels}/{train,val}/ and data.yaml; prints box statistics.
"""
import argparse
import json
import random
import shutil
from collections import defaultdict
from pathlib import Path

import yaml
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument('--config', default='hammer_config.yaml')
ap.add_argument('--val-frac', type=float, default=0.05)
ap.add_argument('--jpeg', type=int, default=92, help='JPEG quality (0 = keep PNG)')
a = ap.parse_args()
cfg_path = Path(a.config).resolve()
cfg = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))


def p(x):
    x = Path(x)
    return x if x.is_absolute() else (cfg_path.parent / x).resolve()


raw, ds = p(cfg['paths']['output_dir']), p(cfg['paths']['dataset_dir'])
excl = set(cfg['scene'].get('texture_exclude') or [])
ground = {}
for mf in (raw / 'meta').glob('*.jsonl'):
    for ln in mf.read_text(encoding='utf-8').splitlines():
        if ln.strip():
            m = json.loads(ln)
            ground[m['frame']] = m.get('ground')
by_scene = defaultdict(list)
dropped = set()
for img in sorted((raw / 'images').glob('*.png')):
    if ground.get(img.stem) in excl:
        dropped.add(img.stem.split('_')[0])
        continue
    by_scene[img.stem.split('_')[0]].append(img)
print(f'left out {len(dropped)} scenes with an excluded ground ({", ".join(sorted(excl))})')
scenes = sorted(by_scene)
random.Random(0).shuffle(scenes)
n_val = max(1, int(len(scenes) * a.val_frac))
split = {s: ('val' if i < n_val else 'train') for i, s in enumerate(scenes)}
stats = defaultdict(lambda: [0, 0, []])          # split -> [images, with_hammer, box heights px]
for sub in ('train', 'val'):
    (ds / 'images' / sub).mkdir(parents=True, exist_ok=True)
    (ds / 'labels' / sub).mkdir(parents=True, exist_ok=True)
for s in scenes:
    sub = split[s]
    for img in by_scene[s]:
        lab = raw / 'labels' / f'{img.stem}.txt'
        if not lab.exists():
            continue
        im = Image.open(img).convert('RGB')
        if a.jpeg:
            im.save(ds / 'images' / sub / f'{img.stem}.jpg', quality=a.jpeg)
        else:
            shutil.copy(img, ds / 'images' / sub / img.name)
        shutil.copy(lab, ds / 'labels' / sub / lab.name)
        lines = [ln.split() for ln in lab.read_text().splitlines() if ln.strip()]
        st = stats[sub]
        st[0] += 1
        st[1] += bool(lines)
        st[2] += [float(ln[4]) * im.height for ln in lines]
(ds / 'data.yaml').write_text(yaml.safe_dump({
    'path': str(ds), 'train': 'images/train', 'val': 'images/val',
    'names': {i: n for i, n in enumerate(cfg['classes'])}}, sort_keys=False))
for sub, (n, nh, hs) in stats.items():
    hs = sorted(hs)
    q = (lambda f: round(hs[int(f * (len(hs) - 1))], 1)) if hs else (lambda f: '-')
    print(f'{sub}: {n} images, {nh} with the hammer, box height px p10/p50/p90 {q(0.1)}/{q(0.5)}/{q(0.9)}')
print('dataset ->', ds)
