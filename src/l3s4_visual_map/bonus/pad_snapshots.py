"""Pad each snapshot grid with unknown cells so it covers the final map's extent
(a live system would give Nav2 a fixed-size map and fill it as the camera explores)."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

d = Path(sys.argv[1]).expanduser()


def read(name):
    meta = yaml.safe_load(open(d / f'{name}.yaml'))
    with open(d / meta['image'], 'rb') as f:
        hdr = []
        while len(hdr) < 4:
            line = f.readline()
            if not line.startswith(b'#'):
                hdr += line.split()
        w, h = int(hdr[1]), int(hdr[2])
        img = np.frombuffer(f.read(w * h), np.uint8).reshape(h, w)
    return meta, img


fmeta, fimg = read('maze_online')
res = fmeta['resolution']
fx0, fy0 = fmeta['origin'][:2]
fx1, fy1 = fx0 + fimg.shape[1] * res, fy0 + fimg.shape[0] * res
margin = 0.5
for name in json.load(open(d / 'snapshots.json')):
    if name == 'maze_online':
        continue
    meta, img = read(name)
    x0, y0 = meta['origin'][:2]
    h, w = img.shape
    left = max(0, math.ceil((x0 - (fx0 - margin)) / res))
    bottom = max(0, math.ceil((y0 - (fy0 - margin)) / res))
    right = max(0, math.ceil(((fx1 + margin) - (x0 + w * res)) / res))
    top = max(0, math.ceil(((fy1 + margin) - (y0 + h * res)) / res))
    out = np.full((h + top + bottom, w + left + right), 205, np.uint8)
    out[top:top + h, left:left + w] = img          # PGM row 0 = top
    new = f'{name}_padded'
    with open(d / f'{new}.pgm', 'wb') as f:
        f.write(f'P5\n{out.shape[1]} {out.shape[0]}\n255\n'.encode())
        f.write(out.tobytes())
    (d / f'{new}.yaml').write_text(
        f'image: {new}.pgm\nmode: trinary\nresolution: {res}\n'
        f'origin: [{x0 - left * res:.4f}, {y0 - bottom * res:.4f}, 0.0]\n'
        f'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    print(new, out.shape)
