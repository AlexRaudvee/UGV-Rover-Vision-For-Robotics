#!/usr/bin/env python3
"""Bonus, step 5: score the Nav2 paths against the LiDAR map and draw the figures.

For every path: length, minimum clearance from LiDAR wall cells, and the length along
which the clearance is below the robot radius (the footprint would overlap a real wall).
Figures: bonus_online_growth.png (map snapshots with replanned paths),
bonus_nav2_paths.png (final map, paths on three maps), bonus_growth_curve.png.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--maps', type=Path, required=True, help='online_extract.py output')
parser.add_argument('--comparison', type=Path, required=True, help='comparison.json of the final online map')
parser.add_argument('--lidar', type=Path, required=True, help='LiDAR map YAML')
parser.add_argument('--results', type=Path, required=True, help='nav2_plan.py results')
parser.add_argument('--figures', type=Path, required=True, help='output folder for figures')
parser.add_argument('--output', type=Path, required=True, help='path_eval.json to write')
parser.add_argument('--panels', default='snap_060s,snap_120s,snap_240s,snap_360s',
                    help='snapshots shown in the growth figure')
args = parser.parse_args()
args.figures.mkdir(parents=True, exist_ok=True)
figdir = args.figures
panels = args.panels.split(',')
RADIUS = 0.170
res = json.load(open(args.results))
cmp = json.load(open(args.comparison))
snaps = json.load(open(args.maps / 'snapshots.json'))
T = cmp['visual_to_lidar']
yaw, tx, ty = math.radians(T['yaw_deg']), T['x_m'], T['y_m']
R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
to_lidar = lambda xy: np.asarray(xy) @ R.T + [tx, ty]
to_online = lambda xy: (np.asarray(xy) - [tx, ty]) @ R


def load(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    img_path = Path(yaml_path).parent / meta['image']
    with open(img_path, 'rb') as f:
        hdr = []
        while len(hdr) < 4:
            line = f.readline()
            if not line.startswith(b'#'):
                hdr += line.split()
        w, h = int(hdr[1]), int(hdr[2])
        img = np.frombuffer(f.read(w * h), np.uint8).reshape(h, w)
    return dict(img=img, res=meta['resolution'], origin=meta['origin'][:2], w=w, h=h)


def extent(m):
    ox, oy = m['origin']
    return [ox, ox + m['w'] * m['res'], oy, oy + m['h'] * m['res']]


def occupied_xy(m):
    r, c = np.nonzero(m['img'] < 50)
    x = m['origin'][0] + (c + .5) * m['res']
    y = m['origin'][1] + (m['h'] - 1 - r + .5) * m['res']
    return np.column_stack([x, y])


lidar = load(args.lidar)
occ = lidar['img'] < 50
dist = distance_transform_edt(~occ) * lidar['res']   # metres from each cell centre to nearest wall cell centre


def clearance(xy_l):
    """Distance from points (LiDAR frame) to the nearest LiDAR wall cell."""
    c = np.floor((xy_l[:, 0] - lidar['origin'][0]) / lidar['res']).astype(int)
    r = lidar['h'] - 1 - np.floor((xy_l[:, 1] - lidar['origin'][1]) / lidar['res']).astype(int)
    inside = (r >= 0) & (r < lidar['h']) & (c >= 0) & (c < lidar['w'])
    out = np.full(len(xy_l), np.nan)
    out[inside] = dist[r[inside], c[inside]]
    return out


def densify(xy, step=.01):
    pts = [xy[0]]
    for a, b in zip(xy[:-1], xy[1:]):
        n = max(1, int(math.dist(a, b) / step))
        pts += [a + (b - a) * k / n for k in range(1, n + 1)]
    return np.array(pts)


rows = []
for name, r in res.items():
    row = dict(name=name, found=r['found'], length_m=r.get('length_m'), planning_ms=r.get('planning_ms'))
    if r['found']:
        xy = np.array(r['xy'])
        xy_l = xy if r['frame'] == 'lidar' else to_lidar(xy)
        d = densify(xy_l)
        cl = clearance(d)
        seg = np.r_[0, np.linalg.norm(np.diff(d, axis=0), axis=1)]
        row.update(min_clear_m=round(float(np.nanmin(cl)), 3),
                   in_wall_m=round(float(seg[cl < .025].sum()), 2),
                   footprint_hits_m=round(float(seg[cl < RADIUS].sum()), 2))
    else:
        row['reason'] = r.get('reason')
    rows.append(row)
    print({k: v for k, v in row.items()})
json.dump(rows, open(args.output, 'w'), indent=1)

# ---------- figures (online map frame) ----------
walls_o = to_online(occupied_xy(lidar))
goal_o = to_online(cmp['goal'])
traj = np.loadtxt(args.maps / 'trajectory.csv', delimiter=',', skiprows=1)


def draw(ax, m, title):
    ax.set_facecolor((205 / 255,) * 3)   # outside the grid = not yet mapped = unknown
    ax.imshow(m['img'], cmap='gray', vmin=0, vmax=255, extent=extent(m), origin='upper',
              interpolation='nearest')
    ax.scatter(walls_o[:, 0], walls_o[:, 1], s=.6, c='tab:orange', alpha=.5, lw=0)
    ax.set_title(title, fontsize=9)
    ax.set_aspect('equal')
    ax.tick_params(labelsize=7)


names = [n for n in panels if n in snaps]
fig, axes = plt.subplots(1, len(names), figsize=(3.2 * len(names), 3.6))
final = load(args.maps / 'maze_online.yaml')
lim = extent(final)
for ax, n in zip(np.atleast_1d(axes), names):
    s = snaps[n]
    draw(ax, load(args.maps / f'{n}.yaml'), f't = {s["t"]:.0f} s')
    ax.plot(traj[:, 0], traj[:, 1], color='tab:blue', lw=.4, alpha=.25)
    p = res.get(f'{n}_AllowUnknown')
    if p and p['found']:
        xy = np.array(p['xy'])
        ax.plot(xy[:, 0], xy[:, 1], color='tab:green', lw=1.4)
    q = res.get(f'{n}_GridBased')
    if q and q['found']:
        xy = np.array(q['xy'])
        ax.plot(xy[:, 0], xy[:, 1], color='tab:purple', lw=1.2, ls='--')
    ax.plot(*s['robot'], 'o', color='tab:red', ms=5)
    ax.plot(*goal_o, '*', color='gold', ms=11, mec='k', mew=.6)
    ax.set_xlim(lim[0], lim[1]); ax.set_ylim(lim[2], lim[3])
from matplotlib.lines import Line2D
handles = [Line2D([], [], color='tab:orange', marker='.', ls='', label='LiDAR walls (reference)'),
           Line2D([], [], color='tab:red', marker='o', ls='', label='robot at time t'),
           Line2D([], [], color='gold', marker='*', mec='k', ls='', ms=10, label='goal'),
           Line2D([], [], color='tab:green', lw=1.4, label='NavFn, unknown allowed'),
           Line2D([], [], color='tab:purple', lw=1.2, ls='--', label='NavFn, known free only')]
fig.legend(handles=handles, loc='lower center', ncol=5, fontsize=8, frameon=False)
fig.tight_layout(rect=[0, .07, 1, 1])
fig.savefig(figdir / 'bonus_online_growth.png', dpi=200)

fig, ax = plt.subplots(figsize=(5.2, 5.2))
draw(ax, final, 'Final online visual map with Nav2 (NavFn) paths')
for key, color, label in [('lidar_fixed', 'tab:blue', 'on LiDAR map'),
                          ('offline_fixed', 'tab:purple', 'on Session 4 visual map'),
                          ('online_fixed', 'tab:red', 'on online visual map'),
                          ('online_fixed_unknown', 'tab:green', 'on online visual map, unknown allowed')]:
    p = res.get(key)
    if p and p['found']:
        xy = np.array(p['xy'])
        xy = to_online(xy) if p['frame'] == 'lidar' else xy
        ax.plot(xy[:, 0], xy[:, 1], color=color, lw=1.5, label=f'{label}: {p["length_m"]:.1f} m')
start_o = to_online(cmp['start'])
ax.plot(*start_o, 'o', color='tab:red', ms=6, label='start')
ax.plot(*goal_o, '*', color='gold', ms=13, mec='k', mew=.6, label='goal')
ax.scatter([], [], s=6, c='tab:orange', label='LiDAR walls (reference)')
ax.legend(fontsize=7, loc='lower left')
ax.set_xlim(lim[0], lim[1]); ax.set_ylim(lim[2], lim[3])
fig.tight_layout()
fig.savefig(figdir / 'bonus_nav2_paths.png', dpi=200)

with open(args.maps / 'growth.csv') as f:
    g = list(csv.DictReader(f))
t = np.array([float(x['t']) for x in g])
known = np.array([int(x['occupied']) + int(x['free']) for x in g]) * final['res'] ** 2
fig, ax = plt.subplots(figsize=(4, 2.4))
ax.plot(t, known, color='tab:blue')
ax.set_xlabel('time since start of replay [s]', fontsize=8)
ax.set_ylabel('mapped area [m$^2$]', fontsize=8)
ax.tick_params(labelsize=7)
fig.tight_layout()
fig.savefig(figdir / 'bonus_growth_curve.png', dpi=200)
print('known area at end', round(float(known[-1]), 2), 'm2; updates', len(g))
