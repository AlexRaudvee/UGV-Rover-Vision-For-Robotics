#!/usr/bin/env python3
"""Bonus, step 3: write the Nav2 planning requests (jobs.json).

All requests use the start and goal stored in compare_maps.py's comparison.json
(LiDAR map frame). Requests on the online maps are expressed in the online map's
own frame, through the inverse of the visual->LiDAR transform found by compare_maps.py.

Requests:
  lidar_fixed, offline_fixed (optional), online_fixed, online_fixed_unknown:
      Session 4 start -> goal on the LiDAR map, the Session 4 map and the final online map
  snap_<t>s_{GridBased,AllowUnknown,lidar}:
      robot position at time t -> goal, on the padded map built so far and on the LiDAR map
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--maps', type=Path, required=True, help='online_extract.py output (with *_padded.yaml)')
parser.add_argument('--comparison', type=Path, required=True, help='comparison.json of the final online map')
parser.add_argument('--lidar', type=Path, required=True, help='LiDAR map YAML')
parser.add_argument('--offline', type=Path, help='Session 4 visual map aligned to the LiDAR map (optional)')
parser.add_argument('--output', type=Path, required=True, help='jobs.json to write')
args = parser.parse_args()

cmp = json.load(open(args.comparison))
snaps = json.load(open(args.maps / 'snapshots.json'))
T = cmp['visual_to_lidar']
yaw, tx, ty = math.radians(T['yaw_deg']), T['x_m'], T['y_m']
R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])


def to_online(xy):
    return ((np.asarray(xy) - [tx, ty]) @ R).round(4).tolist()


def to_lidar(xy):
    return (np.asarray(xy) @ R.T + [tx, ty]).round(4).tolist()


start, goal = cmp['start'], cmp['goal']
lidar = str(args.lidar.resolve())
final = str((args.maps / 'maze_online.yaml').resolve())
jobs = [dict(name='lidar_fixed', yaml=lidar, start=start, goal=goal, planner='GridBased', repeat=11, frame='lidar')]
if args.offline:
    jobs.append(dict(name='offline_fixed', yaml=str(args.offline.resolve()), start=start, goal=goal,
                     planner='GridBased', repeat=11, frame='lidar'))
jobs += [dict(name='online_fixed', yaml=final, start=to_online(start), goal=to_online(goal),
              planner='GridBased', repeat=11, frame='online'),
         dict(name='online_fixed_unknown', yaml=final, start=to_online(start), goal=to_online(goal),
              planner='AllowUnknown', repeat=1, frame='online')]
for name, s in snaps.items():
    if name == 'maze_online' or not s['robot']:
        continue
    padded = str((args.maps / f'{name}_padded.yaml').resolve())
    for planner in ('GridBased', 'AllowUnknown'):
        jobs.append(dict(name=f'{name}_{planner}', yaml=padded, start=s['robot'], goal=to_online(goal),
                         planner=planner, repeat=1, frame='online'))
    jobs.append(dict(name=f'{name}_lidar', yaml=lidar, start=to_lidar(s['robot']), goal=goal,
                     planner='GridBased', repeat=1, frame='lidar'))
args.output.parent.mkdir(parents=True, exist_ok=True)
json.dump(jobs, open(args.output, 'w'), indent=1)
print(f'{len(jobs)} planning requests -> {args.output}')
