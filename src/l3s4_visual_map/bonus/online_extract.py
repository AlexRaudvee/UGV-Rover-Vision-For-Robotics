"""Extract the online RTAB-Map grids recorded during the bonus run.

Writes, into OUT:
  maze_online.pgm/.yaml          final grid (trinary, Nav2 map_server format)
  snap_<t>s.pgm/.yaml            grid as it was t seconds into the replay
  trajectory.csv                 optimized robot path (x,y,z) from the last /mapPath
  growth.csv                     t, occupied, free, unknown, robot x,y for every grid update
  snapshots.json                 robot pose at each snapshot
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid, Path as PathMsg

bag, out = Path(sys.argv[1]), Path(sys.argv[2])
snap_times = [float(t) for t in sys.argv[3].split(',')] if len(sys.argv) > 3 else [60, 120, 240, 360]
out.mkdir(parents=True, exist_ok=True)

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
grids, paths = [], []
while reader.has_next():
    topic, data, t = reader.read_next()
    if topic == '/map':
        grids.append(deserialize_message(data, OccupancyGrid))
    elif topic == '/mapPath':
        paths.append(deserialize_message(data, PathMsg))
print(f'{len(grids)} grid updates, {len(paths)} path updates')


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


t0 = stamp(paths[0]) if paths and stamp(paths[0]) < stamp(grids[0]) else stamp(grids[0])
# Use the first pose time of the bag's mapping as t=0 where possible.
first_pose = min((stamp(p.poses[0]) for p in paths if p.poses), default=t0)
t0 = min(t0, first_pose)


def save(grid, name):
    info = grid.info
    a = np.array(grid.data, dtype=np.int16).reshape(info.height, info.width)
    img = np.full(a.shape, 205, np.uint8)
    img[a == 0] = 254
    img[a >= 65] = 0
    img = img[::-1]  # PGM row 0 is the top of the map
    with open(out / f'{name}.pgm', 'wb') as f:
        f.write(f'P5\n{info.width} {info.height}\n255\n'.encode())
        f.write(img.tobytes())
    q = info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    (out / f'{name}.yaml').write_text(
        f'image: {name}.pgm\nmode: trinary\nresolution: {info.resolution}\n'
        f'origin: [{info.origin.position.x:.4f}, {info.origin.position.y:.4f}, {yaw:.6f}]\n'
        f'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return a


def counts(grid):
    a = np.array(grid.data, dtype=np.int16)
    return int((a >= 65).sum()), int((a == 0).sum()), int((a < 0).sum())


def pose_at(t):
    """Latest robot position known to the mapper at bag time t."""
    best = None
    for p in paths:
        if stamp(p) <= t + 1e-6 and p.poses:
            best = p
    if best is None:
        return None
    pos = best.poses[-1].pose.position
    return float(pos.x), float(pos.y)


with open(out / 'growth.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['t', 'occupied', 'free', 'unknown', 'robot_x', 'robot_y'])
    for g in grids:
        t = stamp(g)
        xy = pose_at(t) or (math.nan, math.nan)
        w.writerow([f'{t - t0:.2f}', *counts(g), f'{xy[0]:.4f}', f'{xy[1]:.4f}'])

save(grids[-1], 'maze_online')
occ, free, unk = counts(grids[-1])
print(f'final grid {grids[-1].info.width}x{grids[-1].info.height}: occupied {occ} free {free} unknown {unk}; '
      f'span {stamp(grids[-1]) - t0:.1f} s')

snaps = {}
for ts in snap_times:
    g = [x for x in grids if stamp(x) - t0 <= ts]
    if not g:
        continue
    g = g[-1]
    name = f'snap_{int(ts):03d}s'
    save(g, name)
    snaps[name] = dict(t=round(stamp(g) - t0, 2), robot=pose_at(stamp(g)), counts=counts(g),
                       size=[g.info.width, g.info.height])
snaps['maze_online'] = dict(t=round(stamp(grids[-1]) - t0, 2), robot=pose_at(stamp(grids[-1])),
                            counts=counts(grids[-1]), size=[grids[-1].info.width, grids[-1].info.height])
(out / 'snapshots.json').write_text(json.dumps(snaps, indent=1))

with open(out / 'trajectory.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['x', 'y', 'z'])
    for p in paths[-1].poses:
        w.writerow([f'{p.pose.position.x:.4f}', f'{p.pose.position.y:.4f}', f'{p.pose.position.z:.4f}'])
print(json.dumps(snaps, indent=1))
