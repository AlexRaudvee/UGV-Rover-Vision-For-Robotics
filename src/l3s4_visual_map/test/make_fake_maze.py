import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
rng = np.random.default_rng(1)

walls = [((0, 0), (4, 0)), ((4, 0), (4, 3)), ((4, 3), (0, 3)), ((0, 3), (0, 0)),
         ((1.3, 0), (1.3, 2.0)), ((2.7, 1.0), (2.7, 3.0))]
path = np.array([(0.6, 0.4), (0.6, 2.5), (2.0, 2.5), (2.0, 0.5), (3.4, 0.5), (3.4, 2.6)])


def wall_points(n_per_m=4000):
    pts = []
    for (x0, y0), (x1, y1) in walls:
        length = math.hypot(x1 - x0, y1 - y0)
        n = int(length * n_per_m)
        s = rng.random(n)
        p = np.column_stack([x0 + s * (x1 - x0), y0 + s * (y1 - y0), rng.random(n) * .4])
        p[:, :2] += rng.normal(0, .01, (n, 2))
        pts.append(p)
    return np.vstack(pts)


floor = np.column_stack([rng.random(60000) * 4, rng.random(60000) * 3, rng.normal(0, .004, 60000)])
near = np.min(np.hypot(floor[:, None, 0] - np.repeat(path[:, 0], 1)[None], floor[:, None, 1] - path[None, :, 1]), axis=1) < 3
clutter = np.column_stack([rng.random(20000) * 8 - 2, rng.random(20000) * 7 - 2, 1 + rng.random(20000)])
far = np.column_stack([rng.random(15000) * 2 + 7, rng.random(15000) * 6 - 1, rng.random(15000) * .4])
noise = np.column_stack([rng.random(3000) * 4, rng.random(3000) * 3, rng.random(3000) * .4])
cloud = np.vstack([wall_points(), floor[near], clutter, far, noise])

tilt = math.radians(3)
R = np.array([[1, 0, 0], [0, math.cos(tilt), -math.sin(tilt)], [0, math.sin(tilt), math.cos(tilt)]])
lift = np.array([0, 0, -.25])
cloud = cloud @ R.T + lift

table = np.zeros(len(cloud), [('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('red', 'u1'), ('green', 'u1'),
                              ('blue', 'u1'), ('alpha', 'u1'), ('normal_x', '<f4'), ('normal_y', '<f4'),
                              ('normal_z', '<f4'), ('curvature', '<f4')])
table['x'], table['y'], table['z'] = cloud.T
table['red'] = 200
header = ('ply\nformat binary_little_endian 1.0\ncomment PCL generated\nelement vertex %d\n'
          'property float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\n'
          'property uchar blue\nproperty uchar alpha\nproperty float normal_x\nproperty float normal_y\n'
          'property float normal_z\nproperty float curvature\nelement camera 1\nproperty float view_px\nend_header\n') % len(cloud)
(out / 'maze_rgbd_cloud.ply').write_bytes(header.encode() + table.tobytes() + np.zeros(1, '<f4').tobytes())

dense = []
for a, b in zip(path, path[1:]):
    for s in np.linspace(0, 1, 15, endpoint=False):
        dense.append(a + s * (b - a))
dense.append(path[-1])
cams = np.column_stack([np.array(dense), np.full(len(dense), .2)]) @ R.T + lift
with open(out / 'maze_rgbd_camera_poses.txt', 'w') as f:
    f.write('#timestamp x y z qx qy qz qw id\n')
    for i, (x, y, z) in enumerate(cams):
        f.write(f'{100 + i:.3f} {x} {y} {z} 0 0 0 1 {i + 1}\n')

yaw, shift = math.radians(4), np.array([.3, -.2])
res = .05
origin = np.array([-1.5, -1.5])
h, w = 140, 150
img = np.full((h, w), 205, np.uint8)
rows, cols = np.mgrid[0:h, 0:w]
cx = origin[0] + (cols + .5) * res
cy = origin[1] + (h - rows - .5) * res
back = (np.stack([cx, cy], -1) - shift) @ np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
inside = (back[..., 0] > 0) & (back[..., 0] < 4) & (back[..., 1] > 0) & (back[..., 1] < 3)
img[inside] = 254
for (x0, y0), (x1, y1) in walls:
    a, b = np.array([x0, y0]), np.array([x1, y1])
    d = b - a
    s = np.clip(((back - a) @ d) / (d @ d), 0, 1)
    dist = np.linalg.norm(back - (a + s[..., None] * d), axis=-1)
    img[dist < .04] = 0
Image.fromarray(img).save(out / 'maze_1x.pgm')
(out / 'maze_1x.yaml').write_text(yaml.safe_dump(dict(image='maze_1x.pgm', mode='trinary', resolution=res,
    origin=[float(origin[0]), float(origin[1]), 0.0], negate=0, occupied_thresh=.65, free_thresh=.25)))
print('fake data in', out, len(cloud), 'points')
