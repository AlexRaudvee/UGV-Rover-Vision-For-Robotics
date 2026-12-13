#!/usr/bin/env python3
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
import yaml


FREE, UNKNOWN, OCCUPIED = 254, 205, 0
PLY_TYPES = {
    'char': 'i1', 'uchar': 'u1', 'short': 'i2', 'ushort': 'u2', 'int': 'i4', 'uint': 'u4',
    'float': 'f4', 'double': 'f8', 'int8': 'i1', 'uint8': 'u1', 'int16': 'i2', 'uint16': 'u2',
    'int32': 'i4', 'uint32': 'u4', 'float32': 'f4', 'float64': 'f8',
}


def read_ply(path):
    with open(path, 'rb') as stream:
        header = []
        while not header or header[-1] != 'end_header':
            line = stream.readline()
            if not line:
                raise ValueError(f'{path} is not a PLY file')
            header.append(line.decode('ascii').strip())
        body = stream.read()
    fmt, count, fields, in_vertex = None, 0, [], False
    for words in (line.split() for line in header):
        if not words:
            continue
        if words[0] == 'format':
            fmt = words[1]
        elif words[0] == 'element':
            in_vertex = words[1] == 'vertex'
            if in_vertex:
                count = int(words[2])
        elif words[0] == 'property' and in_vertex:
            fields.append((words[-1], PLY_TYPES[words[1]]))
    if fmt == 'ascii':
        table = np.loadtxt(body.decode('ascii').splitlines()[:count], ndmin=2)
        columns = {name: table[:, i] for i, (name, _) in enumerate(fields)}
    else:
        order = '<' if fmt == 'binary_little_endian' else '>'
        dtype = np.dtype([(name, order + kind) for name, kind in fields])
        table = np.frombuffer(body, dtype, count)
        columns = {name: table[name] for name, _ in fields}
    points = np.column_stack([columns['x'], columns['y'], columns['z']]).astype(float)
    if 'red' in columns:
        colors = np.column_stack([columns['red'], columns['green'], columns['blue']]).astype(float) / 255
    else:
        colors = np.full((len(points), 3), .5)
    good = np.isfinite(points).all(axis=1)
    return points[good], colors[good]


def write_ply(path, points, colors):
    table = np.zeros(len(points), [('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                   ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    table['x'], table['y'], table['z'] = points.T
    table['red'], table['green'], table['blue'] = (np.clip(colors, 0, 1) * 255).round().T
    header = (f'ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\n'
              'property float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with open(path, 'wb') as stream:
        stream.write(header.encode('ascii'))
        stream.write(table.tobytes())


def read_poses(path):
    rows = [line.split() for line in open(path) if line.strip() and not line.lstrip().startswith('#')]
    table = np.array(rows, float)
    if table.shape[1] == 12:
        return table[:, [3, 7, 11]]
    return table[:, 1:4]


def fit_floor(points, rng, tries=400, band=.02, max_tilt_deg=20.):
    low = points[points[:, 2] <= np.percentile(points[:, 2], 40)]
    sample = low[rng.choice(len(low), min(len(low), 50000), replace=False)]
    best_normal, best_point, best_count = None, None, 0
    for _ in range(tries):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-9:
            continue
        normal = normal / length
        if normal[2] < 0:
            normal = -normal
        if normal[2] < np.cos(np.radians(max_tilt_deg)):
            continue
        count = np.count_nonzero(np.abs((sample - a) @ normal) < band)
        if count > best_count:
            best_normal, best_point, best_count = normal, a, count
    if best_normal is None:
        raise ValueError('No floor plane found. The cloud must have z pointing up.')
    inliers = sample[np.abs((sample - best_point) @ best_normal) < band]
    centre = inliers.mean(axis=0)
    normal = np.linalg.svd(inliers - centre, full_matrices=False)[2][2]
    if normal[2] < 0:
        normal = -normal
    return normal, centre, len(inliers) / len(sample)


def rotation_to_up(normal):
    axis = np.cross(normal, [0., 0., 1.])
    sine, cosine = np.linalg.norm(axis), normal[2]
    if sine < 1e-9:
        return np.eye(3)
    k = axis / sine
    cross = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + sine * cross + (1 - cosine) * cross @ cross


def crowded(points, size, minimum):
    keys = np.floor(points / size).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    return counts[inverse.ravel()] >= minimum


def grow(mask, cells):
    height, width = mask.shape
    padded = np.pad(mask, cells)
    out = np.zeros_like(mask)
    for dr in range(-cells, cells + 1):
        for dc in range(-cells, cells + 1):
            if dr * dr + dc * dc <= cells * cells:
                out |= padded[cells + dr:cells + dr + height, cells + dc:cells + dc + width]
    return out


def shrink(mask, cells):
    return ~grow(~mask, cells)


def close(mask, cells):
    return shrink(grow(mask, cells), cells)


def densify(path, step):
    if len(path) < 2:
        return path
    pieces = []
    for a, b in zip(path, path[1:]):
        count = max(int(np.ceil(np.linalg.norm(b - a) / step)), 1)
        pieces.append(a + np.linspace(0, 1, count, endpoint=False)[:, None] * (b - a))
    pieces.append(path[-1:])
    return np.vstack(pieces)


class Grid:
    def __init__(self, xy, resolution, margin_cells=4):
        self.resolution = resolution
        self.low = xy.min(axis=0) - margin_cells * resolution
        self.cols, self.rows = (np.ceil((xy.max(axis=0) - self.low) / resolution).astype(int)
                                + margin_cells)

    def cells(self, xy):
        index = np.floor((xy - self.low) / self.resolution).astype(int)
        inside = ((index[:, 0] >= 0) & (index[:, 0] < self.cols)
                  & (index[:, 1] >= 0) & (index[:, 1] < self.rows))
        return index[inside]

    def count(self, xy):
        hits = np.zeros((self.rows, self.cols), int)
        index = self.cells(xy)
        np.add.at(hits, (index[:, 1], index[:, 0]), 1)
        return hits

    def extent(self):
        return [self.low[0], self.low[0] + self.cols * self.resolution,
                self.low[1], self.low[1] + self.rows * self.resolution]


def save_map(out, name, image, grid):
    Image.fromarray(image.astype(np.uint8)).save(out / f'{name}.pgm')
    metadata = dict(image=f'{name}.pgm', mode='trinary', resolution=float(grid.resolution),
                    origin=[float(grid.low[0]), float(grid.low[1]), 0.0], negate=0,
                    occupied_thresh=0.65, free_thresh=0.196)
    (out / f'{name}.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))


def plot_filtering(path, before, after, cameras, rng, max_height):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), gridspec_kw=dict(height_ratios=[3, 1.3]))
    low, high = -.1, max(max_height + .3, np.percentile(before[:, 2], 99))
    for column, (points, title) in enumerate([(before, f'Before: {len(before):,} points'),
                                              (after, f'After: {len(after):,} points')]):
        show = points[rng.choice(len(points), min(len(points), 150000), replace=False)]
        top = axes[0, column].scatter(show[:, 0], show[:, 1], c=show[:, 2], s=.3, cmap='viridis',
                                      vmin=low, vmax=high, rasterized=True)
        side = axes[1, column]
        side.scatter(show[:, 0], show[:, 2], c=show[:, 2], s=.3, cmap='viridis', vmin=low, vmax=high,
                     rasterized=True)
        side.axhline(0, color='k', lw=.6)
        side.axhline(max_height, color='r', lw=.6, ls='--')
        if len(cameras):
            axes[0, column].plot(cameras[:, 0], cameras[:, 1], 'r-', lw=.8, label='camera path')
            axes[0, column].legend(loc='upper right', markerscale=4)
        axes[0, column].set_title(title)
        axes[0, column].set_aspect('equal')
        axes[0, column].set_xlabel('x [m]')
        axes[0, column].set_ylabel('y [m]')
        side.set_xlabel('x [m]')
        side.set_ylabel('height [m]')
        side.set_ylim(low, high)
    axes[0, 1].set_xlim(axes[0, 0].get_xlim())
    axes[0, 1].set_ylim(axes[0, 0].get_ylim())
    axes[1, 1].set_xlim(axes[1, 0].get_xlim())
    fig.colorbar(top, ax=axes[0, :].tolist(), label='height above floor [m]', shrink=.8)
    fig.savefig(path, dpi=200, bbox_inches='tight')
    plt.close(fig)


def plot_map(path, image, grid, cameras):
    fig, ax = plt.subplots(figsize=(10, 10 * grid.rows / max(grid.cols, 1) + 1))
    ax.imshow(image, cmap='gray', vmin=0, vmax=255, extent=grid.extent(), interpolation='nearest')
    handles = [Patch(color='black', label='occupied'), Patch(facecolor='white', edgecolor='k', label='free'),
               Patch(color=(205 / 255,) * 3, label='unknown')]
    if len(cameras):
        handles += ax.plot(cameras[:, 0], cameras[:, 1], 'r-', lw=.8, label='camera path')
    ax.legend(handles=handles, loc='upper right')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(f'Visual occupancy map ({grid.cols} x {grid.rows} cells, {grid.resolution:.2f} m/cell)')
    fig.savefig(path, dpi=200, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description='Session 4: point cloud to a 2D occupancy map for Nav2')
    parser.add_argument('cloud', type=Path, help='RTAB-Map cloud, e.g. maze_rgbd_cloud.ply')
    parser.add_argument('output', type=Path, help='new or empty output directory')
    parser.add_argument('--poses', type=Path, help='camera poses, e.g. maze_rgbd_camera_poses.txt')
    parser.add_argument('--name', default='maze_visual')
    parser.add_argument('--resolution', type=float, default=.05, help='map cell size [m]')
    parser.add_argument('--max-range', type=float, default=1.5,
                        help='drop points farther than this from the camera path [m]')
    parser.add_argument('--max-height', type=float, default=.5, help='drop points above this height [m]')
    parser.add_argument('--below', type=float, default=.05, help='drop points this far below the floor [m]')
    parser.add_argument('--floor-height', type=float, default=.05,
                        help='points below this height are floor, above are obstacles [m]')
    parser.add_argument('--voxel', type=float, default=.05, help='voxel size for the isolated-point test [m]')
    parser.add_argument('--min-neighbours', type=int, default=5, help='points a voxel needs to be kept')
    parser.add_argument('--min-hits', type=int, default=3, help='obstacle points a cell needs to be occupied')
    parser.add_argument('--robot-radius', type=float, default=.12,
                        help='cells this close to the camera path are free [m]')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()

    rng = np.random.default_rng(args.seed)
    args.output.mkdir(parents=True, exist_ok=True)
    points, colors = read_ply(args.cloud)
    cameras = read_poses(args.poses) if args.poses else np.empty((0, 3))
    print(f'Loaded {len(points):,} points and {len(cameras)} camera poses')

    normal, centre, floor_share = fit_floor(points, rng)
    rotation = rotation_to_up(normal)
    floor_z = (rotation @ centre)[2]
    points = points @ rotation.T - [0, 0, floor_z]
    cameras = cameras @ rotation.T - [0, 0, floor_z]
    tilt = float(np.degrees(np.arccos(np.clip(normal[2], -1, 1))))
    print(f'Floor found: tilt {tilt:.2f} deg, {100 * floor_share:.0f}% of the low points on it')

    steps = []
    keep = np.ones(len(points), bool)
    if len(cameras):
        tree = cKDTree(densify(cameras[:, :2], .05))
        distance = tree.query(points[:, :2], distance_upper_bound=args.max_range)[0]
        steps.append((f'farther than {args.max_range} m from the camera path', keep & (distance > args.max_range)))
        keep &= distance <= args.max_range
    height = points[:, 2]
    outside = (height < -args.below) | (height > args.max_height)
    steps.append((f'outside {-args.below} to {args.max_height} m height', keep & outside))
    keep &= ~outside
    alone = np.zeros(len(points), bool)
    alone[keep] = ~crowded(points[keep], args.voxel, args.min_neighbours)
    steps.append((f'fewer than {args.min_neighbours} points in their {args.voxel} m voxel', alone))
    keep &= ~alone

    removed = {label: int(mask.sum()) for label, mask in steps}
    for label, count in removed.items():
        print(f'Removed {count:,} points {label}')
    kept, kept_colors = points[keep], colors[keep]
    floor = kept[kept[:, 2] < args.floor_height]
    obstacles = kept[kept[:, 2] >= args.floor_height]
    print(f'Kept {len(kept):,} points: {len(floor):,} floor, {len(obstacles):,} obstacle')

    grid = Grid(np.vstack([kept[:, :2], cameras[:, :2]]), args.resolution)
    occupied = close(grid.count(obstacles[:, :2]) >= args.min_hits, 1)
    driven = np.zeros_like(occupied)
    if len(cameras):
        driven = grid.count(densify(cameras[:, :2], args.resolution / 2)) > 0
        driven = grow(driven, int(round(args.robot_radius / args.resolution)))
    free = close((grid.count(floor[:, :2]) > 0) | driven, 1) & ~occupied
    grid_image = np.full(occupied.shape, UNKNOWN)
    grid_image[free] = FREE
    grid_image[occupied] = OCCUPIED
    image = np.flipud(grid_image)

    save_map(args.output, args.name, image, grid)
    write_ply(args.output / 'filtered_cloud.ply', kept, kept_colors)
    np.savetxt(args.output / 'trajectory.csv', cameras, delimiter=',', header='x,y,z', comments='', fmt='%.4f')
    plot_filtering(args.output / 'filtering.png', points, kept, cameras, rng, args.max_height)
    plot_map(args.output / 'visual_map.png', image, grid, cameras)
    stats = dict(
        input_points=len(points), camera_poses=len(cameras), floor_tilt_deg=round(tilt, 3),
        floor_inlier_share=round(floor_share, 3), removed=removed, removed_total=int((~keep).sum()),
        kept_points=len(kept), floor_points=len(floor), obstacle_points=len(obstacles),
        grid_cells=[int(grid.cols), int(grid.rows)], resolution=args.resolution,
        occupied_cells=int(occupied.sum()), free_cells=int(free.sum()),
        unknown_cells=int(occupied.size - occupied.sum() - free.sum()),
        settings={key: str(value) for key, value in vars(args).items()},
    )
    (args.output / 'visual_map_stats.json').write_text(json.dumps(stats, indent=2))
    print(f'Map: {grid.cols} x {grid.rows} cells, {stats["occupied_cells"]} occupied, '
          f'{stats["free_cells"]} free, {stats["unknown_cells"]} unknown')
    print(f'Wrote {args.output}/{args.name}.yaml, filtering.png, visual_map.png, visual_map_stats.json')


if __name__ == '__main__':
    main()
