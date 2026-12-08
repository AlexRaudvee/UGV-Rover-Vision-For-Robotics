#!/usr/bin/env python3
import argparse
import json
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'l3s1_mapping'))
from l3s1_mapping.maze_route import blocked_cells, load_map, map_cell, search_grid


UNKNOWN = 205


def load(path):
    pixels, free, resolution, origin = load_map(path)
    metadata = yaml.safe_load(path.read_text())
    shade = pixels / 255.
    occupancy = shade if metadata.get('negate', 0) else 1 - shade
    return dict(path=path, pixels=pixels, free=free, occupied=occupancy > metadata['occupied_thresh'],
                resolution=resolution, origin=origin)


def cell_centres(grid, rows, cols):
    resolution, (ox, oy, yaw) = grid['resolution'], grid['origin']
    u = (cols + .5) * resolution
    v = (grid['pixels'].shape[0] - rows - .5) * resolution
    return np.column_stack([ox + u * math.cos(yaw) - v * math.sin(yaw),
                            oy + u * math.sin(yaw) + v * math.cos(yaw)])


def world_to_cells(grid, xy):
    resolution, (ox, oy, yaw) = grid['resolution'], grid['origin']
    dx, dy = xy[:, 0] - ox, xy[:, 1] - oy
    cols = np.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / resolution).astype(int)
    rows = grid['pixels'].shape[0] - 1 - np.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / resolution).astype(int)
    inside = (rows >= 0) & (rows < grid['pixels'].shape[0]) & (cols >= 0) & (cols < grid['pixels'].shape[1])
    return rows, cols, inside


def occupied_points(grid):
    return cell_centres(grid, *np.nonzero(grid['occupied']))


def rotation(yaw):
    return np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])


def apply(transform, xy):
    yaw, tx, ty = transform
    return xy @ rotation(yaw).T + [tx, ty]


def invert(transform, xy):
    yaw, tx, ty = transform
    return (xy - [tx, ty]) @ rotation(yaw)


def best_fit(source, target):
    source_centre, target_centre = source.mean(axis=0), target.mean(axis=0)
    u, _, vt = np.linalg.svd((source - source_centre).T @ (target - target_centre))
    turn = vt.T @ u.T
    if np.linalg.det(turn) < 0:
        vt[-1] *= -1
        turn = vt.T @ u.T
    shift = target_centre - turn @ source_centre
    return math.atan2(turn[1, 0], turn[0, 0]), shift[0], shift[1]


def chamfer(distance, grid, xy, cap=.5):
    rows, cols, inside = world_to_cells(grid, xy)
    values = np.full(len(xy), cap)
    values[inside] = distance[rows[inside], cols[inside]]
    return np.minimum(values, cap).mean()


def align(lidar, visual_xy, guess, rng, search_m, search_deg):
    distance = distance_transform_edt(~lidar['occupied']) * lidar['resolution']
    sample = visual_xy[rng.choice(len(visual_xy), min(len(visual_xy), 3000), replace=False)]
    start = apply(guess, sample)
    centre = start.mean(axis=0)
    best_score, best = math.inf, start
    shifts = np.arange(-search_m, search_m + 1e-9, .05)
    for turn in np.radians(np.arange(-search_deg, search_deg + 1e-9, 1.)):
        turned = (start - centre) @ rotation(turn).T + centre
        for dx in shifts:
            for dy in shifts:
                score = chamfer(distance, lidar, turned + [dx, dy])
                if score < best_score:
                    best_score, best = score, turned + [dx, dy]
    transform = best_fit(sample, best)
    tree = cKDTree(occupied_points(lidar))
    for _ in range(40):
        gap, index = tree.query(apply(transform, visual_xy))
        close = gap < .2
        if close.sum() < 10:
            break
        transform = best_fit(visual_xy[close], tree.data[index[close]])
    return transform


def agreement(lidar, visual, transform, tolerance):
    lidar_xy = occupied_points(lidar)
    visual_xy = apply(transform, occupied_points(visual))
    to_lidar = cKDTree(lidar_xy).query(visual_xy)[0]
    seen = apply(transform, cell_centres(visual, *np.nonzero(visual['pixels'] != UNKNOWN)))
    in_view = cKDTree(seen).query(lidar_xy)[0] <= visual['resolution'] * 1.5
    to_visual = cKDTree(visual_xy).query(lidar_xy[in_view])[0]
    return dict(
        tolerance_m=tolerance,
        visual_walls_near_lidar_walls=round(float(np.mean(to_lidar <= tolerance)), 3),
        lidar_walls_found_in_visual_map=round(float(np.mean(to_visual <= tolerance)), 3) if len(to_visual) else None,
        median_wall_distance_m=round(float(np.median(to_lidar)), 3),
        p90_wall_distance_m=round(float(np.percentile(to_lidar, 90)), 3),
        lidar_wall_cells_in_camera_view=int(in_view.sum()),
        lidar_wall_cells=len(lidar_xy), visual_wall_cells=len(visual_xy),
    )


def resample(lidar, visual, transform):
    height, width = lidar['pixels'].shape
    rows, cols = np.mgrid[0:height, 0:width]
    xy = invert(transform, cell_centres(lidar, rows.ravel(), cols.ravel()))
    v_rows, v_cols, inside = world_to_cells(visual, xy)
    values = np.full(len(xy), UNKNOWN)
    values[inside] = visual['pixels'][v_rows[inside], v_cols[inside]]
    return values.reshape(height, width).astype(np.uint8)


def save_map(out, name, image, like):
    Image.fromarray(image).save(out / f'{name}.pgm')
    metadata = dict(image=f'{name}.pgm', mode='trinary', resolution=float(like['resolution']),
                    origin=[float(value) for value in like['origin']], negate=0,
                    occupied_thresh=0.65, free_thresh=0.196)
    (out / f'{name}.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
    return out / f'{name}.yaml'


def nearest_open(blocked, cell, resolution, limit):
    if not blocked[cell]:
        return cell
    open_cells = np.argwhere(~blocked)
    if not len(open_cells):
        raise ValueError('The map has no cell with room for the rover')
    gaps = np.hypot(*(open_cells - cell).T)
    best = int(np.argmin(gaps))
    if gaps[best] * resolution > limit:
        raise ValueError(f'No open cell within {limit} m of {cell}')
    return tuple(open_cells[best])


def plan(grid, start, goal, radius, algorithm):
    shape, resolution, origin = grid['pixels'].shape, grid['resolution'], grid['origin']
    blocked = blocked_cells(grid['free'], resolution, radius)
    try:
        start_cell = nearest_open(blocked, map_cell(start, shape, resolution, origin), resolution, .4)
        goal_cell = nearest_open(blocked, map_cell(goal, shape, resolution, origin), resolution, .4)
    except ValueError as error:
        return dict(found=False, reason=str(error))
    cells, expanded = search_grid(blocked, start_cell, goal_cell, algorithm)
    if not cells:
        return dict(found=False, reason='no connected route with the footprint clearance', expanded=expanded)
    rows, cols = np.array(cells).T
    xy = cell_centres(grid, rows, cols)
    return dict(found=True, length_m=round(float(np.sum(np.hypot(*np.diff(xy, axis=0).T))), 3),
                cells=len(cells), expanded=expanded, xy=xy)


def extent(grid):
    height, width = grid['pixels'].shape
    ox, oy, _ = grid['origin']
    return [ox, ox + width * grid['resolution'], oy, oy + height * grid['resolution']]


def plot_overlay(path, lidar, visual, transform, scores):
    fig, ax = plt.subplots(figsize=(11, 7))
    ax.imshow(lidar['pixels'], cmap='gray', vmin=0, vmax=255, extent=extent(lidar), interpolation='nearest')
    walls = apply(transform, occupied_points(visual))
    dots = ax.scatter(walls[:, 0], walls[:, 1], s=1.5, c='tab:red')
    ax.legend([dots, Patch(color='black')], ['visual map walls (aligned)', 'LiDAR map walls'],
              loc='upper right', markerscale=4)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(f'Visual walls on the LiDAR map: {100 * scores["visual_walls_near_lidar_walls"]:.0f}% within '
                 f'{100 * scores["tolerance_m"]:.0f} cm of a LiDAR wall, median {100 * scores["median_wall_distance_m"]:.1f} cm')
    fig.savefig(path, dpi=200, bbox_inches='tight')
    plt.close(fig)


def plot_routes(path, maps, start, goal, algorithm):
    fig, axes = plt.subplots(1, len(maps), figsize=(7 * len(maps), 6), sharex=True, sharey=True)
    for ax, (title, grid, route) in zip(np.atleast_1d(axes), maps):
        ax.imshow(grid['pixels'], cmap='gray', vmin=0, vmax=255, extent=extent(grid), interpolation='nearest')
        if route['found']:
            ax.plot(route['xy'][:, 0], route['xy'][:, 1], '-', color='#007d55', lw=2,
                    label=f'{algorithm}: {route["length_m"]:.2f} m')
        else:
            ax.plot([], [], ' ', label=f'no route: {route["reason"]}')
        ax.plot(*start, 'o', color='#004ac4', ms=8, label='start')
        ax.plot(*goal, 'o', color='#cc2833', ms=8, label='goal')
        ax.legend(loc='upper right')
        ax.set_title(title)
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
    fig.savefig(path, dpi=200, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description='Align the visual map with the LiDAR map, compare them and plan on both')
    parser.add_argument('lidar', type=Path, help='LiDAR map YAML, e.g. maze_1x.yaml')
    parser.add_argument('visual', type=Path, help='visual map YAML from visual_map.py')
    parser.add_argument('output', type=Path, help='output directory')
    parser.add_argument('--start', nargs=2, type=float, metavar=('X', 'Y'), help='in the LiDAR map frame')
    parser.add_argument('--goal', nargs=2, type=float, metavar=('X', 'Y'), help='in the LiDAR map frame')
    parser.add_argument('--trajectory', type=Path, help='trajectory.csv from visual_map.py')
    parser.add_argument('--guess', nargs=3, type=float, default=[0., 0., 0.], metavar=('X', 'Y', 'YAW_DEG'),
                        help='rough visual-to-LiDAR transform if the maps start far apart')
    parser.add_argument('--search-m', type=float, default=1., help='translation search around the guess [m]')
    parser.add_argument('--search-deg', type=float, default=15., help='rotation search around the guess [deg]')
    parser.add_argument('--tolerance', type=float, default=.10, help='wall agreement distance [m]')
    parser.add_argument('--algorithm', choices=('astar', 'dijkstra'), default='astar')
    parser.add_argument('--radius', type=float, default=math.hypot(.1175, .1225))
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()

    args.output.mkdir(parents=True, exist_ok=True)
    lidar, visual = load(args.lidar), load(args.visual)
    guess = (math.radians(args.guess[2]), args.guess[0], args.guess[1])
    transform = align(lidar, occupied_points(visual), guess, np.random.default_rng(args.seed),
                      args.search_m, args.search_deg)
    scores = agreement(lidar, visual, transform, args.tolerance)
    print(f'Visual to LiDAR: yaw {math.degrees(transform[0]):.2f} deg, '
          f'shift ({transform[1]:.3f}, {transform[2]:.3f}) m')
    print(f'Wall agreement: {scores}')

    aligned_yaml = save_map(args.output, args.visual.stem + '_aligned', resample(lidar, visual, transform), lidar)
    aligned = load(aligned_yaml)
    plot_overlay(args.output / 'map_overlay.png', lidar, visual, transform, scores)

    trajectory = args.trajectory or args.visual.parent / 'trajectory.csv'
    start, goal = args.start, args.goal
    if (start is None or goal is None) and Path(trajectory).exists():
        path = np.loadtxt(trajectory, delimiter=',', skiprows=1, ndmin=2)
        if len(path):
            path = apply(transform, path[:, :2])
            start = start or path[0].tolist()
            goal = goal or path[np.argmax(np.hypot(*(path - path[0]).T))].tolist()
    routes = {}
    if start is not None and goal is not None:
        maps = []
        for title, grid in [('LiDAR map', lidar), ('Visual map (aligned)', aligned)]:
            route = plan(grid, start, goal, args.radius, args.algorithm)
            maps.append((title, grid, route))
            routes[title] = {key: value for key, value in route.items() if key != 'xy'}
            print(f'{title}: {routes[title]}')
        plot_routes(args.output / 'routes.png', maps, start, goal, args.algorithm)
    else:
        print('No start/goal and no trajectory.csv: skipping the routes')

    result = dict(lidar_map=str(args.lidar), visual_map=str(args.visual), aligned_map=str(aligned_yaml),
                  visual_to_lidar=dict(yaw_deg=round(math.degrees(transform[0]), 3),
                                       x_m=round(transform[1], 4), y_m=round(transform[2], 4)),
                  agreement=scores, start=start, goal=goal, algorithm=args.algorithm,
                  radius_m=round(args.radius, 4), routes=routes)
    (args.output / 'comparison.json').write_text(json.dumps(result, indent=2))
    print(f'Wrote {aligned_yaml.name}, map_overlay.png, routes.png, comparison.json to {args.output}')


if __name__ == '__main__':
    main()
