"""Plan on a saved Nav2 trinary map with the Lab 2 curling A* search."""

import argparse
import heapq
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
import yaml


_NEIGHBOURS = ((-1, 0, 1.), (1, 0, 1.), (0, -1, 1.), (0, 1, 1.),
               (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2)))


def search_grid(blocked, start, goal, algorithm):
    """Return the route and number of cells expanded using the Lab 2 search."""
    height, width = blocked.shape
    block = blocked.ravel()
    goal_r, goal_c = goal
    s, g = start[0] * width + start[1], goal_r * width + goal_c
    best, came = {s: 0.}, {s: -1}
    weight = 1 if algorithm == 'astar' else 0
    heap = [(weight * math.dist(start, goal), 0., s)]
    expanded = 0
    while heap:
        _, so_far, i = heapq.heappop(heap)
        if so_far > best[i] + 1e-12:
            continue
        if i == g:
            break
        expanded += 1
        r, c = divmod(i, width)
        for dr, dc, length in _NEIGHBOURS:
            rr, cc = r + dr, c + dc
            if not (0 <= rr < height and 0 <= cc < width):
                continue
            j = rr * width + cc
            if block[j] or (dr and dc and (block[r * width + cc] or block[rr * width + c])):
                continue
            total = so_far + length
            if total < best.get(j, math.inf):
                best[j], came[j] = total, i
                heapq.heappush(heap, (total + weight * math.hypot(rr - goal_r, cc - goal_c), total, j))
    else:
        return [], expanded
    end = g
    cells = []
    while end != -1:
        cells.append(divmod(end, width))
        end = came[end]
    return cells[::-1], expanded


def load_map(path):
    with path.open() as stream:
        metadata = yaml.safe_load(stream)
    if metadata.get('mode', 'trinary') != 'trinary':
        raise ValueError('Expected a trinary occupancy map')
    resolution = float(metadata['resolution'])
    origin = tuple(map(float, metadata['origin']))
    if resolution <= 0 or not math.isfinite(resolution):
        raise ValueError('Map resolution must be finite and positive')
    if len(origin) != 3 or not all(map(math.isfinite, origin)):
        raise ValueError('Map origin must contain finite x, y and yaw values')
    with Image.open(path.parent / metadata['image']) as image:
        pixels = np.asarray(image.convert('L'))
    occupancy = pixels / 255.0
    if not metadata.get('negate', 0):
        occupancy = 1.0 - occupancy
    return pixels, occupancy < metadata['free_thresh'], resolution, origin


def map_cell(point, shape, resolution, origin):
    x, y = point[0] - origin[0], point[1] - origin[1]
    cos_yaw, sin_yaw = math.cos(origin[2]), math.sin(origin[2])
    col = math.floor((cos_yaw * x + sin_yaw * y) / resolution)
    row = shape[0] - 1 - math.floor((-sin_yaw * x + cos_yaw * y) / resolution)
    if not (0 <= row < shape[0] and 0 <= col < shape[1]):
        raise ValueError(f'Point {point} is outside the map')
    return row, col


def blocked_cells(free, resolution, radius):
    """Exclude centers whose circular footprint intersects a nonfree cell."""
    reach = math.ceil(radius / resolution + 0.5)
    occupied = np.pad(~free, reach, constant_values=True)
    height, width = free.shape
    blocked = ~free.copy()
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            distance = resolution * math.hypot(max(abs(dr) - 0.5, 0), max(abs(dc) - 0.5, 0))
            if distance <= radius:
                blocked |= occupied[reach + dr:reach + dr + height, reach + dc:reach + dc + width]
    return blocked


def save_figure(pixels, cells, resolution, path):
    scale = 4
    image = Image.fromarray(pixels).convert('RGB')
    image = image.resize((image.width * scale, image.height * scale), Image.NEAREST)
    figure = Image.new('RGB', (image.width, image.height + 35), 'white')
    figure.paste(image)
    draw = ImageDraw.Draw(figure)
    points = [(col * scale + scale // 2, row * scale + scale // 2) for row, col in cells]
    draw.line(points, fill='#007d55', width=3)
    for (x, y), color in [(points[0], '#004ac4'), (points[-1], '#cc2833')]:
        draw.ellipse((x - 5, y - 5, x + 5, y + 5), fill=color, outline='white')
    bar_end = 16 + round(scale / resolution)
    draw.line((16, image.height + 17, bar_end, image.height + 17), fill='black', width=3)
    draw.text((bar_end + 8, image.height + 11), '1 m', fill='black')
    draw.text((bar_end + 60, image.height + 11), 'Start', fill='#004ac4')
    draw.text((bar_end + 110, image.height + 11), 'Goal', fill='#cc2833')
    figure.save(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path, help='Nav2 map YAML')
    parser.add_argument('--start', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    parser.add_argument('--goal', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    parser.add_argument('--algorithm', choices=('astar', 'dijkstra'), default='astar')
    parser.add_argument('--radius', type=float, default=math.hypot(0.1175, 0.1225),
                        help='Circular footprint radius in metres (defaults to the chassis corner radius)')
    parser.add_argument('--figure', type=Path, help='Optional PNG output')
    args = parser.parse_args()
    if not all(map(math.isfinite, (*args.start, *args.goal, args.radius))) or args.radius < 0:
        parser.error('Coordinates and radius must be finite, and radius must be nonnegative')

    try:
        pixels, free, resolution, origin = load_map(args.map)
        start = map_cell(args.start, free.shape, resolution, origin)
        goal = map_cell(args.goal, free.shape, resolution, origin)
        blocked = blocked_cells(free, resolution, args.radius)
        for label, point in [('Start', start), ('Goal', goal)]:
            if blocked[point]:
                raise ValueError(f'{label} cell is occupied, unknown or lacks footprint clearance')
        cells, expanded = search_grid(blocked, start, goal, args.algorithm)
        if not cells:
            raise ValueError('No connected route with the configured footprint clearance')
        length = resolution * sum(math.dist(a, b) for a, b in zip(cells, cells[1:]))
        if args.figure:
            save_figure(pixels, cells, resolution, args.figure)
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        parser.exit(1, f'{exc}\n')
    print(f'{args.algorithm}: {tuple(args.start)} to {tuple(args.goal)}, '
          f'{length:.3f} m, {len(cells)} path cells, {expanded} expanded cells, '
          f'footprint radius {args.radius:.3f} m')


if __name__ == '__main__':
    main()
