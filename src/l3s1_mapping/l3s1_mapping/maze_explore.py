"""Explore live SLAM frontiers by following short paths through known free space."""

import math
import time
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from .maze_drive import MazeDrive
from .maze_route import blocked_cells, map_cell, search_grid


PLANNING_RADIUS = 0.18


def startup_clearance_error(grid, cell, resolution):
    """Distinguish a mapped obstacle from incomplete startup observations."""
    row, col = cell
    reach = math.ceil(PLANNING_RADIUS / resolution + 0.5)
    height, width = grid.shape
    unknown = False
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            distance = resolution * math.hypot(max(abs(dr) - 0.5, 0), max(abs(dc) - 0.5, 0))
            if distance > PLANNING_RADIUS:
                continue
            r, c = row + dr, col + dc
            if not (0 <= r < height and 0 <= c < width):
                unknown = True
            elif grid[r, c] > 0:
                return 'The start footprint intersects a mapped obstacle. Reposition in clear space.'
            elif grid[r, c] < 0:
                unknown = True
    if unknown:
        return ('The start footprint overlaps unobserved cells. Check for LiDAR obstruction '
                'or slowly turn the rover under supervision to collect another view, then retry.')
    return 'The start footprint is outside the configured exploration boundary.'


def frontier_views(grid, blocked, resolution):
    """Score clear viewpoints with a line of sight to unknown cells."""
    steps = math.ceil(0.65 / resolution)
    height, width = grid.shape
    padded = np.pad(grid, steps, constant_values=100)
    scores = np.zeros(grid.shape)
    for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1),
                   (-1, -1), (-1, 1), (1, -1), (1, 1)):
        visible = ~blocked.copy()
        for step in range(1, steps + 1):
            distance = step * resolution * math.hypot(dr, dc)
            if distance > 0.65:
                break
            row, col = steps + dr * step, steps + dc * step
            if dr and dc:
                visible &= padded[row - dr:row - dr + height, col:col + width] == 0
                visible &= padded[row:row + height, col - dc:col - dc + width] == 0
            target = padded[row:row + height, col:col + width]
            seen = visible & (target == -1)
            scores[seen] += 1.0 / distance
            visible &= target == 0
    return scores


def reachable_distances(blocked, start):
    """Compute distances to reachable cells using four-connected grid steps."""
    distance = np.full(blocked.shape, -1, dtype=np.int32)
    distance[start] = 0
    queue = deque([start])
    height, width = blocked.shape
    while queue:
        row, col = queue.popleft()
        cost = distance[row, col] + 1
        for r, c in ((row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1)):
            if 0 <= r < height and 0 <= c < width and distance[r, c] < 0 and not blocked[r, c]:
                distance[r, c] = cost
                queue.append((r, c))
    return distance


class MazeExplorer(MazeDrive):
    def __init__(self):
        super().__init__(exploring=True)
        self.max_radius = self.declare_parameter('max_radius', 4.0).value
        self.max_seconds = self.declare_parameter('max_seconds', 480.0).value
        if not all(math.isfinite(x) and x > 0 for x in (self.max_radius, self.max_seconds)):
            raise ValueError('Exploration radius and runtime must be finite and positive')
        self.armed = False
        self.grid = None
        self.map_time = -math.inf
        self.path = None
        self.visited = []
        self.next_plan = 0.0
        self.create_subscription(OccupancyGrid, '/map', self.map_update,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.5, self.advance)
        self.get_logger().info('Exploration waits for /maze/start. Place the rover inside the maze.')

    def map_update(self, msg):
        if msg.header.frame_id != 'map' or msg.info.resolution <= 0:
            return
        if len(msg.data) != msg.info.height * msg.info.width or not msg.data:
            return
        self.grid = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)[::-1]
        pose = msg.info.origin
        self.origin = (pose.position.x, pose.position.y,
                       2 * math.atan2(pose.orientation.z, pose.orientation.w))
        self.resolution = msg.info.resolution
        self.map_time = time.monotonic()
        if self.armed:
            self.update_clearance()

    def update_clearance(self):
        self.blocked = blocked_cells(self.grid == 0, self.resolution, PLANNING_RADIUS)
        row, col = np.ogrid[:self.grid.shape[0], :self.grid.shape[1]]
        ox, oy, angle = self.origin
        x = (col + 0.5) * self.resolution
        y = (self.grid.shape[0] - row - 0.5) * self.resolution
        dx = ox + math.cos(angle) * x - math.sin(angle) * y - self.anchor[0]
        dy = oy + math.sin(angle) * x + math.cos(angle) * y - self.anchor[1]
        self.blocked |= np.hypot(dx, dy) > self.max_radius - PLANNING_RADIUS

    def start(self, _request, response):
        if self.armed or self.busy or not self.controller.server_is_ready():
            response.message = 'Exploration is already running or Nav2 is still starting'
            return response
        if time.monotonic() - self.map_time > 3.0:
            response.message = 'Waiting for a fresh live SLAM map'
            return response
        try:
            pose = self.current_pose().translation
        except ValueError as exc:
            response.message = str(exc)
            return response
        self.anchor = (pose.x, pose.y)
        self.visited = []
        self.update_clearance()
        try:
            cell = map_cell(self.anchor, self.blocked.shape, self.resolution, self.origin)
        except ValueError as exc:
            response.message = str(exc)
            return response
        if self.blocked[cell]:
            response.message = startup_clearance_error(self.grid, cell, self.resolution)
            return response
        self.armed = True
        self.deadline = time.monotonic() + self.max_seconds
        self.next_plan = time.monotonic()
        response.success = True
        response.message = 'Exploration started. Watch the live map and route in Vizanti.'
        return response

    def end_exploration(self, reason):
        self.armed = False
        self.cancel()
        self.path = None
        self.clear_path()
        self.get_logger().info(f'Exploration stopped: {reason}. The live map is available to save.')

    def stop(self, request, response):
        self.end_exploration('stop requested')
        return super().stop(request, response)

    def finish(self, message):
        finished_leg = self.armed and self.driving and message == 'Goal reached'
        super().finish(message)
        if finished_leg:
            end = self.path.poses[-1].pose.position
            self.visited.append((end.x, end.y))
            self.path = None
            self.next_plan = time.monotonic() + 2.0
        elif self.armed:
            self.end_exploration(message)

    def check_sensors(self):
        if not self.armed:
            return
        if self.stale_sensors() or time.monotonic() - self.map_time > 3.0:
            self.end_exploration('LiDAR, odometry, IMU or map updates became stale')
            return
        if time.monotonic() > self.deadline:
            self.end_exploration('runtime limit reached')

    def advance(self):
        if not self.armed:
            return
        try:
            pose = self.current_pose().translation
            if self.busy:
                if self.path is not None and not self.remaining_route_clear(pose):
                    self.end_exploration('the latest map no longer shows clearance along the route')
                return
            if time.monotonic() < self.next_plan:
                return
            path = self.choose_route(pose)
        except ValueError as exc:
            self.end_exploration(str(exc))
            return
        if path is None:
            self.end_exploration('no unvisited viewpoint has a reachable route with clearance')
            return
        self.path = path
        self.follow(path)

    def remaining_route_clear(self, pose):
        points = [entry.pose.position for entry in self.path.poses]
        closest = min(range(len(points)), key=lambda i: math.hypot(pose.x - points[i].x, pose.y - points[i].y))
        return all(not self.blocked[map_cell((point.x, point.y), self.blocked.shape,
                                            self.resolution, self.origin)]
                   for point in points[closest:])

    def choose_route(self, pose):
        start = map_cell((pose.x, pose.y), self.blocked.shape, self.resolution, self.origin)
        if self.blocked[start]:
            raise ValueError('Current pose lacks clearance on the live map')
        scores = frontier_views(self.grid, self.blocked, self.resolution)
        distance = reachable_distances(self.blocked, start) * self.resolution
        rows, cols = np.nonzero((scores > 0) & (distance >= 0.25))
        # Prefer close frontiers, with a bias toward views that expose unknown
        # space in several directions.
        order = np.argsort(distance[rows, cols] - np.minimum(scores[rows, cols], 10) * 0.025)
        for index in order:
            goal = int(rows[index]), int(cols[index])
            x, y = self.cell_position(*goal)
            if any(math.hypot(x - vx, y - vy) < 0.22 for vx, vy in self.visited):
                continue
            cells, _ = search_grid(self.blocked, start, goal, 'astar')
            if len(cells) < 2:
                continue
            length = 0.0
            for i, (a, b) in enumerate(zip(cells, cells[1:]), 1):
                length += math.dist(a, b) * self.resolution
                if length >= 0.60 and i < len(cells) - 1:
                    dy, dx = cells[i + 1][0] - b[0], cells[i + 1][1] - b[1]
                    return self.path_message(cells[:i + 1], math.atan2(-dy, dx) + self.origin[2])
            # The scanner sees in all directions. Keep the final heading
            # aligned with the route instead of adding a turn at every stop.
            a, b = cells[-2:]
            return self.path_message(cells, math.atan2(a[0] - b[0], b[1] - a[1]) + self.origin[2])
        return None


def main():
    rclpy.init()
    node = MazeExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cancel()
            rclpy.shutdown()
        node.destroy_node()
