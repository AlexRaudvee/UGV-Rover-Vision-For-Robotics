"""Grid path planning to the curling goal: a parallel alternative to planner.Controller (no ROS).

planner.Controller is reactive: it approaches the goal and, when blocked, picks one of a
few fixed moves (gap, diagonal sidestep, look around) from the current scan. This
controller does not use those moves. It remembers the LiDAR obstacles of the last few
seconds, plans a route around them to the goal on a 5 cm grid (A*), and follows it,
replanning about once a second or when a new scan blocks the route. So it can go round a
row of boxes, or into a goal that is open only at the back.

Shared with the reactive controller: Settings, the View geometry checks (clearance ahead,
turning circle, rear clearance, LiDAR coverage) and the back-up constants. Those are the
safety layer; the route itself comes only from the grid.

Frames: everything is in the continuous wheel/gyro motion frame, like Controller. The
EKF only moves the goal (set_goal). Remembered obstacles are never shifted by EKF
corrections; they fade after `memory_s`, so wheel/gyro drift only has to stay small over
a few seconds (allowed for by `drift_margin`).
"""
from dataclasses import dataclass, fields
import heapq
import math
import time

import numpy as np

from .planner import (ARC_SPEED, BACKOFF_GIVE_UP_S, BACKOFF_M, BACKOFF_SPEED, Settings, centring_arrival,
                      centring_turn_clear, start_occupied_centring, wrap)

_NEIGHBOURS = ((-1, 0, 1.), (1, 0, 1.), (0, -1, 1.), (0, 1, 1.),
               (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2)))


@dataclass
class GridSettings:
    resolution: float = .05        # Cell size, metres.
    memory_s: float = 5.           # Remember LiDAR obstacles this long.
    drift_margin: float = .04      # Extra clearance for wheel/gyro drift of remembered points.
    soft_clearance: float = .45    # Routes prefer to keep the rover centre this far from obstacles.
    pad: float = 1.2               # The grid reaches this far beyond the rover and the goal.
    max_cells: int = 60000         # Coarser cells beyond this (bounds planning time).
    replan_s: float = 1.           # Replan at least this often.
    lookahead: float = .35         # Steer for the route point this far ahead.
    turn_in_place: float = .5      # Radians; a larger heading error turns on the spot first.
    heuristic_weight: float = 1.3  # >1 trades a slightly longer route for less planning time.

    def __post_init__(self):
        for f in fields(self):
            value = getattr(self, f.name)
            if not (isinstance(value, (int, float)) and math.isfinite(value) and value > 0):
                raise ValueError(f'grid {f.name} must be finite and positive')
        if self.heuristic_weight < 1:
            raise ValueError('grid heuristic_weight must be at least 1')


class ObstacleMemory:
    """LiDAR obstacle cells seen in the last `memory_s` seconds, keyed by grid cell."""

    def __init__(self, resolution, memory_s):
        self.resolution, self.memory_s = resolution, memory_s
        self.seen = {}
        self.last_scans = set()

    def add(self, view, now):
        for scan in view.scans:
            stamp = getattr(scan, 'stamp', None)
            key = (id(scan), stamp) if stamp is not None else None
            if key is not None and key in self.last_scans:
                continue
            if len(scan.points):
                for cell in map(tuple, np.unique(np.floor(scan.points / self.resolution).astype(np.int64), axis=0)):
                    self.seen[cell] = now
        self.last_scans = {(id(s), getattr(s, 'stamp', None)) for s in view.scans
                           if getattr(s, 'stamp', None) is not None}
        cutoff = now - self.memory_s
        if len(self.seen) > 20000 or any(t < cutoff for t in list(self.seen.values())[:64]):
            self.seen = {cell: t for cell, t in self.seen.items() if t >= cutoff}

    def points(self, now):
        cutoff = now - self.memory_s
        cells = [cell for cell, t in self.seen.items() if t >= cutoff]
        if not cells:
            return np.empty((0, 2))
        return (np.array(cells, dtype=float) + .5) * self.resolution


def distance_field(occupied, resolution, limit):
    """Distance (m) from each cell to the nearest occupied cell, capped at `limit`."""
    reach = int(math.ceil(limit / resolution))
    height, width = occupied.shape
    distance = np.full(occupied.shape, float(limit))
    padded = np.pad(occupied, reach)
    offsets = sorted(((math.hypot(dr, dc) * resolution, dr, dc) for dr in range(-reach, reach + 1)
                      for dc in range(-reach, reach + 1)), key=lambda o: o[0])
    for radius, dr, dc in offsets:
        if radius >= limit:
            break
        shifted = padded[reach + dr:reach + dr + height, reach + dc:reach + dc + width]
        np.minimum(distance, np.where(shifted, radius, limit), out=distance)
    return distance


def astar(step_cost, blocked, start, goal, weight=1.):
    """Route of (row, col) cells from start to goal, or to the reachable cell nearest the goal.

    Returns (cells, reached_goal). Diagonal steps may not cut a blocked corner.
    """
    height, width = step_cost.shape
    cost, block = step_cost.ravel(), blocked.ravel()
    goal_r, goal_c = goal
    s, g = start[0] * width + start[1], goal_r * width + goal_c
    best, came = {s: 0.}, {s: -1}
    closest, closest_h = s, math.hypot(start[0] - goal_r, start[1] - goal_c)
    heap = [(weight * closest_h, 0., s)]
    while heap:
        _, so_far, i = heapq.heappop(heap)
        if so_far > best[i] + 1e-12:
            continue
        if i == g:
            break
        r, c = divmod(i, width)
        h = math.hypot(r - goal_r, c - goal_c)
        if h < closest_h:
            closest, closest_h = i, h
        for dr, dc, length in _NEIGHBOURS:
            rr, cc = r + dr, c + dc
            if not (0 <= rr < height and 0 <= cc < width):
                continue
            j = rr * width + cc
            if block[j] or (dr and dc and (block[r * width + cc] or block[rr * width + c])):
                continue
            total = so_far + length * (cost[i] + cost[j]) / 2
            if total < best.get(j, math.inf):
                best[j], came[j] = total, i
                heapq.heappush(heap, (total + weight * math.hypot(rr - goal_r, cc - goal_c), total, j))
    end = g if g in came else closest
    cells = []
    while end != -1:
        cells.append(divmod(end, width))
        end = came[end]
    return cells[::-1], g in came


class PlanningController:
    """Same interface as planner.Controller, so the ROS node can run either."""

    def __init__(self, cfg=None, grid=None):
        self.cfg = cfg or Settings()
        self.grid = grid or GridSettings()
        self.state = 'IDLE'
        self.reason = 'Call start when LiDAR, gyro and odometry are available'
        # Fields the node and the visualisation read from either controller.
        self.side, self.passes, self.side_choices = 0, 0, {}
        self.backoff_start, self.rejoin_clear_since, self.decision = None, None, None
        self.goal, self.target = np.array([self.cfg.goal_distance, 0.]), None
        self.route, self.route_info = None, {}
        self.plan_count, self.replan_reason, self.plan_obstacles = 0, '', np.empty((0, 2))
        self.now = 0.

    @property
    def active(self):
        return self.state not in ('IDLE', 'DONE', 'FAULT', 'GOAL_OCCUPIED')

    @property
    def lethal_radius(self):
        """Rover centre this close to an obstacle point: the body overlaps it."""
        return max(self.cfg.half_length, self.cfg.half_width) + .01

    @property
    def inflated_radius(self):
        return self.cfg.half_width + self.cfg.side_margin + self.grid.drift_margin

    # ------------------------------------------------------------ mission
    def start(self, pose, now):
        self.goal = np.array([self.cfg.goal_distance, 0.])
        self.target = self.goal.copy()
        self.memory = ObstacleMemory(self.grid.resolution, self.grid.memory_s)
        self.started = now
        self.progress_pose, self.progress_at = np.array(pose, dtype=float), now
        self.route, self.route_info, self.planned_at, self.planned_goal = None, {}, -math.inf, None
        self.plan_count, self.replan_reason, self.plan_obstacles = 0, 'first plan', np.empty((0, 2))
        self.route_index, self.backoff_start, self.blocked_since, self.settled_since = 0, None, None, None
        self.best_distance, self.best_mark, self.best_improved_at = math.inf, math.inf, now
        self.change('APPROACH', now, 'Planning a route to the goal')

    def set_goal(self, goal):
        goal = np.asarray(goal, dtype=float)
        if goal.shape != (2,) or not np.isfinite(goal).all():
            raise ValueError('Goal must contain two finite coordinates')
        self.goal = goal.copy()
        self.target = self.goal.copy()

    def change(self, state, now, reason):
        self.state, self.entered, self.reason, self.settled_since = state, now, reason, None

    def stop(self):
        self.state, self.reason, self.target, self.route = 'IDLE', 'Mission stopped', None, None

    def fail(self, reason):
        self.state, self.reason = 'FAULT', reason
        return 0., 0.

    def finish_if_at_goal(self, distance, now, source='Estimated'):
        if not self.active:
            return False
        if not math.isfinite(distance) or distance < 0:
            raise ValueError('Goal distance must be finite and nonnegative')
        return centring_arrival(self, distance, now, source)

    def speed_limit(self, available, ceiling, age):
        a, t = self.cfg.braking_deceleration, self.cfg.reaction_time + age
        return min(ceiling, max(0., math.sqrt((a * t) ** 2 + 2 * a * max(0., available)) - a * t))

    # ------------------------------------------------------------ planning
    def plan(self, pose, view, now, reason=''):
        """Rebuild the grid from remembered obstacles and plan a route from the rover."""
        started = time.perf_counter()
        g, res = self.grid, self.grid.resolution
        points = self.memory.points(now)
        if len(view.world):
            points = np.vstack([points, view.world])
        lo = np.minimum(pose[:2], self.goal) - g.pad
        hi = np.maximum(pose[:2], self.goal) + g.pad
        while np.prod(np.ceil((hi - lo) / res)) > g.max_cells:
            res *= 1.5
        lo = np.floor(lo / res) * res                        # Keep the lattice fixed between plans.
        shape = tuple(int(n) for n in np.ceil((hi - lo) / res).astype(int))
        occupied = np.zeros(shape, dtype=bool)
        cells = np.floor((points - lo) / res).astype(int)
        inside = (cells >= 0).all(axis=1) & (cells[:, 0] < shape[0]) & (cells[:, 1] < shape[1])
        occupied[cells[inside, 0], cells[inside, 1]] = True
        distance = distance_field(occupied, res, g.soft_clearance)
        blocked = distance < self.lethal_radius
        # Prefer clearance: a steep cost inside the inflated radius, a gentle one beyond it.
        soft = np.clip((g.soft_clearance - distance) / (g.soft_clearance - self.lethal_radius), 0., 1.)
        step_cost = 1. + 3. * soft ** 2 + 6. * (distance < self.inflated_radius)
        if self.route is not None and len(self.route):
            # Mild preference for the previous route keeps it from flipping sides.
            previous = np.floor((self.route - lo) / res).astype(int)
            ok = (previous >= 0).all(axis=1) & (previous[:, 0] < shape[0]) & (previous[:, 1] < shape[1])
            step_cost[previous[ok, 0], previous[ok, 1]] *= .85

        def cell(point):
            index = np.clip(np.floor((point - lo) / res).astype(int), 0, np.array(shape) - 1)
            return int(index[0]), int(index[1])

        start, goal_cell = cell(pose[:2]), cell(self.goal)
        occupied_goal = bool(blocked[goal_cell])
        if occupied_goal:
            # Something on the goal: aim for the nearest cell with the configured bumper clearance.
            centres = (np.indices(shape).transpose(1, 2, 0) + .5) * res + lo
            to_goal = np.linalg.norm(centres - self.goal, axis=2)
            # Nearest spot the rover can reach (3 cm beyond the body's reach), not a 10 cm bumper
            # gap: on 29 Nov a box 12-19 cm from the mark left the rover parked 25 cm away,
            # where the reactive controller, arriving side-on, had stopped on the mark.
            to_goal[distance < self.lethal_radius + .03] = math.inf
            if np.isfinite(to_goal).any():
                goal_cell = tuple(int(i) for i in np.unravel_index(np.argmin(to_goal), shape))
        start_blocked = bool(blocked[start])
        blocked[start] = False
        route_cells, reached = astar(step_cost, blocked, start, goal_cell, g.heuristic_weight)
        route = (np.array(route_cells, dtype=float) + .5) * res + lo
        route[0] = pose[:2]
        if reached and not occupied_goal:
            route[-1] = self.goal
        self.route, self.route_index, self.planned_at, self.planned_goal = route, 0, now, self.goal.copy()
        self.lethal_points = points
        self.plan_count += 1
        self.replan_reason = reason or self.replan_reason
        # What the plan avoided, for display: occupied cells thinned to 10 cm, nearest first.
        shown = np.unique(np.round(points[np.linalg.norm(points - pose[:2], axis=1) < 4.] / .1), axis=0) * .1
        self.plan_obstacles = shown[np.argsort(np.linalg.norm(shown - pose[:2], axis=1))[:600]] if len(shown) else shown
        self.route_info = dict(plan=self.plan_count, reason=self.replan_reason,
                               reached_goal=bool(reached), occupied_goal=occupied_goal,
                               start_blocked=start_blocked, length_m=float(np.sum(np.linalg.norm(
                                   np.diff(route, axis=0), axis=1))) if len(route) > 1 else 0.,
                               cells=int(occupied.size), resolution_m=res,
                               obstacle_cells=int(occupied.sum()),
                               planning_ms=1e3 * (time.perf_counter() - started))
        return route

    def route_blocked(self, view):
        """A fresh scan puts an obstacle on the next 1.5 m of the route."""
        if self.route is None or not len(view.latest_points):
            return False
        ahead = self.route[self.route_index:]
        if len(ahead) < 2:
            return False
        along = np.concatenate([[0.], np.cumsum(np.linalg.norm(np.diff(ahead, axis=0), axis=1))])
        ahead = ahead[along <= 1.5][::2]
        latest = view.scans[-1].points if view.scans else np.empty((0, 2))
        if not len(latest) or not len(ahead):
            return False
        gaps = np.linalg.norm(ahead[:, None, :] - latest[None, :, :], axis=2)
        return bool((gaps.min(axis=1) < self.lethal_radius).any())

    def needs_plan(self, view, now):
        """Why a new plan is needed now ('' when the current route stands)."""
        if self.route is None:
            return self.replan_reason or 'first plan'
        if self.planned_goal is None or np.linalg.norm(self.goal - self.planned_goal) > .05:
            moved = np.linalg.norm(self.goal - self.planned_goal) if self.planned_goal is not None else 0.
            return f'goal moved {100 * moved:.0f} cm (EKF correction)'
        if self.route_blocked(view):
            return 'new scan blocks the route'
        if self.planned_at == -math.inf:
            return self.replan_reason
        if now - self.planned_at >= self.grid.replan_s:
            return 'periodic'
        return ''

    # ------------------------------------------------------------ control
    def step(self, pose, view, now, yaw_rate=0., measured_speed=0., arrival_distance=None):
        if not self.active or self.state == 'RELOCALIZE':
            return 0., 0.
        self.now, self.decision = now, None
        pose = np.asarray(pose, dtype=float)
        distance = float(np.linalg.norm(self.goal - pose[:2])) if arrival_distance is None else arrival_distance
        if self.finish_if_at_goal(distance, now, 'Estimated' if arrival_distance is None else 'FUSED'):
            return 0., 0.
        if not self.active:
            return 0., 0.          # ended inside the arrival check (occupied goal)
        if self.state == 'CENTRE':
            self.memory.add(view, now)
            turn_ok = (centring_turn_clear(view, self.cfg)
                       and not self.remembered_in_turning_circle(pose, self.cfg.body_margin_m))
            v, w, self.reason = self.centring.step(pose, self.goal, view, now, yaw_rate, measured_speed, turn_ok)
            return v, w
        if now - self.started > self.cfg.mission_timeout:
            return self.fail('Mission timeout')
        if (np.linalg.norm(pose[:2] - self.progress_pose[:2]) > .03
                or abs(wrap(pose[2] - self.progress_pose[2])) > .05):
            self.progress_pose, self.progress_at = pose.copy(), now
        if now - self.progress_at > 25 and abs(measured_speed) > .03:
            return self.fail('No position progress despite measured motion')
        # Closest approach: within blocked_finish_m, final_attempt_s without getting 3 cm
        # closer ends the run where it is (a box 15 cm before the mark left it replanning forever).
        self.best_distance = min(self.best_distance, distance)
        if distance < self.best_mark - .03:
            self.best_mark, self.best_improved_at = distance, now
        if self.best_distance <= self.cfg.blocked_finish_m and now - self.best_improved_at >= self.cfg.final_attempt_s:
            self.decision = dict(kind='plan', check='closest_reachable', route=self.route_info)
            self.change('GOAL_OCCUPIED', now, f'Closest reachable: stopped {distance:.2f} m from the goal '
                        f'(closest reached {self.best_distance:.2f} m)')
            return 0., 0.
        self.memory.add(view, now)
        margin = self.cfg.gap_margin
        if view.clearance(0., margin) < self.cfg.emergency_clearance:
            return self.back_up(pose, view, now, 'Emergency front clearance')
        if self.state == 'BACKUP':
            if (view.rotation_clear() and not self.remembered_in_turning_circle(pose)
                    and view.clearance(0., margin) > self.cfg.stop_clearance):
                self.backoff_start = None
                self.route, self.replan_reason = None, 'backed up'
                self.change('APPROACH', now, 'Backed up; replanning')
            else:
                return self.back_up(pose, view, now, self.reason.split(';')[0])
        reason = self.needs_plan(view, now)
        if reason:
            self.plan(pose, view, now, reason)
        return self.follow(pose, view, now, measured_speed)

    def follow(self, pose, view, now, measured_speed):
        cfg, g, route = self.cfg, self.grid, self.route
        near = np.linalg.norm(route[self.route_index:] - pose[:2], axis=1)
        self.route_index += int(np.argmin(near[:max(1, int(1. / self.route_info['resolution_m']))]))
        ahead = route[self.route_index:]
        steps = np.linalg.norm(np.diff(ahead, axis=0), axis=1) if len(ahead) > 1 else np.zeros(0)
        along = np.concatenate([[0.], np.cumsum(steps)])
        remaining = float(along[-1]) + float(np.linalg.norm(ahead[0] - pose[:2]))
        if not self.route_info['reached_goal'] or self.route_info['occupied_goal']:
            # Beside an occupied goal the last centimetres can be too tight for the corridor
            # check: within 15 cm of the parking spot, that is the end of the route.
            near_end = self.route_info['occupied_goal'] and remaining <= .15 and                 view.clearance(0., self.cfg.gap_margin) <= self.cfg.stop_clearance + self.cfg.distance_tolerance
            if remaining <= .05 or near_end:
                return self.at_route_end(pose, view, now, measured_speed)
        if self.state != 'APPROACH':
            self.change('APPROACH', now, 'Following the planned route')
        target = ahead[min(int(np.searchsorted(along, g.lookahead)), len(ahead) - 1)]
        if np.linalg.norm(target - pose[:2]) < 1e-6:
            target = self.goal
        error = wrap(math.atan2(target[1] - pose[1], target[0] - pose[0]) - pose[2])
        if abs(error) > g.turn_in_place:
            if self.remembered_in_turning_circle(pose):
                # Something remembered from the last few seconds is inside the turning circle,
                # even if the latest scan misses it: back straight up rather than spin or arc.
                return self.back_up(pose, view, now, 'Remembered obstacle inside the turning circle')
            if view.rotation_clear():
                speed = min(cfg.angular_speed, math.sqrt(2 * cfg.angular_acceleration * abs(error)),
                            max(.10, 1.8 * abs(error)))
                self.reason = f'Route: turning {math.degrees(error):+.0f} degrees'
                return 0., math.copysign(speed, error)
            if view.clearance(0., margin=cfg.gap_margin) > cfg.stop_clearance + .15:
                self.reason = 'Route: too close to turn on the spot; turning while moving'
                return ARC_SPEED, float(np.clip(1.5 * error, -.3, .3))
            return self.back_up(pose, view, now, 'Something inside the turning circle')
        clearance = view.clearance(error, cfg.gap_margin)
        if clearance <= cfg.stop_clearance + cfg.distance_tolerance:
            # The route passes closer than the corridor allows: replan soon, back up if it persists.
            if self.blocked_since is None:
                self.blocked_since = now
            self.planned_at, self.replan_reason = -math.inf, 'route corridor blocked'
            if now - self.blocked_since > 3.:
                self.blocked_since = None
                return self.back_up(pose, view, now, 'Route corridor blocked')
            self.reason = f'Route corridor blocked at {clearance:.2f} m; replanning'
            return 0., 0.
        self.blocked_since = None
        close = float(np.min(np.linalg.norm(self.lethal_points - pose[:2], axis=1))) if len(self.lethal_points) else math.inf
        ceiling = cfg.avoidance_speed if close < 1. else cfg.speed
        speed = self.speed_limit(min(remaining, clearance - cfg.stop_clearance), ceiling, view.age)
        horizon = cfg.half_length + cfg.stop_clearance + (cfg.reaction_time + view.age) * speed + speed ** 2 / (2 * cfg.braking_deceleration)
        if view.coverage(error, min(horizon, remaining + cfg.half_length)) < cfg.minimum_coverage:
            self.reason = 'Forward LiDAR sector not observed; waiting'
            return 0., 0.
        self.reason = (f'Route: {remaining:.2f} m left, clearance {clearance:.2f} m'
                       + ('' if self.route_info['reached_goal'] else ' (partial route)'))
        return speed * max(0., math.cos(error)), float(np.clip(1.8 * error, -.5, .5)) if abs(error) > .025 else 0.

    def at_route_end(self, pose, view, now, measured_speed):
        """At the end of a route that does not reach the goal: occupied goal, or wait for a way."""
        if self.route_info['occupied_goal'] and self.route_info['reached_goal']:
            if abs(measured_speed) > .05:
                return 0., 0.
            if self.settled_since is None:
                self.settled_since = now
            if now - self.settled_since >= self.cfg.settle_time:
                self.decision = dict(kind='plan', check='goal_occupied', route=self.route_info)
                if not start_occupied_centring(self, now):
                    self.change('GOAL_OCCUPIED', now, 'Goal occupied; stopped beside it with bumper clearance')
            return 0., 0.
        if self.state != 'WAIT':
            self.decision = dict(kind='plan', check='no_route', route=self.route_info)
            self.change('WAIT', now, 'No route to the goal in the current map; waiting for it to change')
        return 0., 0.

    def remembered_in_turning_circle(self, pose, extra=0.):
        """An obstacle seen in the last memory_s seconds lies within the turning circle (plus
        half a grid cell: memory points are cell centres). On 30 Nov another rover beside the goal was in the planner's memory
        19 cm from the centre, but not in the latest scan (it moved, and much of it is below
        the LiDAR plane): the rover turned on the spot and hit it."""
        points = self.memory.points(self.now)
        if not len(points):
            return False
        reach = self.cfg.radius + self.grid.resolution / 2 + extra
        return bool(np.min(np.linalg.norm(points - pose[:2], axis=1)) < reach)

    def back_up(self, pose, view, now, why):
        """Straight back at BACKOFF_SPEED, re-checking behind, by at most BACKOFF_M."""
        if self.backoff_start is None:
            self.backoff_start, self.backoff_since = pose[:2].copy(), now
            self.decision = dict(kind='backoff', check=why)
            self.change('BACKUP', now, f'{why}; stopped')
        if now - self.backoff_since < 1.:
            return 0., 0.
        backed = float(np.linalg.norm(pose[:2] - self.backoff_start))
        if backed >= BACKOFF_M or not view.rear_clear(.15):
            if now - self.backoff_since >= BACKOFF_GIVE_UP_S:
                if why.startswith('Emergency') and backed >= BACKOFF_M:
                    return self.fail(f'{why} even after backing up {backed:.2f} m: something moves with '
                                     'the rover; check for a cable or part in front of the LiDAR')
                self.backoff_start, self.route, self.replan_reason = None, None, 'could not back up further'
                self.change('APPROACH', now, f'{why}; cannot back up further, replanning')
                return 0., 0.
            self.reason = f'{why}; cannot back up further'
            return 0., 0.
        self.reason = f'{why}; backing up'
        return -BACKOFF_SPEED, 0.


def plan_message(controller, to_map):
    """The `plan` object of /curling_controller/visualization, read by Vizanti's planVisual().

    `to_map` places motion-frame points in the map frame (None when that is not possible).
    Returns (route, plan): route from the rover on, and the plan summary with the obstacle
    cells it avoided; (None, None) without a current plan.
    """
    route, info = controller.route, controller.route_info
    if route is None or not info:
        return None, None
    route = to_map(route[min(controller.route_index, len(route) - 1):])
    if route is None:
        return None, None
    obstacles = to_map(controller.plan_obstacles) if len(controller.plan_obstacles) else []
    return route, dict(number=info['plan'], reason=info['reason'],
                       reached_goal=info['reached_goal'], occupied_goal=info['occupied_goal'],
                       length_m=round(info['length_m'], 3), planning_ms=round(info['planning_ms'], 1),
                       age_s=round(controller.now - controller.planned_at, 2)
                       if math.isfinite(controller.planned_at) else None,
                       obstacles=[[round(x, 2), round(y, 2)] for x, y in (obstacles or [])])

