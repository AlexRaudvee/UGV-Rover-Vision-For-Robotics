"""Simulated field for controller tests: occluded LiDAR, ideal or drifting odometry; no ROS.

The simulated LiDAR returns one point per 0.8 degree ray (the nearest surface), so boxes
hide what is behind them, unlike the see-through views in test_curling_gap.py.
Shared by the reactive tests and the grid planner tests; it does not import the planner.
"""
import math

import numpy as np

from l2s3_curling.planner import Controller, View, rotation
from test_cluttered_goal import GOAL, deployed_settings
from test_curling_gap import box


class Lidar:
    """One simulated scan: nearest return per ray, everything else unobserved but treated as seen."""

    def __init__(self, world, pose, stamp, increment=math.radians(.8), max_range=8., believed=None):
        """`pose` is where the rover really is; points are placed using `believed` (odometry)."""
        self.stamp = stamp
        rel = (world - pose[:2]) @ rotation(pose[2])             # rover frame
        ranges = np.linalg.norm(rel, axis=1)
        keep = ranges < max_range
        rel, ranges = rel[keep], ranges[keep]
        rays = np.floor((np.arctan2(rel[:, 1], rel[:, 0]) + math.pi) / increment).astype(int)
        order = np.lexsort((ranges, rays))
        first = np.ones(len(order), dtype=bool)
        first[1:] = rays[order][1:] != rays[order][:-1]
        believed = pose if believed is None else believed
        self.points = rel[order][first] @ rotation(believed[2]).T + believed[:2]

    def observed(self, point):
        return True

    def visible_free(self, point):
        return True


def simulate(world, make, seconds=200., dt=.05, scale_error=0., heading_drift_deg_per_m=0.):
    """Ideal motion toward GOAL from the origin with occluded LiDAR.

    With drift, the controller only knows wheel/gyro odometry: distance off by `scale_error`
    and heading drifting by `heading_drift_deg_per_m`. Scans are placed with that pose (as on
    the rover) and a perfect EKF keeps the goal right in the drifting frame (set_goal).
    """
    cfg = deployed_settings()
    c = make(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal(GOAL)
    pose, odom, v, w = np.zeros(3), np.zeros(3), 0., 0.
    states, closest, path = [], math.inf, [pose.copy()]
    for i in range(int(seconds / dt)):
        now = i * dt
        goal = odom[:2] + rotation(odom[2] - pose[2]) @ (GOAL - pose[:2])
        c.set_goal(goal)
        scan = Lidar(world, pose, now, believed=odom)
        v, w = c.step(odom, View([scan], odom, cfg, 0.), now, w, v,
                      arrival_distance=float(np.linalg.norm(GOAL - pose[:2])))
        pose = pose + np.array([v * math.cos(pose[2]) * dt, v * math.sin(pose[2]) * dt, w * dt])
        travelled = v * (1 + scale_error) * dt
        odom = odom + np.array([travelled * math.cos(odom[2]), travelled * math.sin(odom[2]),
                                w * dt + math.radians(heading_drift_deg_per_m) * abs(v) * dt])
        local = (world - pose[:2]) @ rotation(pose[2])
        inside = np.maximum(abs(local[:, 0]) - cfg.half_length, abs(local[:, 1]) - cfg.half_width)
        closest = min(closest, float(inside.min())) if len(inside) else closest
        path.append(pose.copy())
        if not states or states[-1] != c.state:
            states.append(c.state)
        if not c.active:
            break
    return dict(state=c.state, reason=c.reason, states=states, closest=closest, time=now,
                distance=float(np.linalg.norm(GOAL - pose[:2])), path=np.array(path), controller=c)


def reactive(cfg):
    return Controller(cfg)


def summary(run):
    return f'{run["state"]} after {run["time"]:.0f} s, {run["distance"]:.2f} m away: {run["reason"]}'


LAYOUTS = {
    'empty': np.empty((0, 2)),
    'single_guard': box(1.5, 0.),
    'guard_row': np.vstack([box(2.45, 0.), box(2.45, .6), box(2.45, -.6)]),
    'small_box_before_goal': box(2.6, 0., size=.20),
    'front_wall_1.5m': np.vstack([box(2.55, y) for y in (-.6, -.3, 0., .3, .6)]),
    'wall_2.1m': np.vstack([box(2.45, y) for y in np.arange(-.9, .91, .3)]),
    'cup_open_at_back': np.vstack([box(2.55, y) for y in (-.6, -.3, 0., .3, .6)] +
                                  [box(x, s * .6) for x in (2.85, 3.15) for s in (-1, 1)]),
}
# Layouts the reactive controller cannot finish (it loops until the mission timeout).
REACTIVE_FAILS = {'front_wall_1.5m', 'wall_2.1m', 'cup_open_at_back'}

# Run 10c: wheels matched the LiDAR within about 5 %; the gyro drift here is a guess, about
# twice the EKF motion model's 1.7 degrees per metre. Arrival uses the true distance (FUSED).
DRIFT = dict(scale_error=-.05, heading_drift_deg_per_m=3.)
