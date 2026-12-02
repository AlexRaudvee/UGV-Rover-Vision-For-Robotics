"""Final centring: the goal ends under the rover centre, not on the 8 cm tolerance edge; no ROS.

30 Nov, run 2: the rover stopped on the edge of the 8 cm arrival circle.
"""
import math

import numpy as np
import pytest

from l2s3_curling.grid_planner import GridSettings, PlanningController
from l2s3_curling.planner import Controller, Settings
from sim_field import DRIFT, LAYOUTS, simulate, summary
from test_cluttered_goal import deployed_settings
from test_curling_gap import box


from dataclasses import replace


def centring_on(cfg):
    """controller.yaml has centring off (2 Dec); these tests switch it on to keep it working."""
    return replace(cfg, centre_tolerance_m=.03)


def planning(cfg):
    return PlanningController(centring_on(cfg), GridSettings())


def reactive(cfg):
    return Controller(centring_on(cfg))


def test_deployed_settings_have_centring_off():
    cfg = deployed_settings()
    assert cfg.centre_tolerance_m >= cfg.goal_tolerance_m


@pytest.mark.parametrize('make', [reactive, planning], ids=['reactive', 'planner'])
@pytest.mark.parametrize('name', ['empty', 'guard_row', 'small_box_before_goal'])
def test_goal_ends_under_the_rover_centre(make, name):
    run = simulate(LAYOUTS[name], make, seconds=200., **DRIFT)
    assert run['state'] == 'DONE', summary(run)
    assert run['distance'] <= .035, summary(run)
    assert 'centred' in run['reason']
    assert run['closest'] > 0


def test_centring_off_finishes_on_the_tolerance_edge_as_before():
    c = Controller(Settings(goal_distance=5.))            # code default: centring off
    c.start(np.zeros(3), 0.)
    assert c.finish_if_at_goal(.07, 1., 'FUSED') and c.state == 'DONE'


def test_noisy_position_still_finishes_within_the_attempts():
    # The EKF wobbles: +-2 cm on every sample. Averaging over the hold keeps the nudges sane.
    cfg = centring_on(deployed_settings())
    rng = np.random.default_rng(3)
    c = Controller(cfg)
    c.start(np.zeros(3), 0.)
    goal = np.array([1.05, .03])
    pose = np.array([1., 0., 0.])
    from test_curling_gap import view
    empty = np.empty((0, 2))
    dt, v, w = .05, 0., 0.
    for i in range(int(60 / dt)):
        noisy = goal + rng.normal(0, .02, 2)
        c.set_goal(noisy)
        v, w = c.step(pose, view(empty, pose, cfg), i * dt, w, v, arrival_distance=float(np.linalg.norm(noisy - pose[:2])))
        pose = pose + np.array([v * math.cos(pose[2]) * dt, v * math.sin(pose[2]) * dt, w * dt])
        if not c.active:
            break
    assert c.state == 'DONE' and c.centring.attempts <= cfg.centre_attempts
    assert np.linalg.norm(goal - pose[:2]) <= .05, (pose, c.reason)


def test_blocked_nudge_finishes_where_it_is():
    cfg = centring_on(deployed_settings())
    c = Controller(cfg)
    c.start(np.zeros(3), 0.)
    from test_curling_gap import view
    pose = np.array([0., 0., 0.])
    c.set_goal(np.array([.06, 0.]))                      # 6 cm ahead, a box right in front
    blocked = view(box(.125 + .02 + .15, 0.), pose, cfg)
    t, v, w = 0., 0., 0.
    for i in range(200):
        t = i * .05
        v, w = c.step(pose, blocked, t, w, v, arrival_distance=.06)
        assert v <= 0. or v == 0.
        if not c.active:
            break
    assert c.state == 'DONE' and 'blocked' in c.reason


@pytest.mark.parametrize('make, before', [(reactive, .41), (planning, .34)], ids=['reactive', 'planner'])
def test_occupied_goal_creeps_closer_but_keeps_the_body_margin(make, before):
    # A box on the goal: it used to end at the standoff (10 cm bumper gap / 16.5 cm centre clearance).
    run = simulate(box(3.05, 0.), make, seconds=200., **DRIFT)
    assert run['state'] == 'GOAL_OCCUPIED', summary(run)
    assert 'as close as the obstacle allows' in run['reason'], summary(run)
    # The body margin keeps 8 cm more from the box: the planner may end a few cm further than its old
    # standoff (0.37 vs 0.34 m), the reactive one still closer (0.41 m before).
    assert run['distance'] < before + .05, summary(run)
    assert run['closest'] > deployed_settings().body_margin_m - .03, summary(run)


def body_clearance(path, centre, size, cfg):
    """Closest our footprint came to another rover's real (square) body, over a run's path."""
    best = math.inf
    corners = box(centre[0], centre[1], size)
    for pose in path:
        local = (corners - pose[:2]) @ np.array([[math.cos(pose[2]), -math.sin(pose[2])],
                                                 [math.sin(pose[2]), math.cos(pose[2])]])
        inside = np.maximum(abs(local[:, 0]) - cfg.half_length, abs(local[:, 1]) - cfg.half_width)
        best = min(best, float(inside.min()))
    return best


@pytest.mark.parametrize('make', [reactive, planning], ids=['reactive', 'planner'])
@pytest.mark.parametrize('offset', [(0., .30), (.30, 0.), (.05, -.29)], ids=['beside', 'past', 'beside_right'])
def test_centring_never_touches_a_rover_the_lidar_only_partly_sees(make, offset):
    # 30 Nov: centring nudges ran into a rover beside the goal. Its body is 24.5 cm wide; the
    # LiDAR slice only meets a 10 cm top structure.
    from sim_field import GOAL
    centre = (GOAL[0] + offset[0], GOAL[1] + offset[1])
    cfg = deployed_settings()
    run = simulate(box(centre[0], centre[1], .10), make, seconds=200., **DRIFT)
    assert run['state'] in ('DONE', 'GOAL_OCCUPIED'), summary(run)
    assert body_clearance(run['path'], centre, .245, cfg) > .01, summary(run)
