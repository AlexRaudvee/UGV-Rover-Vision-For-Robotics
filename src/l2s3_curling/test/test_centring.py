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


def planning(cfg):
    return PlanningController(cfg, GridSettings())


def reactive(cfg):
    return Controller(cfg)


def test_deployed_settings_turn_centring_on():
    cfg = deployed_settings()
    assert cfg.centre_tolerance_m < cfg.goal_tolerance_m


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
    cfg = deployed_settings()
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
    cfg = deployed_settings()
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
def test_occupied_goal_creeps_as_close_as_the_obstacle_allows(make, before):
    # A box on the goal: it used to end at the standoff (10 cm bumper gap / 16.5 cm centre clearance).
    run = simulate(box(3.05, 0.), make, seconds=200., **DRIFT)
    assert run['state'] == 'GOAL_OCCUPIED', summary(run)
    assert 'as close as the obstacle allows' in run['reason'], summary(run)
    assert run['distance'] < before - .03, summary(run)
    assert run['closest'] > 0, summary(run)
