"""Grid path-planning controller against the reactive one, in a simulated field; no ROS.

The simulated LiDAR returns one point per 0.8 degree ray (the nearest surface), so boxes
hide what is behind them, unlike the see-through views in test_curling_gap.py. Motion is
ideal (no odometry drift); drift is covered only by GridSettings.drift_margin.
"""
import math

import numpy as np
import pytest

from l2s3_curling.grid_planner import GridSettings, ObstacleMemory, PlanningController, astar, distance_field
from l2s3_curling.planner import View
from sim_field import DRIFT, GOAL, LAYOUTS, REACTIVE_FAILS, Lidar, deployed_settings, reactive, simulate, summary
from test_curling_gap import box


def planning(cfg):
    return PlanningController(cfg, GridSettings())


@pytest.mark.parametrize('name', LAYOUTS)
def test_planner_reaches_the_goal(name):
    run = simulate(LAYOUTS[name], planning)
    assert run['state'] == 'DONE', summary(run)
    assert run['distance'] <= .08
    assert run['closest'] > 0, 'touched an obstacle'


def test_cup_open_at_back_is_entered_from_behind():
    run = simulate(LAYOUTS['cup_open_at_back'], planning)
    assert run['state'] == 'DONE', summary(run)
    assert run['path'][:, 0].max() > GOAL[0] + .2       # went past the goal, then came back


@pytest.mark.parametrize('name', sorted(REACTIVE_FAILS))
def test_reactive_controller_still_fails_these(name):
    """Pins the comparison: if the reactive controller learns these, update REACTIVE_FAILS."""
    run = simulate(LAYOUTS[name], reactive, seconds=200.)
    assert run['state'] != 'DONE', summary(run)




@pytest.mark.parametrize('name', sorted(set(LAYOUTS) - {'empty'}))
def test_planner_with_odometry_drift(name):
    run = simulate(LAYOUTS[name], planning, **DRIFT)
    assert run['state'] == 'DONE', summary(run)
    assert run['closest'] > 0, 'touched an obstacle'


def test_goal_with_a_box_on_it_is_reported_occupied():
    run = simulate(box(3.05, 0.), planning)
    assert run['state'] == 'GOAL_OCCUPIED', summary(run)
    assert run['closest'] > 0


def test_fully_enclosed_goal_is_never_reached_and_never_hit():
    """Known limit: with 5 s memory it forgets the far side and keeps circling the ring
    (about 60 m in 300 s) until the mission timeout. It must not claim DONE or touch a box."""
    ring = np.vstack([box(3. + .6 * math.cos(a), .6 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 13)[:-1]])
    run = simulate(ring, planning, seconds=60.)
    assert run['state'] != 'DONE', summary(run)
    assert run['closest'] > 0


def test_planning_time_on_a_full_field_grid():
    """Planning blocks the 20 Hz control tick, so keep it well inside one second here."""
    cfg = deployed_settings()
    c = PlanningController(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal(np.array([6.5, 2.]))
    world = np.vstack([box(x, y) for x in (2., 3.5, 5.) for y in (-1., 0., 1., 2.5)])
    view = View([Lidar(world, np.zeros(3), 0.)], np.zeros(3), cfg, 0.)
    c.memory.add(view, 0.)
    c.plan(np.zeros(3), view, 0.)
    assert c.route_info['reached_goal']
    assert c.route_info['planning_ms'] < 500, c.route_info


def test_astar_goes_round_a_wall_and_does_not_cut_corners():
    blocked = np.zeros((20, 20), dtype=bool)
    blocked[10, :15] = True
    cells, reached = astar(np.ones((20, 20)), blocked, (0, 0), (19, 0))
    assert reached and all(not blocked[c] for c in cells)
    assert max(c for _, c in cells) >= 15
    diagonal = np.zeros((3, 3), dtype=bool)
    diagonal[0, 1] = diagonal[1, 0] = True
    assert astar(np.ones((3, 3)), diagonal, (0, 0), (1, 1))[1] is False


def test_distance_field_matches_euclidean_distance():
    occupied = np.zeros((30, 30), dtype=bool)
    occupied[15, 15] = True
    d = distance_field(occupied, .05, .45)
    assert d[15, 15] == 0. and d[15, 20] == pytest.approx(.25) and d[18, 19] == pytest.approx(.25)
    assert d[0, 0] == pytest.approx(.45)


def test_memory_forgets_obstacles_after_memory_s():
    memory = ObstacleMemory(.05, 5.)

    class Seen:
        points = np.array([[1., 0.]])
        stamp = 0.
    memory.add(View([Seen()], np.zeros(3), deployed_settings(), 0.), 0.)
    assert len(memory.points(4.9)) == 1
    assert len(memory.points(5.1)) == 0


@pytest.mark.parametrize('world, limit', [
    (box(GOAL[0] - .30, 0.), .20),           # box face 15 cm before the mark: used to replan forever
    (box(GOAL[0], .27), .18),                # box face 12 cm left of the mark (29 Nov rover run: 25 cm;
                                             # 0.13 m on a PC, 0.16 m on the Jetson: route ties differ)
], ids=['face_15cm_before', 'face_12cm_left'])
def test_box_next_to_the_goal_finishes_close(world, limit):
    run = simulate(world, planning, seconds=120., **DRIFT)
    assert run['state'] == 'GOAL_OCCUPIED', summary(run)
    assert run['distance'] <= limit, summary(run)
    assert run['closest'] > 0


def test_does_not_turn_on_the_spot_next_to_a_remembered_obstacle():
    # 30 Nov: another rover 19 cm from the centre was in the memory but not in the latest
    # scan; the planner spun on the spot and hit it.
    cfg = deployed_settings()
    c = PlanningController(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal(np.array([-1., 0.]))                       # goal behind: a big turn is needed
    beside = Lidar(np.array([[0., .19], [.02, .19], [-.02, .19]]), np.zeros(3), 0.)
    c.step(np.zeros(3), View([beside], np.zeros(3), cfg, 0.), 0.)        # seen once, remembered
    empty = Lidar(np.empty((0, 2)), np.zeros(3), .05)
    v, w = c.step(np.zeros(3), View([empty], np.zeros(3), cfg, 0.), .05)  # latest scan misses it
    assert w == 0. and v <= 0., (v, w, c.reason)
    assert c.state == 'BACKUP' and 'Remembered obstacle' in c.reason


def test_turns_on_the_spot_once_the_memory_is_clear():
    cfg = deployed_settings()
    c = PlanningController(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal(np.array([-1., 0.]))
    empty = Lidar(np.empty((0, 2)), np.zeros(3), 0.)
    v, w = c.step(np.zeros(3), View([empty], np.zeros(3), cfg, 0.), 0.)
    assert v == 0. and abs(w) > .1
