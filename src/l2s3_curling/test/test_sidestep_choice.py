"""Reactive sidestep choices that moved the rover away from the goal; no ROS.

Found by running 150 random cluttered layouts (occluded LiDAR, 5 % distance error,
3 degrees/metre heading drift): the two layouts below are from that run.
"""
import math

import numpy as np
import pytest

from l2s3_curling.planner import Settings
from test_curling_gap import ROVER, box, started, view
from sim_field import DRIFT, reactive, simulate, summary


def test_unrelated_box_on_one_side_does_not_inflate_that_sidestep():
    # The rover clips the lower corner of a box ahead-left by 2 cm; a second box 0.84 m to
    # the right blocks nothing. Stepping right only has to clear the corner.
    cfg = Settings(**ROVER)
    world = np.vstack([box(.60, .35, size=.40), box(.50, -.84)])
    observed = view(world, cfg=cfg)
    right = observed.side_distance(-1, 0.)
    assert right == pytest.approx(cfg.sidestep_min)          # was 1.07 m: over sidestep_max
    assert observed.bypass(-1, 0.) is not None


def test_sidestep_lane_skips_a_gap_too_narrow_for_the_rover():
    # 20 cm between the route box and a box on the right: too narrow, so the lane is beyond it.
    cfg = Settings(**ROVER)
    world = np.vstack([box(.60, 0., size=.40), box(.60, -.50, size=.40)])
    right = view(world, cfg=cfg).side_distance(-1, 0.)
    assert right > .70 + cfg.half_width + cfg.side_margin


def test_no_back_and_forth_sidesteps_near_the_goal():
    # Used to sidestep 0.78 m left (away from the goal), then back right, four times (84 s).
    world = np.vstack([box(2.38, -.84), box(2.84, .52), box(2.51, .35, size=.40), box(1.29, -.86)])
    run = simulate(world, reactive, **DRIFT)
    assert run['state'] == 'DONE', summary(run)
    assert run['states'].count('TURN_OUT') <= 2
    assert run['time'] < 30.
    assert run['closest'] > 0


def test_sidestep_turn_is_not_stopped_by_a_corner_outside_the_turning_circle():
    # A box corner inside the side margin but outside the turning circle stopped the
    # sidestep turn half way, with the rear blocked: it never moved again (150 s).
    world = np.vstack([box(1.48, -.44, size=.40), box(1.08, -.44, size=.40), box(2.57, -.67, size=.40),
                       box(1.80, -.14), box(1.99, .16)])
    run = simulate(world, reactive, **DRIFT)
    assert run['state'] == 'DONE', summary(run)
    assert run['closest'] > 0


def stopped(cfg, goal, pose, world, at=.0):
    """A controller settled in STOP at `pose`, seeing `world`."""
    from l2s3_curling.planner import Controller
    c = Controller(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal(goal)
    c.change('STOP', at, 'test')
    observed = view(world, pose, cfg)
    c.step(pose, observed, at + .05)
    return c, observed


def test_blocked_close_to_the_goal_keeps_trying_first():
    # Within 0.35 m and blocked: do not give up yet, try to get round.
    cfg = Settings(**ROVER)
    pose = np.array([2.95, 0., 0.])
    c, observed = stopped(cfg, [3.2, 0.], pose, box(3.28, 0., size=.20))
    c.step(pose, observed, .5)
    assert c.state in ('TURN_OUT', 'STOP', 'LOOK') and c.state != 'GOAL_OCCUPIED'


def test_no_gain_for_the_attempt_time_returns_to_the_closest_point_and_finishes():
    # Run 3: 0.20 m from the goal, then sidesteps took it to 0.8 m and it ended there.
    from l2s3_curling.planner import Controller
    cfg = Settings(**ROVER)
    c = Controller(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal([3.2, 0.])
    empty = np.empty((0, 2))
    c.step(np.array([3.0, 0., 0.]), view(empty, (3.0, 0., 0.), cfg), 1., arrival_distance=.20)
    c.change('SIDESTEP', 2., 'sidestepping')
    far = np.array([3.0, .6, -math.pi / 2])                   # 0.63 m off the goal, facing back
    v, w = c.step(far, view(empty, far, cfg), 1. + cfg.final_attempt_s + .1, arrival_distance=.63)
    assert c.state == 'RETURN' and v > 0                       # heading straight back
    at_best = np.array([3.0, .02, -math.pi / 2])
    c.step(at_best, view(empty, at_best, cfg), 50., arrival_distance=.21)
    assert c.state == 'GOAL_OCCUPIED' and 'closest reached 0.20 m' in c.reason


def test_getting_closer_restarts_the_attempt_clock():
    from l2s3_curling.planner import Controller
    cfg = Settings(**ROVER)
    c = Controller(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal([3.2, 0.])
    empty = np.empty((0, 2))
    pose = np.array([2.9, 0., 0.])
    c.step(pose, view(empty, pose, cfg), 1., arrival_distance=.30)
    c.step(pose, view(empty, pose, cfg), 30., arrival_distance=.20)   # 10 cm closer at 30 s
    c.change('STOP', 30., 'blocked')
    c.step(pose, view(empty, pose, cfg), 60., arrival_distance=.20)
    assert c.state != 'RETURN'                                         # only 30 s since the gain


def test_goal_behind_is_faced_instead_of_waiting():
    # Runs 1 and 3 waited for good: the body hides the rays behind the rover.
    cfg = Settings(**ROVER)

    class BlindBehind:
        points = np.empty((0, 2))
        def observed(self, point):
            return point[0] > 0           # nothing behind the rover is observed
        def visible_free(self, point):
            return point[0] > 0
    from l2s3_curling.planner import Controller, View
    c = Controller(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal([-1., 0.])
    c.change('STOP', 0., 'test')
    observed = View([BlindBehind()], np.zeros(3), cfg, 0.)
    c.step(np.zeros(3), observed, .05)
    v, w = c.step(np.zeros(3), observed, .5)
    assert v == 0. and abs(w) > .1 and 'face the goal' in c.reason


def test_far_from_the_goal_a_blocked_route_still_sidesteps():
    cfg = Settings(**ROVER)
    pose = np.zeros(3)
    c, observed = stopped(cfg, [3., 0.], pose, box(.5, 0.))
    c.step(pose, observed, .5)
    assert c.state == 'TURN_OUT'


def test_far_from_the_goal_the_approach_stops_with_room_to_turn():
    # Run 4 stopped 7 cm from tag 0's stand, inside the turning circle, and had to back up.
    cfg = Settings(**dict(ROVER, stop_clearance=.05, emergency_clearance=.03, stop_clearance_far=.25))
    c = started(cfg)
    c.set_goal([5., 0.])
    for face, expected in ((.125 + .30, 'APPROACH'), (.125 + .27, 'STOP')):     # bumper 30 / 27 cm off
        c.change('APPROACH', 0., 'driving')
        c.step(np.zeros(3), view(box(face + .15, 0.), cfg=cfg), .1)
        assert c.state == expected, face
    assert view(box(.125 + .27 + .15, 0.), cfg=cfg).rotation_clear()           # it can turn from there


def test_near_the_goal_the_approach_still_gets_close():
    cfg = Settings(**dict(ROVER, stop_clearance=.05, emergency_clearance=.03, stop_clearance_far=.25))
    c = started(cfg)
    c.set_goal([.9, 0.])
    c.step(np.zeros(3), view(box(.125 + .12 + .15, 0.), cfg=cfg), .1)          # bumper 12 cm off
    assert c.state == 'APPROACH'
