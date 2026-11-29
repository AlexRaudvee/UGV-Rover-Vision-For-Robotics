"""Obstacles clustered around the curling target; pure planner, no ROS.

Uses the deployed settings from config/controller.yaml. The simulated LiDAR sees
through boxes (no occlusion), so a failure here will also happen on the rover.
Tests marked xfail reproduce known failures; being strict, they fail as XPASS
once the controller handles them.
"""
from dataclasses import fields
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from l2s3_curling.planner import Controller, Settings, rotation
from test_curling_gap import box, view

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'controller.yaml'
GOAL = np.array([3., 0.])


def deployed_settings():
    params = yaml.safe_load(CONFIG.read_text())['curling_controller']['ros__parameters']
    names = {f.name for f in fields(Settings)}
    return Settings(**{k: v for k, v in params.items() if k in names})


def simulate(world, seconds=120., dt=.05):
    """Ideal motion toward GOAL from the origin; returns (states, final pose, controller, closest)."""
    cfg = deployed_settings()
    c = Controller(cfg)
    c.start(np.zeros(3), 0.)
    c.set_goal(GOAL)
    pose, v, w = np.zeros(3), 0., 0.
    states, closest = [], math.inf
    for i in range(int(seconds / dt)):
        v, w = c.step(pose, view(world, pose, cfg), i * dt, w, v)
        pose = pose + np.array([v * math.cos(pose[2]) * dt, v * math.sin(pose[2]) * dt, w * dt])
        local = (world - pose[:2]) @ rotation(pose[2])
        inside = np.maximum(abs(local[:, 0]) - cfg.half_length, abs(local[:, 1]) - cfg.half_width)
        closest = min(closest, float(inside.min()))
        if not states or states[-1] != c.state:
            states.append(c.state)
        if not c.active:
            break
    return states, pose, c, closest


def distance_to_goal(pose):
    return float(np.linalg.norm(GOAL - pose[:2]))


@pytest.mark.parametrize('world', [
    box(1.5, 0.),                                                  # single guard far out
    box(2.4, 0.),                                                  # guard 0.6 m before the goal
    np.vstack([box(2.2, .1), box(2.55, -.35), box(2.55, .55)]),    # three staggered boxes
    np.vstack([box(3., .45), box(3., -.45), box(3.45, 0.)]),       # goal walled on three sides, open towards the rover
], ids=['far_guard', 'near_guard', 'staggered_cluster', 'open_house'])
def test_reaches_goal_through_clutter(world):
    states, pose, c, closest = simulate(world)
    assert c.state == 'DONE', ' -> '.join(states)
    assert distance_to_goal(pose) <= c.cfg.goal_tolerance_m
    assert closest > 0


def test_goal_with_a_box_on_it_is_reported_occupied():
    states, pose, c, closest = simulate(box(3.05, 0.))
    assert c.state == 'GOAL_OCCUPIED'
    assert closest > 0


def test_guard_row_in_front_of_goal_is_passed():
    # Three boxes across the route 0.55 m before the goal: 30 cm openings between them and
    # free space outside them. No sidestep may progress past the goal and gaps are rejected
    # this close to it, so the rover must look around rather than wait (it used to hold
    # here until the mission timeout).
    world = np.vstack([box(2.45, 0.), box(2.45, .6), box(2.45, -.6)])
    states, pose, c, closest = simulate(world, seconds=300.)
    assert c.state == 'DONE', f'{" -> ".join(states)}; {c.reason}; {distance_to_goal(pose):.2f} m away'
    assert 'LOOK' in states
    assert closest > 0


def test_small_box_just_before_a_free_goal_is_driven_around():
    # 20 cm box whose far face is 0.30 m before the goal: the rover (half length 12.5 cm)
    # can sit on the goal with 17 cm to spare. With a 35 cm occupied radius it stopped
    # 0.51 m short in GOAL_OCCUPIED.
    states, pose, c, closest = simulate(box(2.6, 0., size=.20))
    assert c.state == 'DONE', f'{" -> ".join(states)}; {c.reason}; {distance_to_goal(pose):.2f} m away'
    assert closest > 0


@pytest.mark.xfail(strict=True, reason='Reactive limit: going round needs a 1.27 m sidestep '
                   '(> sidestep_max 1.0 m) and there is no map to plan a longer detour; it loops '
                   'LOOK -> ESCAPE -> REJOIN -> STOP')
def test_wall_wider_than_the_sidestep_limit_is_passed():
    world = np.vstack([box(2.45, y) for y in np.arange(-.9, .91, .3)])   # 2.1 m wide
    states, pose, c, closest = simulate(world, seconds=300.)
    assert c.state == 'DONE', f'{c.reason}; {distance_to_goal(pose):.2f} m away'
