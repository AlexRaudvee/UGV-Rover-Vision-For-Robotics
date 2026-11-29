"""EKF while stopped at a curling target with one or two markers in view (no ROS).

From the targets, tag 5 in the goal is usually the only marker large enough to
decode (10-31 px); the edge tags are 2-10 px except tag 3/4 from targets 4/5.
One range+bearing cannot see a rotation of the rover about that marker (position
moves on a circle around it while the heading turns with it), so a heading error
becomes a position error of about range * heading error that the stop does not fix.
"""

import math

import numpy as np
import pytest
import yaml
from pathlib import Path

from l2s2_localisation.ekf import MarkerEKF
from l2s2_localisation.triangulation import Landmark, wrap

MAP = Path(__file__).resolve().parents[1] / 'config' / 'marker_map.yaml'
TAGS = {int(label.rsplit(':', 1)[1]): tuple(xy)
        for label, xy in yaml.safe_load(MAP.read_text())['markers'].items()}
FOCAL, SIZE = 289.1, 0.14
START = (-3.25, 0.)
TARGETS = {1: (3.20, 0.00), 2: (3.90, 1.10), 4: (2.85, 2.00)}
GOAL_TOLERANCE = .08


def see(pose, tag):
    x, y = TAGS[tag]
    d = math.hypot(x - pose[0], y - pose[1])
    return Landmark(f'APRILTAG_standard41h12:{tag}', (x, y), d,
                    wrap(math.atan2(y - pose[1], x - pose[0]) - pose[2]), FOCAL * SIZE / d)


def stopped_at(target, tags, heading_error_deg, seconds=8., rate=20.):
    """Start the EKF wrong by a rotation about tag 5 (the error tag 5 alone cannot see)."""
    true = np.array([*TARGETS[target], math.atan2(TARGETS[target][1], TARGETS[target][0] - START[0])])
    delta = math.radians(heading_error_deg)
    c, s = math.cos(delta), math.sin(delta)
    marker = np.array(TAGS[5])
    wrong = marker + np.array([[c, -s], [s, c]]) @ (true[:2] - marker)
    ekf = MarkerEKF()
    ekf.initialise([*wrong, true[2] + delta], .15, 5.)
    for _ in range(int(seconds * rate)):
        ekf.predict(0., 0., 0.)
        for tag in tags:
            ekf.update(see(true, tag))
    return ekf, float(np.linalg.norm(ekf.state[:2] - true[:2]))


@pytest.mark.parametrize('target,other', [(1, 4), (2, 4), (4, 4)])
def test_a_second_marker_removes_the_error(target, other):
    ekf, error = stopped_at(target, (5, other), heading_error_deg=4.)
    assert error < .02
    assert math.sqrt(np.linalg.eigvalsh(ekf.P[:2, :2]).max()) < .02


@pytest.mark.parametrize('target', [1, 2, 4])
def test_one_marker_leaves_rotation_about_it_uncorrected(target):
    ekf, error = stopped_at(target, (5,), heading_error_deg=4.)
    expected = math.dist(TARGETS[target], TAGS[5]) * math.radians(4.)
    # Noise-free measurements, eight seconds standing still: the error stays put.
    assert error == pytest.approx(expected, rel=.15)
    assert error >= GOAL_TOLERANCE * .95


@pytest.mark.parametrize('target', [1, 2, 4])
def test_one_marker_uncertainty_says_so(target):
    """The filter knows: its largest position sigma stays well above a two-marker stop's."""
    ekf, _ = stopped_at(target, (5,), heading_error_deg=4.)
    assert math.sqrt(np.linalg.eigvalsh(ekf.P[:2, :2]).max()) > .04
