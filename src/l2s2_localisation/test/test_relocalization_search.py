"""Map-directed camera search without hardware."""
import math

import numpy as np
import pytest

from l2s2_localisation.pan_tracking import PanController
from l2s2_localisation.relocalization_search import RelocalizationSearch


def test_one_tag_is_held_then_camera_leaves_it_for_another():
    controller = PanController([1, 2], one_marker='search')
    controller.observe({1: 0.}, 0.)
    controller.tracked_ids = [1]
    search = RelocalizationSearch(100., 'tag', 120.)
    pose = (0., 0., 0.)
    markers = {1: (1., 0.), 2: (0., 1.)}
    assert search.step(controller, 0., pose, markers, {}) == (0., 'relocalize_hold')
    target, mode = search.step(controller, 1.1, pose, markers, {'tag:1': 100.5})
    assert target == 90. and mode == 'relocalize_search'
    assert search.target_id == 2
    controller.observe({2: 5.}, 1.2)
    controller.tracked_ids = [2]
    target, mode = search.step(controller, 1.2, pose, markers, {'tag:1': 100.5})
    assert mode == 'relocalize_hold' and math.isfinite(target)


def test_two_tags_are_held_one_at_a_time_then_select_unaccepted_tag():
    # Holding the midpoint put both tags ~45 degrees off centre, where they are least accurate.
    controller = PanController([1, 2, 3])
    controller.pan = 5.
    controller.observe({1: -25., 2: 15.}, 0.)            # robot angles -20 and +20
    controller.tracked_ids = [1, 2]
    search = RelocalizationSearch(100., 'tag', 120.)
    markers = {1: (1., -.3), 2: (1., .3), 3: (0., 1.)}
    assert search.step(controller, 0., (0., 0., 0.), markers, {}) == (20., 'relocalize_hold')   # nearer the pan
    assert search.step(controller, 1.1, (0., 0., 0.), markers, {}) == (-20., 'relocalize_hold')
    target, mode = search.step(controller, 2.2, (0., 0., 0.), markers, {})
    assert mode == 'relocalize_search' and target == 90.


def test_map_search_commands_the_pan_offset_away_from_the_true_bearing():
    # The head points 13.8 degrees clockwise of the command (29 Nov calibration): to look at a
    # tag at a true 90 degrees, command 103.8.
    controller = PanController([2, 3])
    search = RelocalizationSearch(100., 'tag', 120., pan_offset=-13.8)
    target, mode = search.step(controller, 0., (0., 0., 0.), {2: (0., 1.)}, {})
    assert mode == 'relocalize_search' and target == pytest.approx(103.8)


def test_calibration_helpers():
    from l2s2_localisation.geometry import calibrate_optical, image_angle_deg, off_centre_sigma_scale
    left = np.array([-math.sin(math.radians(40.)), 0., math.cos(math.radians(40.))]) * 2.
    corrected = calibrate_optical(left, 1.079)
    assert image_angle_deg(corrected) == pytest.approx(40. * 1.079)
    assert math.hypot(corrected[0], corrected[2]) == pytest.approx(2.)
    assert image_angle_deg(calibrate_optical([0., 0., 3.], 1.079)) == 0.
    assert off_centre_sigma_scale(10.) == 1. and off_centre_sigma_scale(-45.) == pytest.approx(4.)


def test_no_markers_prefers_last_bearing_then_map_and_fallback_sweep():
    controller = PanController([1, 2])
    search = RelocalizationSearch(100., 'tag', 120., last_bearing=-20.)
    assert search.step(controller, 0., (0., 0., 0.), {2: (0., 1.)}, {}) == (-20., 'relocalize_last_tag')
    controller.pan = -20.
    assert search.step(controller, 1., (0., 0., 0.), {2: (0., 1.)}, {}) == (90., 'relocalize_search')
    controller.pan = 90.
    assert search.step(controller, 2.1, (0., 0., 0.), {2: (0., 1.)}, {})[1] == 'relocalize_search'
    assert search.step(controller, 3.2, (0., 0., 0.), {2: (0., 1.)}, {})[1] == 'relocalize_sweep'
    assert search.step(controller, 3.3, None, {}, {})[1] == 'relocalize_sweep'


def test_tag_beyond_the_pan_limit_is_searched_for_at_the_limit():
    # Curling target 4: the nearest edge tag is about 124 degrees off the heading.
    controller = PanController([4, 5])
    markers = {4: (math.cos(math.radians(124.)), math.sin(math.radians(124.)))}
    wide = RelocalizationSearch(100., 'tag', 120., reach=168.)
    assert wide.step(controller, 0., (0., 0., 0.), markers, {}) == (120., 'relocalize_search')
    assert wide.target_id == 4


def test_without_reach_a_tag_beyond_the_pan_limit_is_only_swept_past():
    controller = PanController([4, 5])
    markers = {4: (math.cos(math.radians(124.)), math.sin(math.radians(124.)))}
    narrow = RelocalizationSearch(100., 'tag', 120.)
    assert narrow.step(controller, 0., (0., 0., 0.), markers, {})[1] == 'relocalize_sweep'
    assert narrow.target_id is None


def test_reach_never_aims_the_camera_past_its_limit():
    controller = PanController([1, 2])
    search = RelocalizationSearch(100., 'tag', 120., reach=168.)
    target, mode = search.step(controller, 0., (0., 0., 0.), {1: (-1., -.1)}, {})   # about -174 deg
    assert mode == 'relocalize_sweep' and abs(target) <= 120.
    target, mode = search.step(controller, .1, (0., 0., 0.), {1: (-1., -.5)}, {})   # about -153 deg
    assert (target, mode) == (-120., 'relocalize_search')
