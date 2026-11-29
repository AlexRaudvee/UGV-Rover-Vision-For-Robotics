"""When to search once more before finishing on an uncertain FUSED pose; no ROS."""
import pytest

from l2s3_curling.planner import final_uncertainty_reason, second_search_reason

FIRST = {'outcome': 'timeout', 'purpose': 'final_approach'}


def report(position=.03, heading=3.):
    return {'sigma_position_m': position, 'sigma_heading_deg': heading}


def reason(distance=.05, last=FIRST, **pose):
    return second_search_reason(distance, .08, report(**pose), last, .05, 8.)


def test_confident_pose_finishes_after_the_first_search():
    assert reason() == ''


@pytest.mark.parametrize('pose, text', [(dict(position=.09), 'position sigma'),
                                        (dict(heading=12.), 'heading sigma')])
def test_uncertain_pose_searches_once_more(pose, text):
    assert text in reason(**pose)


def test_only_one_extra_search():
    assert reason(last={'outcome': 'timeout', 'purpose': 'second_search'}, position=.3) == ''


@pytest.mark.parametrize('last', [None, {'outcome': 'timeout'}, {'outcome': 'operator_stop', 'purpose': 'final_approach'}])
def test_no_extra_search_without_a_completed_final_approach_search(last):
    assert reason(last=last, position=.3) == ''


def test_no_extra_search_outside_the_goal_tolerance():
    assert reason(distance=.081, position=.3) == ''
    assert reason(distance=.08, position=.3) != ''


def test_reason_lists_both_limits():
    text = final_uncertainty_reason(report(.09, 12.), .05, 8.)
    assert 'position sigma 0.090 m > 0.050 m' in text and 'heading sigma 12.0 deg > 8.0 deg' in text
