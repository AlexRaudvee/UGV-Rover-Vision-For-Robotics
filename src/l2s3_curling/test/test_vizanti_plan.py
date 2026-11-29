"""The planner's Vizanti message, end to end: simulated plan -> JSON -> football_field.js.

Needs Node.js for the browser half (skipped without it); no ROS.
"""
import json
import math
from pathlib import Path
import shutil
import subprocess

import numpy as np
import pytest

from l2s3_curling.grid_planner import GridSettings, PlanningController, plan_message
from l2s3_curling.planner import View
from test_cluttered_goal import GOAL, deployed_settings
from sim_field import LAYOUTS, Lidar

MODULE = (Path(__file__).resolve().parents[2] / 'ugv_else' / 'vizanti' / 'vizanti_server' /
          'public' / 'js' / 'modules' / 'football_field.js')


def replanned_messages(world, seconds=25., dt=.05):
    """plan_message() output (identity map transform) for every new plan of a simulated run."""
    cfg = deployed_settings()
    c = PlanningController(cfg, GridSettings())
    c.start(np.zeros(3), 0.)
    c.set_goal(GOAL)
    pose, v, w, seen, messages = np.zeros(3), 0., 0., None, []
    for i in range(int(seconds / dt)):
        now = i * dt
        v, w = c.step(pose, View([Lidar(world, pose, now)], pose, cfg, 0.), now, w, v)
        route, plan = plan_message(c, lambda points: np.asarray(points, float).reshape(-1, 2).tolist())
        if plan is not None and plan['number'] != seen:
            seen = plan['number']
            messages.append(dict(route=route, plan=plan))
        pose = pose + np.array([v * math.cos(pose[2]) * dt, v * math.sin(pose[2]) * dt, w * dt])
        if not c.active:
            break
    return messages


def test_messages_are_json_and_number_each_plan():
    messages = replanned_messages(LAYOUTS['cup_open_at_back'])
    numbers = [m['plan']['number'] for m in messages]
    assert numbers == sorted(numbers) and len(numbers) >= 5
    assert messages[0]['plan']['reason'] == 'first plan'
    reasons = {m['plan']['reason'] for m in messages}
    assert 'periodic' in reasons
    for m in messages:
        decoded = json.loads(json.dumps(m, allow_nan=False))
        assert len(decoded['route']) >= 1 and decoded['plan']['obstacles']
        assert len(decoded['plan']['obstacles']) <= 600
    assert len(json.dumps(messages[-1])) < 40_000          # 10 Hz over rosbridge


def test_replan_reason_when_a_new_scan_blocks_the_route():
    # A box appears on the planned route after the first plan.
    cfg = deployed_settings()
    c = PlanningController(cfg, GridSettings())
    c.start(np.zeros(3), 0.)
    c.set_goal(GOAL)
    pose = np.zeros(3)
    c.step(pose, View([Lidar(np.empty((0, 2)), pose, 0.)], pose, cfg, 0.), 0.)
    first = c.route_info['plan']
    from test_curling_gap import box
    c.step(pose, View([Lidar(box(1.5, 0.), pose, .05)], pose, cfg, 0.), .05)
    assert c.route_info['plan'] == first + 1
    assert c.route_info['reason'] == 'new scan blocks the route'


@pytest.mark.skipif(shutil.which('node') is None or not MODULE.exists(), reason='needs Node.js and Vizanti sources')
def test_vizanti_parses_the_planner_messages(tmp_path):
    messages = replanned_messages(LAYOUTS['cup_open_at_back'])
    source = MODULE.read_text(encoding='utf-8').replace(
        "import {rosbridge} from './rosbridge.js';", 'const rosbridge = {};')
    (tmp_path / 'football_field.mjs').write_text(source, encoding='utf-8')
    (tmp_path / 'messages.json').write_text(json.dumps(messages), encoding='utf-8')
    (tmp_path / 'check.mjs').write_text('''
import {readFileSync} from 'node:fs';
const field = await import('./football_field.mjs');
const messages = JSON.parse(readFileSync(new URL('./messages.json', import.meta.url), 'utf8'));
const out = messages.map(m => {
  const plan = field.planVisual(m);
  return plan && {number: plan.number, points: plan.route.length, obstacles: plan.obstacles.length,
                  summary: field.planSummary(plan)};
});
console.log(JSON.stringify(out));
''', encoding='utf-8')
    result = subprocess.run(['node', str(tmp_path / 'check.mjs')], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr
    parsed = json.loads(result.stdout)
    assert all(p is not None for p in parsed)
    for message, plan in zip(messages, parsed):
        assert plan['number'] == message['plan']['number']
        assert plan['points'] == len(message['route'])
        assert plan['obstacles'] == len(message['plan']['obstacles'])
        assert plan['summary'].startswith(f"Plan #{plan['number']} ")
