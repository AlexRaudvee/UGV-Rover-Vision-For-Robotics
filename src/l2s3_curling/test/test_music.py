"""Music integration tests with private ROS topics and a fake host player."""
import os
import json
from pathlib import Path
import socket
import subprocess
import sys
import time

import pytest
import rclpy
from std_srvs.srv import Trigger

from test_ekf_observer import observer
from test_curling_targets import start_synthetic_mission
import l2s3_curling.node as curling_node
from l2s3_curling.planning_node import PlanningControllerNode


def test_separate_planning_controller_loads_music(tmp_path, monkeypatch):
    workspace = tmp_path / 'workspace'
    config_dir = workspace / 'run_logs'
    config_dir.mkdir(parents=True)
    (config_dir / '.rover_music.json').write_text(json.dumps(
        dict(port=1234, token='private-token', delay=10.)))
    monkeypatch.setattr(curling_node, 'get_package_prefix',
                        lambda name: str(workspace / 'install' / name))
    monkeypatch.delenv('ROVER_MUSIC_PORT', raising=False)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    rclpy.init(args=['--ros-args', '-p', 'command_topic:=/music_planner_test/cmd_vel'],
               domain_id=109)
    node = PlanningControllerNode()
    try:
        assert (node.music_port, node.music_token, node.music_delay) == ('1234', 'private-token', 10.)
        actions = []
        monkeypatch.setattr(node, 'music_request', lambda action: actions.append(action) or .25)
        start_synthetic_mission(node, monkeypatch)
        sent = []
        monkeypatch.setattr(node, 'send', lambda v, w: sent.append((v, w)))
        node.tick()
        assert sent == [(0., 0.)]
        node.stop(Trigger.Request(), Trigger.Response())
        assert actions == ['start', 'stop']
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_delay_holds_motion_and_stop_stops_music(observer, monkeypatch):
    node = observer
    node.music_port = '1234'
    node.music_delay = 10.
    calls = []
    monkeypatch.setattr(node, 'music_request', lambda action: calls.append(action) or .25)
    start_synthetic_mission(node, monkeypatch)
    sent = []
    monkeypatch.setattr(node, 'send', lambda v, w: sent.append((v, w)))
    node.tick()
    assert sent == [(0., 0.)]
    assert node.controller.active
    assert calls == ['start']
    node.stop(Trigger.Request(), Trigger.Response())
    assert calls == ['start', 'stop']
    assert not node.music_playing


def test_player_failure_stops_active_mission(observer, monkeypatch):
    node = observer
    node.music_port = '1234'
    node.music_delay = 10.
    monkeypatch.setattr(node, 'music_request', lambda action: .25)
    start_synthetic_mission(node, monkeypatch)
    sent = []
    monkeypatch.setattr(node, 'send', lambda v, w: sent.append((v, w)))
    def request(action):
        if action == 'status':
            raise OSError('player disappeared')
        return 0.
    monkeypatch.setattr(node, 'music_request', request)
    node.music_last_check = 0.
    node.tick()
    assert node.controller.state == 'FAULT'
    assert sent[-1] == (0., 0.)
    assert not node.music_playing


def test_failed_playback_rejects_start(observer, monkeypatch):
    node = observer
    node.music_port = '1234'
    actions = []
    def request(action):
        actions.append(action)
        if action == 'start':
            raise OSError('player unavailable')
    monkeypatch.setattr(node, 'music_request', request)
    with pytest.raises(AssertionError):
        # The shared setup asserts success, so a rejected start raises here.
        start_synthetic_mission(node, monkeypatch)
    assert not node.controller.active
    assert not node.music_playing
    assert actions == ['start', 'stop']


def test_host_player_protocol(tmp_path):
    helper = Path(__file__).resolve().parents[3] / 'scripts' / 'rover_music.py'
    fake = tmp_path / 'ffplay'
    fake.write_text('#!/bin/sh\nexec sleep 60\n')
    fake.chmod(0o755)
    ready = tmp_path / 'port'
    env = dict(os.environ, PATH=str(tmp_path) + os.pathsep + os.environ['PATH'])
    process = subprocess.Popen([sys.executable, str(helper), 'music file.mp3', str(ready), 'secret'], env=env)
    try:
        deadline = time.monotonic() + 5
        while not ready.exists() or not ready.read_text():
            assert process.poll() is None
            assert time.monotonic() < deadline
            time.sleep(.02)
        port = int(ready.read_text())
        def request(command):
            with socket.create_connection(('127.0.0.1', port), timeout=2) as connection:
                connection.sendall((command + '\n').encode())
                return connection.recv(1024).decode().strip()
        assert request('wrong start') == 'error unauthorized'
        assert request('secret start').startswith('ok ')
        assert request('secret status') == 'ok'
        assert request('secret stop') == 'ok'
        assert request('secret status') == 'error playback_stopped'
    finally:
        process.terminate()
        process.wait(timeout=5)
