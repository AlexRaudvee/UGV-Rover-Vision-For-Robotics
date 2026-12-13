"""Ask Nav2's planner server (NavFn) for paths on a list of maps.

jobs.json: [{"name":..., "yaml":..., "start":[x,y], "goal":[x,y]}, ...]
Each map is loaded through /map_server/load_map; we wait until the global
costmap has the new map's size before requesting the path.
"""
import json
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid


def pgm_size(path):
    with open(path, 'rb') as f:
        tokens = []
        while len(tokens) < 4:
            line = f.readline()
            if line.startswith(b'#'):
                continue
            tokens += line.split()
    return int(tokens[1]), int(tokens[2])


class Planner(Node):
    def __init__(self):
        super().__init__('bonus_planner_client')
        self.costmap = None
        self.map_msg = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, 1)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.load = self.create_client(LoadMap, '/map_server/load_map')
        self.action = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')

    def on_costmap(self, msg):
        self.costmap = msg

    def on_map(self, msg):
        self.map_msg = msg

    def spin_until(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if cond():
                return True
        return False

    def pose(self, xy):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.position.y = float(xy[0]), float(xy[1])
        p.pose.orientation.w = 1.0
        return p

    def run(self, job):
        meta = yaml.safe_load(open(job['yaml']))
        img = meta['image'] if meta['image'].startswith('/') else job['yaml'].rsplit('/', 1)[0] + '/' + meta['image']
        w, h = pgm_size(img)
        assert self.load.wait_for_service(timeout_sec=20), 'load_map service missing'
        self.costmap = None
        req = LoadMap.Request()
        req.map_url = job['yaml']
        fut = self.load.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20)
        assert fut.result() is not None and fut.result().result == 0, f'load_map failed for {job["yaml"]}'
        ok = self.spin_until(lambda: self.costmap is not None and self.costmap.info.width == w
                             and self.costmap.info.height == h, 30)
        assert ok, f'costmap did not switch to {w}x{h}'
        self.spin_until(lambda: False, 1.5)  # let inflation settle
        assert self.action.wait_for_server(timeout_sec=20)
        goal = ComputePathToPose.Goal()
        goal.goal = self.pose(job['goal'])
        goal.start = self.pose(job['start'])
        goal.use_start = True
        goal.planner_id = job.get('planner', 'GridBased')
        times, path = [], None
        for _ in range(int(job.get('repeat', 1))):
            send = self.action.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send, timeout_sec=20)
            handle = send.result()
            if handle is None or not handle.accepted:
                return dict(found=False, reason='goal rejected')
            res_f = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_f, timeout_sec=30)
            res = res_f.result()
            if res is None or not res.result.path.poses:
                return dict(found=False, reason=f'no path (status {getattr(res, "status", None)})')
            r = res.result
            times.append(r.planning_time.sec * 1e3 + r.planning_time.nanosec * 1e-6)
            path = [[p.pose.position.x, p.pose.position.y] for p in r.path.poses]
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        times.sort()
        return dict(found=True, length_m=round(length, 3), planning_ms=round(times[len(times) // 2], 2),
                    xy=[[round(x, 4), round(y, 4)] for x, y in path])


def main():
    jobs = json.load(open(sys.argv[1]))
    rclpy.init()
    node = Planner()
    results = {}
    for job in jobs:
        try:
            results[job['name']] = dict(start=job['start'], goal=job['goal'], yaml=job['yaml'],
                                        frame=job.get('frame', 'online'), **node.run(job))
        except AssertionError as e:
            results[job['name']] = dict(start=job['start'], goal=job['goal'], yaml=job['yaml'],
                                        frame=job.get('frame', 'online'), found=False, reason=str(e))
        r = results[job['name']]
        print(job['name'], {k: v for k, v in r.items() if k != 'xy'}, flush=True)
    json.dump(results, open(sys.argv[2], 'w'), indent=1)
    node.destroy_node()
    rclpy.shutdown()


main()
