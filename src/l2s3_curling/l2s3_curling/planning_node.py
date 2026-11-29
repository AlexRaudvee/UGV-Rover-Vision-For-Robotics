"""ROS node for the grid path-planning controller (grid_planner.PlanningController).

A parallel alternative to `controller` (node.py + planner.py), which is unchanged. It reuses
everything in CurlingControllerNode (inputs, EKF goal guidance, arrival, relocalization,
status, services, Vizanti overlays) and replaces only the controller. It keeps the node name
`curling_controller`, so /curling_controller/start, /stop and /status work as before. Run
one or the other, never both: the second would see another publisher on the command topic
and fault.

Extra parameters: every GridSettings field as `grid_<name>` (config/planning.yaml).
`~/planned_path` carries the whole planned route in the map frame instead of the short
command preview; it is also on `~/route`.
"""
from dataclasses import fields
import math
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import ParameterDescriptor
import numpy as np
import rclpy

from .grid_planner import GridSettings, PlanningController, plan_message
from .node import CurlingControllerNode
from .planner import rotation


class PlanningControllerNode(CurlingControllerNode):
    def __init__(self):
        super().__init__()
        for f in fields(GridSettings):
            self.declare_parameter('grid_' + f.name, f.default, ParameterDescriptor(read_only=True))
        grid = GridSettings(**{f.name: self.value('grid_' + f.name) for f in fields(GridSettings)})
        self.controller = PlanningController(self.controller.cfg, grid)
        self.route_publisher = self.create_publisher(Path, '~/route', 1)
        self.get_logger().info('IDLE: grid path planner (not the reactive bypass controller). '
                               f'{grid.resolution:.2f} m cells, {grid.memory_s:.0f} s obstacle memory. '
                               'Start service required.')

    def to_map(self, visualization, points):
        """Motion-frame points placed on the FUSED pose, as the command preview is; None if stale."""
        fused = visualization.get('fused_pose')
        if (fused is None or not self.controller.active or not visualization.get('local_fresh')
                or self.navigation_anchor is None):
            return None
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        moved = (points - self.pose[:2]) @ rotation(fused[2] - self.pose[2]).T + np.array(fused[:2])
        return np.round(moved, 3).tolist()

    def motion_visualization(self):
        result = super().motion_visualization()
        result['route'], result['plan'] = plan_message(self.controller, lambda points: self.to_map(result, points))
        result['route_info'] = self.controller.route_info or None
        return result

    def publish_motion_path(self, visualization):
        route = visualization.get('route')
        if not route or len(route) < 2:
            super().publish_motion_path(visualization)
            self.route_publisher.publish(Path(header=self.path_header()))
            return
        path = Path(header=self.path_header())
        for a, b in zip(route, route[1:] + [route[-1]]):
            item = PoseStamped(header=path.header)
            item.pose.position.x, item.pose.position.y = a
            heading = math.atan2(b[1] - a[1], b[0] - a[0]) if a != b else 0.
            item.pose.orientation.z, item.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
            path.poses.append(item)
        self.path.publish(path)
        self.route_publisher.publish(path)

    def path_header(self):
        path = Path()
        path.header.frame_id = self.value('ekf_frame')
        path.header.stamp = self.get_clock().now().to_msg()
        return path.header


def main(args=None):
    rclpy.init(args=args)
    node = PlanningControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.controller.active:
            node.send(0., 0.)
        node.stop_music()
        node.end_relocalization('shutdown', time.monotonic(), resume=False)
        if node.decision_log is not None:
            node.decision_log.close()
        node.destroy_node()
        rclpy.try_shutdown()
