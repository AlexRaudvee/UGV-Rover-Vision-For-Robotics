"""Preview the Lab 3 grid route and execute it through Nav2 FollowPath."""

import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as PathMessage
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .maze_route import blocked_cells, load_map, map_cell, search_grid


SENSORS = {'/scan_filtered': LaserScan, '/odom_rf2o': Odometry, '/imu/estimation': Imu}


class MazeDrive(Node):
    def __init__(self, exploring=False):
        super().__init__('maze_explore' if exploring else 'maze_drive')
        self.goal = None
        self.sensor_times = {}
        self.busy = False
        self.driving = False
        self.goal_handle = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.controller = ActionClient(self, FollowPath, '/follow_path')
        self.path_pub = self.create_publisher(
            PathMessage, '/maze/path', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.velocity_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(Twist, '/maze/controller_cmd_vel', self.forward_velocity, 1)
        for topic, message_type in SENSORS.items():
            self.create_subscription(message_type, topic, self.watch_sensor(topic), qos_profile_sensor_data)
        self.create_service(Trigger, '/maze/start', self.start)
        self.create_service(Trigger, '/maze/stop', self.stop)
        self.create_timer(0.1, self.check_sensors)
        if not exploring:
            map_file = self.declare_parameter('map_file', '').value
            self.algorithm = self.declare_parameter('algorithm', 'astar').value
            radius = self.declare_parameter('planning_radius', 0.18).value
            if self.algorithm not in ('astar', 'dijkstra') or not math.isfinite(radius) or radius <= 0:
                raise ValueError('Choose astar or dijkstra and a positive planning radius')
            _, free, self.resolution, self.origin = load_map(Path(map_file))
            self.blocked = blocked_cells(free, self.resolution, radius)
            self.create_subscription(PoseStamped, '/maze/goal', self.preview, 10)
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initial_pose, 10)
            self.get_logger().info(f'Ready to preview {self.algorithm} routes on {map_file}')

    def watch_sensor(self, topic):
        def received(message):
            age = (self.get_clock().now() - Time.from_msg(message.header.stamp)).nanoseconds / 1e9
            if -0.05 <= age <= 0.5:
                self.sensor_times[topic] = time.monotonic() - max(age, 0)
        return received

    def stale_sensors(self):
        now = time.monotonic()
        return [topic for topic in SENSORS if now - self.sensor_times.get(topic, -math.inf) >= 0.6]

    def initial_pose(self, _message):
        self.goal = None
        self.clear_path()
        self.cancel()

    def clear_path(self):
        path = PathMessage()
        path.header.frame_id = 'map'
        self.path_pub.publish(path)

    def current_pose(self):
        stale = self.stale_sensors()
        if stale:
            raise ValueError(f'Waiting for fresh sensor data on {", ".join(stale)}')
        try:
            transform = self.tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException as exc:
            raise ValueError('Waiting for map-to-rover TF. In saved-map mode, set the initial pose in Vizanti.') from exc
        age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
        if age > 0.6:
            raise ValueError('The map-to-rover transform is stale')
        return transform.transform

    def plan(self, goal):
        pose = self.current_pose().translation
        if goal.header.frame_id != 'map':
            raise ValueError('Set the Vizanti fixed frame to map')
        target = goal.pose.position
        yaw = 2 * math.atan2(goal.pose.orientation.z, goal.pose.orientation.w)
        if not all(math.isfinite(value) for value in (target.x, target.y, yaw)):
            raise ValueError('Goal coordinates and heading must be finite')
        start = map_cell((pose.x, pose.y), self.blocked.shape, self.resolution, self.origin)
        end = map_cell((target.x, target.y), self.blocked.shape, self.resolution, self.origin)
        if self.blocked[start] or self.blocked[end]:
            raise ValueError('Start or goal is occupied, unknown or too close to a wall')
        cells, _ = search_grid(self.blocked, start, end, self.algorithm)
        if len(cells) < 2:
            raise ValueError('No route to a different cell with footprint clearance')
        return self.path_message(cells, yaw)

    def cell_position(self, row, col):
        ox, oy, angle = self.origin
        x = (col + 0.5) * self.resolution
        y = (self.blocked.shape[0] - row - 0.5) * self.resolution
        return (ox + math.cos(angle) * x - math.sin(angle) * y,
                oy + math.sin(angle) * x + math.cos(angle) * y)

    def path_message(self, cells, yaw):
        path = PathMessage()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for row, col in cells:
            point = PoseStamped()
            point.header = path.header
            point.pose.position.x, point.pose.position.y = self.cell_position(row, col)
            path.poses.append(point)
        for current, following in zip(path.poses, path.poses[1:]):
            a, b = current.pose.position, following.pose.position
            heading = math.atan2(b.y - a.y, b.x - a.x)
            current.pose.orientation.z = math.sin(heading / 2)
            current.pose.orientation.w = math.cos(heading / 2)
        path.poses[-1].pose.orientation.z = math.sin(yaw / 2)
        path.poses[-1].pose.orientation.w = math.cos(yaw / 2)
        return path

    def preview(self, goal):
        if self.busy:
            self.get_logger().warning('Stop the current route before choosing another goal')
            return
        self.goal = None
        try:
            path = self.plan(goal)
        except ValueError as exc:
            self.clear_path()
            self.get_logger().warning(str(exc))
            return
        self.goal = goal
        self.path_pub.publish(path)
        self.get_logger().info(f'Previewed {len(path.poses)} path cells. Call /maze/start to drive.')

    def start(self, _request, response):
        if self.busy or self.goal is None or not self.controller.server_is_ready():
            response.message = 'Wait for Nav2, finish or stop any active route, and preview a valid goal'
            return response
        try:
            path = self.plan(self.goal)
        except ValueError as exc:
            response.message = str(exc)
            return response
        self.follow(path)
        response.success = True
        response.message = 'Sent the Lab 3 route to Nav2 FollowPath'
        return response

    def follow(self, path):
        self.path_pub.publish(path)
        self.busy = True
        self.driving = True
        self.controller.send_goal_async(FollowPath.Goal(path=path)).add_done_callback(self.accepted)

    def accepted(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.finish('Nav2 rejected the route')
            return
        self.goal_handle.get_result_async().add_done_callback(self.result)
        if not self.driving:
            self.goal_handle.cancel_goal_async()

    def result(self, future):
        status = future.result().status
        self.finish({
            GoalStatus.STATUS_SUCCEEDED: 'Goal reached',
            GoalStatus.STATUS_CANCELED: 'Route canceled',
            GoalStatus.STATUS_ABORTED: 'Nav2 aborted the route. Check the controller and costmap.',
        }.get(status, f'Nav2 ended the route with status {status}'))

    def finish(self, message):
        self.driving = self.busy = False
        self.goal_handle = None
        self.velocity_pub.publish(Twist())
        self.get_logger().info(message)

    def cancel(self):
        if self.busy and self.driving and self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.driving = False
        self.velocity_pub.publish(Twist())

    def stop(self, _request, response):
        self.cancel()
        response.success = True
        response.message = 'Motor command stopped. Any active route is being canceled.'
        return response

    def check_sensors(self):
        if self.driving and self.stale_sensors():
            self.get_logger().warning('Stopped because odometry, IMU or LiDAR data became stale')
            self.cancel()

    def forward_velocity(self, command):
        if not (self.driving and self.goal_handle is not None) or self.stale_sensors():
            return
        linear, angular = command.linear.x, command.angular.z
        if not (math.isfinite(linear) and math.isfinite(angular)):
            self.cancel()
            return
        scale = max(1.0, abs(linear) / 0.10, abs(angular) / 0.40)
        out = Twist()
        out.linear.x = linear / scale
        out.angular.z = angular / scale
        self.velocity_pub.publish(out)


def main():
    rclpy.init()
    node = MazeDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cancel()
            rclpy.shutdown()
        node.destroy_node()
