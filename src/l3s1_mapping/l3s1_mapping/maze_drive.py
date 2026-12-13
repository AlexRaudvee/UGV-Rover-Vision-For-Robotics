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
import numpy as np
from scipy import ndimage
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .maze_route import blocked_cells, load_map, map_cell, search_grid


SENSORS = {'/scan_filtered': LaserScan, '/odom_rf2o': Odometry, '/imu/estimation': Imu}
HALF_LENGTH = 0.1225
HALF_WIDTH = 0.1175


class MazeDrive(Node):
    def __init__(self, exploring=False):
        super().__init__('maze_explore' if exploring else 'maze_drive')
        self.goal = None
        self.sensor_times = {}
        self.busy = False
        self.driving = False
        self.goal_handle = None
        self.retries = 0
        self.retry_timer = None
        self.rerouting = None
        self.current_path = None
        self.turn_gain = 1.0 if exploring else self.declare_parameter('turn_gain', 3.0).value
        self.max_turn = 0.40 if exploring else self.declare_parameter('max_turn', 1.0).value
        self.max_retries = 0 if exploring else self.declare_parameter('max_retries', 3).value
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
            pixels, free, self.resolution, self.origin = load_map(Path(map_file))
            self.blocked = blocked_cells(free, self.resolution, radius)
            self.wall_dist = ndimage.distance_transform_edt(pixels[::-1] >= 100) * self.resolution
            self.last_scan = None
            self.skip_initial_pose = False
            self.pose_timer = None
            self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            self.create_subscription(LaserScan, '/scan_filtered', lambda m: setattr(self, 'last_scan', m),
                                     qos_profile_sensor_data)
            self.raw_scan = None
            self.raw_scan_time = -math.inf
            self.lidar_in_base = None
            self.last_reroute = -math.inf
            self.live_radius = self.declare_parameter('live_obstacle_radius', 0.15).value
            self.create_subscription(LaserScan, '/scan', self.store_raw_scan, qos_profile_sensor_data)
            self.create_timer(0.5, self.watch_route)
            self.create_subscription(PoseStamped, '/maze/goal', self.preview, 10)
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initial_pose, 10)
            self.get_logger().info(f'Ready to preview {self.algorithm} routes on {map_file}')

    def watch_sensor(self, topic):
        def received(message):
            age = (self.get_clock().now() - Time.from_msg(message.header.stamp)).nanoseconds / 1e9
            if -0.05 <= age <= 0.5:
                self.sensor_times[topic] = time.monotonic() - max(age, 0)
        return received

    def store_raw_scan(self, message):
        self.raw_scan = message
        self.raw_scan_time = time.monotonic()

    def lidar_points_in_map(self, max_range):
        scan = self.raw_scan
        if scan is None or time.monotonic() - self.raw_scan_time > 0.5:
            return None
        try:
            if self.lidar_in_base is None:
                lidar = self.tf.lookup_transform('base_footprint', scan.header.frame_id, Time()).transform
                self.lidar_in_base = (lidar.translation.x, lidar.translation.y, self.yaw_of(lidar.rotation))
            base = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        except TransformException:
            return None
        lx, ly, lyaw = self.lidar_in_base
        r = np.array(scan.ranges)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > 0.02) & (r < max_range)
        x = lx + r[ok] * np.cos(a[ok] + lyaw)
        y = ly + r[ok] * np.sin(a[ok] + lyaw)
        outside = (np.abs(x) > HALF_LENGTH) | (np.abs(y) > HALF_WIDTH)
        x, y = x[outside], y[outside]
        yaw = self.yaw_of(base.rotation)
        return (base.translation.x + math.cos(yaw) * x - math.sin(yaw) * y,
                base.translation.y + math.sin(yaw) * x + math.cos(yaw) * y,
                base.translation.x, base.translation.y)

    @staticmethod
    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def route_blocked(self):
        seen = self.lidar_points_in_map(1.5)
        if seen is None or self.current_path is None or len(self.current_path) < 2:
            return None
        mx, my, bx, by = seen
        i = int(np.argmin(np.hypot(self.current_path[:, 0] - bx, self.current_path[:, 1] - by)))
        ahead = self.current_path[i:i + 20]
        if len(ahead) < 2 or len(mx) == 0:
            return None
        d = np.min(np.hypot(mx[:, None] - ahead[None, :, 0], my[:, None] - ahead[None, :, 1]), axis=1)
        near = d < 0.12
        if near.sum() < 4:
            return None
        return f'{int(near.sum())} lidar points within 12 cm of the next metre of the route'

    def live_blocked(self):
        seen = self.lidar_points_in_map(2.5)
        if seen is None:
            return None
        mx, my, _, _ = seen
        grid = np.zeros(self.blocked.shape, bool)
        for px, py in zip(mx, my):
            try:
                grid[map_cell((px, py), grid.shape, self.resolution, self.origin)] = True
            except ValueError:
                pass
        r = int(math.ceil(self.live_radius / self.resolution))
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        return ndimage.binary_dilation(grid, structure=(xx ** 2 + yy ** 2) <= r * r)

    def watch_route(self):
        if not (self.driving and self.goal_handle is not None) or self.rerouting is not None:
            return
        if time.monotonic() - self.last_reroute < 3.0:
            return
        reason = self.route_blocked()
        if reason is None:
            return
        self.last_reroute = time.monotonic()
        try:
            path = self.plan(self.goal, live=True)
        except ValueError as exc:
            self.get_logger().warning(f'Obstacle on the route ({reason}) but no way around it: {exc}. Keeping the route.')
            return
        self.get_logger().info(f'Obstacle on the route ({reason}): switching to a new path around it')
        self.rerouting = path
        self.goal_handle.cancel_goal_async()

    def stale_sensors(self):
        now = time.monotonic()
        return [topic for topic in SENSORS if now - self.sensor_times.get(topic, -math.inf) >= 0.6]

    def initial_pose(self, _message):
        if self.skip_initial_pose:
            self.skip_initial_pose = False
            return
        self.goal = None
        self.clear_path()
        self.cancel()
        if hasattr(self, 'pose_timer'):
            if self.pose_timer is not None:
                self.destroy_timer(self.pose_timer)
            self.pose_timer = self.create_timer(1.0, self.refine_after_arrow)

    def refine_after_arrow(self):
        self.destroy_timer(self.pose_timer)
        self.pose_timer = None
        if not self.refine_pose(0.50, math.radians(25)):
            self.get_logger().warning('Set the green arrow again, closer to where the rover really is.')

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

    def plan(self, goal, live=False):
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
        blocked = self.blocked
        if live:
            seen = self.live_blocked()
            if seen is None:
                raise ValueError('no fresh lidar scan')
            blocked = blocked | seen
            blocked[start] = False
            if blocked[end]:
                raise ValueError('the goal is next to something the lidar sees')
        cells, _ = search_grid(blocked, start, end, self.algorithm)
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
            self.plan(self.goal)
        except ValueError as exc:
            response.message = str(exc)
            return response
        self.retries = 0
        self.busy = self.driving = True
        self.retry_timer = self.create_timer(0.1, self.start_checked)
        response.success = True
        response.message = 'Checking the position against the lidar, then sending the route to Nav2 FollowPath'
        return response

    def start_checked(self):
        self.destroy_timer(self.retry_timer)
        self.retry_timer = None
        if not self.driving:
            self.finish('Route canceled')
            return
        if not self.refine_pose(0.50, math.radians(25)):
            self.finish('Not started: the lidar does not match the map here. Set the green arrow again, closer to the rover.')
            return
        self.retry_timer = self.create_timer(1.0, self.replan)

    def follow(self, path):
        self.current_path = np.array([[p.pose.position.x, p.pose.position.y] for p in path.poses])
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
        if self.rerouting is not None:
            path, self.rerouting = self.rerouting, None
            if self.driving and status != GoalStatus.STATUS_SUCCEEDED:
                self.goal_handle = None
                self.follow(path)
                return
        if status == GoalStatus.STATUS_ABORTED and self.driving and self.retries < self.max_retries:
            self.retries += 1
            self.goal_handle = None
            self.velocity_pub.publish(Twist())
            self.get_logger().warning(
                f'Nav2 aborted the route. Retry {self.retries} of {self.max_retries} in 2 s from the current pose')
            self.retry_timer = self.create_timer(2.0, self.retry)
            return
        self.finish({
            GoalStatus.STATUS_SUCCEEDED: 'Goal reached',
            GoalStatus.STATUS_CANCELED: 'Route canceled',
            GoalStatus.STATUS_ABORTED: 'Nav2 aborted the route. Check the controller and costmap.',
        }.get(status, f'Nav2 ended the route with status {status}'))

    def retry(self):
        self.destroy_timer(self.retry_timer)
        self.retry_timer = None
        if not self.driving:
            self.finish('Route canceled')
            return
        self.refine_pose()
        self.retry_timer = self.create_timer(1.0, self.replan)

    def replan(self):
        self.destroy_timer(self.retry_timer)
        self.retry_timer = None
        if not self.driving:
            self.finish('Route canceled')
            return
        try:
            path = self.plan(self.goal)
        except ValueError as exc:
            self.finish(f'Could not plan the route: {exc}')
            return
        self.follow(path)

    def refine_pose(self, span=0.30, tspan=math.radians(15)):
        scan = self.last_scan
        try:
            base = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
            lidar = self.tf.lookup_transform('base_footprint', scan.header.frame_id, Time()).transform
        except (TransformException, AttributeError):
            self.get_logger().warning('Position check skipped: no scan or transform')
            return False

        def yaw_of(q):
            return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        bx, by, byaw = base.translation.x, base.translation.y, yaw_of(base.rotation)
        lyaw = yaw_of(lidar.rotation)
        r = np.array(scan.ranges)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, 6.0))
        px = lidar.translation.x + r[ok] * np.cos(a[ok] + lyaw)
        py = lidar.translation.y + r[ok] * np.sin(a[ok] + lyaw)
        ox, oy = self.origin[0], self.origin[1]
        h, w = self.wall_dist.shape

        def score(x, y, t):
            x, y, t = x[:, None], y[:, None], t[:, None]
            c = np.clip(((x + np.cos(t) * px - np.sin(t) * py - ox) / self.resolution).astype(int), 0, w - 1)
            rr = np.clip(((y + np.sin(t) * px + np.cos(t) * py - oy) / self.resolution).astype(int), 0, h - 1)
            d = self.wall_dist[rr, c]
            return np.minimum(d, 0.2).mean(axis=1), (d < 0.10).mean(axis=1)

        def search(cx, cy, ct, span, step, tspan, tstep):
            g = np.arange(-span, span + 1e-9, step)
            gt = np.arange(-tspan, tspan + 1e-9, tstep)
            x, y, t = (v.ravel() for v in np.meshgrid(cx + g, cy + g, ct + gt, indexing='ij'))
            i = int(np.argmin(score(x, y, t)[0]))
            return x[i], y[i], t[i]
        x, y, t = search(bx, by, byaw, span, 0.05, tspan, math.radians(2.5))
        x, y, t = search(x, y, t, 0.05, 0.01, math.radians(2.5), math.radians(0.5))
        before = score(np.array([bx]), np.array([by]), np.array([byaw]))[1][0]
        after = score(np.array([x]), np.array([y]), np.array([t]))[1][0]
        moved, turned = math.hypot(x - bx, y - by), math.degrees(t - byaw)
        at_edge = (abs(x - bx) > 0.9 * span or abs(y - by) > 0.9 * span
                   or abs(math.radians(turned)) > 0.9 * tspan)
        if after < 0.8 or at_edge:
            self.get_logger().warning(
                f'Position check: no reliable match ({before * 100:.0f}% of lidar on walls now, best {after * 100:.0f}% '
                f'at {moved * 100:.0f} cm / {turned:+.0f} deg away). Position left unchanged.')
            return False
        if moved < 0.02 and abs(turned) < 1.0:
            self.get_logger().info(f'Position check: kept ({before * 100:.0f}% of lidar on walls)')
            return True
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(t / 2), math.cos(t / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.03 ** 2
        cov[35] = math.radians(2) ** 2
        msg.pose.covariance = cov
        self.skip_initial_pose = True
        self.initial_pub.publish(msg)
        self.get_logger().info(f'Position refined: moved {moved * 100:.0f} cm, turned {turned:+.1f} deg, '
                               f'lidar on walls {before * 100:.0f}% -> {after * 100:.0f}%')
        return True

    def finish(self, message):
        self.driving = self.busy = False
        self.goal_handle = None
        self.velocity_pub.publish(Twist())
        self.get_logger().info(message)

    def cancel(self):
        self.rerouting = None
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
        linear, angular = command.linear.x, command.angular.z * self.turn_gain
        if not (math.isfinite(linear) and math.isfinite(angular)):
            self.cancel()
            return
        scale = max(1.0, abs(linear) / 0.10, abs(angular) / self.max_turn)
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
