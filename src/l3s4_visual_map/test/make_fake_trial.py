import math
import sys
import uuid

import rosbag2_py
from rclpy.serialization import serialize_message
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log

out = sys.argv[1]
writer = rosbag2_py.SequentialWriter()
writer.open(rosbag2_py.StorageOptions(uri=out, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
topics = {'/amcl_pose': 'geometry_msgs/msg/PoseWithCovarianceStamped', '/odom': 'nav_msgs/msg/Odometry',
          '/goal_pose': 'geometry_msgs/msg/PoseStamped', '/rosout': 'rcl_interfaces/msg/Log',
          '/navigate_to_pose/_action/status': 'action_msgs/msg/GoalStatusArray'}
for name, kind in topics.items():
    writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=kind, serialization_format='cdr'))

T0 = 1_700_000_000.0


def write(topic, msg, t):
    writer.write(topic, serialize_message(msg), int((T0 + t) * 1e9))


def status(goal_id, code, t):
    msg = GoalStatusArray()
    s = GoalStatus()
    s.goal_info.goal_id.uuid = list(goal_id)
    s.status = code
    msg.status_list = [s]
    write('/navigate_to_pose/_action/status', msg, t)


def log(text, t, name='controller_server'):
    msg = Log()
    msg.name, msg.msg, msg.level = name, text, 30
    write('/rosout', msg, t)


route = [(0.9, 0.3), (0.9, 2.3), (2.1, 2.3), (2.1, 0.8), (3.5, 0.8), (3.5, 2.6)]
goals = [(2.1, 2.3, 'SUCCEEDED'), (3.5, 2.6, 'ABORTED')]
t, x, y, yaw = 0.0, *route[0], 0.0
goal_ids = [uuid.uuid4().bytes for _ in goals]
gp = PoseStamped()
gp.pose.position.x, gp.pose.position.y = goals[0][:2]
write('/goal_pose', gp, 1.0)
status(goal_ids[0], 2, 1.2)
for i, (a, b) in enumerate(zip(route, route[1:])):
    if i == 3:
        status(goal_ids[0], 4, t)
        gp = PoseStamped()
        gp.pose.position.x, gp.pose.position.y = goals[1][:2]
        write('/goal_pose', gp, t + .5)
        status(goal_ids[1], 2, t + .7)
        t += 1
    length = math.dist(a, b)
    heading = math.atan2(b[1] - a[1], a[0] * 0 + b[0] - a[0])
    steps = int(length / .2 * 20)
    for k in range(steps):
        s = k / steps
        x, y, yaw = a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1]), heading
        odom = Odometry()
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        odom.twist.twist.linear.x = .2
        write('/odom', odom, t)
        if k % 10 == 0:
            amcl = PoseWithCovarianceStamped()
            amcl.pose.pose = odom.pose.pose
            write('/amcl_pose', amcl, t)
        t += .05
    if i == 1:
        for k in range(300):
            write('/odom', odom, t)
            if k == 100:
                log('Failed to make progress', t)
            if k == 160:
                log('Running spin', t, 'behavior_server')
            t += .05
log('Failed to make progress', t)
status(goal_ids[1], 6, t + .5)
log('Goal failed', t + .5, 'bt_navigator')
del writer
print('fake trial written', out)
