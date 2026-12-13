import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

STOCK = {
    ('controller_server', ''): {
        'controller_plugins': ['FollowPath'], 'progress_checker_plugin': 'progress_checker',
        'goal_checker_plugin': 'goal_checker',
        'progress_checker.plugin': 'nav2_controller::SimpleProgressChecker',
        'progress_checker.required_movement_radius': 0.5, 'progress_checker.movement_time_allowance': 10.0,
        'goal_checker.xy_goal_tolerance': 0.25, 'goal_checker.yaw_goal_tolerance': 0.25,
        'FollowPath.plugin': 'nav2_rotation_shim_controller::RotationShimController',
        'FollowPath.primary_controller': 'teb_local_planner::TebLocalPlannerROS',
        'FollowPath.angular_dist_threshold': 0.785, 'FollowPath.rotate_to_heading_angular_vel': 1.8,
        'FollowPath.max_angular_accel': 3.2, 'FollowPath.footprint_model.type': 'circular',
        'FollowPath.footprint_model.radius': 0.1, 'FollowPath.min_obstacle_dist': 0.1,
        'FollowPath.inflation_dist': 0.1, 'FollowPath.max_vel_x': 0.26, 'FollowPath.max_vel_theta': 1.0,
    },
    ('global_costmap', '/global_costmap'): {
        'robot_radius': 0.1, 'footprint': '[]', 'footprint_padding': 0.01, 'resolution': 0.05,
        'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
        'static_layer.plugin': 'nav2_costmap_2d::StaticLayer', 'obstacle_layer.plugin': 'nav2_costmap_2d::ObstacleLayer',
        'inflation_layer.plugin': 'nav2_costmap_2d::InflationLayer',
        'inflation_layer.inflation_radius': 0.3, 'inflation_layer.cost_scaling_factor': 3.0,
    },
    ('local_costmap', '/local_costmap'): {
        'robot_radius': 0.1, 'footprint': '[]', 'footprint_padding': 0.01, 'resolution': 0.05, 'width': 5, 'height': 5,
        'plugins': ['obstacle_layer', 'inflation_layer'], 'obstacle_layer.plugin': 'nav2_costmap_2d::ObstacleLayer',
        'inflation_layer.plugin': 'nav2_costmap_2d::InflationLayer',
        'inflation_layer.inflation_radius': 0.55, 'inflation_layer.cost_scaling_factor': 3.0,
    },
    ('amcl', ''): {
        'update_min_d': 0.25, 'update_min_a': 0.2, 'min_particles': 500, 'max_particles': 2000,
        'laser_likelihood_max_dist': 2.0, 'max_beams': 60,
    },
}


def reject_small_turn_updates(params):
    for p in params:
        if p.name == 'update_min_a' and p.value < 0.05:
            return SetParametersResult(successful=False, reason='update_min_a too small (fake rule)')
    return SetParametersResult(successful=True)



STOCK_KEYS = {}
for (n, ns), p in STOCK.items():
    STOCK_KEYS[n] = list(p)
