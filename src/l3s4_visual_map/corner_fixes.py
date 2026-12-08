COSTMAPS = ['global_costmap/global_costmap', 'local_costmap/local_costmap']
FOOTPRINT = '[[0.1225, 0.1225], [0.1225, -0.1225], [-0.1225, -0.1225], [-0.1225, 0.1225]]'
CORNER_RADIUS = 0.173

FIXES = {
    'progress': (
        'Progress checker: a slow turn at a corner no longer counts as "failed to make progress"',
        [('controller_server', 'PROGRESS.movement_time_allowance', 20.0),
         ('controller_server', 'PROGRESS.required_movement_radius', 0.2)]),
    'inflation': (
        'Both costmaps get the same inflation, so the path keeps to the middle of the corridor',
        [(costmap, 'INFLATION.inflation_radius', 0.5) for costmap in COSTMAPS]
        + [(costmap, 'INFLATION.cost_scaling_factor', 3.0) for costmap in COSTMAPS]),
    'footprint': (
        'Both costmaps use the real 24.5 cm square rover instead of a 10 cm circle',
        [(costmap, 'footprint', FOOTPRINT) for costmap in COSTMAPS]),
    'turning': (
        'Rotation shim turns on the spot more slowly: less wheel slip, AMCL keeps up',
        [('controller_server', 'CONTROLLER.rotate_to_heading_angular_vel', 0.8),
         ('controller_server', 'CONTROLLER.max_angular_accel', 1.6)]),
    'localization': (
        'AMCL corrects the pose every 10 cm or 0.1 rad, so also during turns',
        [('amcl', 'update_min_d', 0.1), ('amcl', 'update_min_a', 0.1)]),
}

FILE_ONLY_FIXES = {
    'teb_footprint': (
        'TEB plans with a circle around the rover corners (0.17 m) instead of 0.10 m; needs a relaunch',
        [('controller_server', 'CONTROLLER.footprint_model.type', 'circular'),
         ('controller_server', 'CONTROLLER.footprint_model.radius', 0.17),
         ('controller_server', 'CONTROLLER.min_obstacle_dist', 0.05)]),
}
