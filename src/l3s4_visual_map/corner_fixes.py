COSTMAPS = ['global_costmap/global_costmap', 'local_costmap/local_costmap']
FOOTPRINT = '[[0.1225, 0.1225], [0.1225, -0.1225], [-0.1225, -0.1225], [-0.1225, 0.1225]]'
CORNER_RADIUS = 0.173

FIXES = {
    'progress': (
        'Progress checker: a slow turn at a corner no longer counts as "failed to make progress" '
        '(the recording shows ~0.11 rad/s on the spot, so a U-turn takes ~28 s)',
        [('controller_server', 'PROGRESS.movement_time_allowance', 30.0),
         ('controller_server', 'PROGRESS.required_movement_radius', 0.2)]),
    'inflation': (
        'Both costmaps get the same inflation, so the path keeps to the middle of the corridor',
        [(costmap, 'INFLATION.inflation_radius', 0.5) for costmap in COSTMAPS]
        + [(costmap, 'INFLATION.cost_scaling_factor', 3.0) for costmap in COSTMAPS]),
    'footprint': (
        'Both costmaps use the real 24.5 cm square rover instead of a 10 cm circle',
        [(costmap, 'footprint', FOOTPRINT) for costmap in COSTMAPS]),
    'localization': (
        'AMCL corrects the pose every 10 cm or 0.1 rad, so also during turns',
        [('amcl', 'update_min_d', 0.1), ('amcl', 'update_min_a', 0.1)]),
}

FILE_ONLY_FIXES = {
    'turn_accel': (
        'Turn commands may jump straight to full speed instead of creeping up from the slow measured turn rate',
        [('controller_server', 'CONTROLLER.max_angular_accel', 40.0),
         ('controller_server', 'CONTROLLER.acc_lim_theta', 40.0),
         ('controller_server', 'CONTROLLER.decel_lim_theta', -40.0)]),
    'teb_footprint': (
        'TEB plans with a circle around the rover corners (0.17 m) instead of 0.10 m; needs a relaunch',
        [('controller_server', 'CONTROLLER.footprint_model.type', 'circular'),
         ('controller_server', 'CONTROLLER.footprint_model.radius', 0.17),
         ('controller_server', 'CONTROLLER.min_obstacle_dist', 0.05)]),
}
