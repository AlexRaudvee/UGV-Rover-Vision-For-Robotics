# Assignment 3: 2D LiDAR mapping

The supplied recording is `rosbag/visualisationlab_v5.mcap` (about 7 min 23 s). It contains `/scan`, `/tf`, `/tf_static` and `/odom`. `rosbag/mapping_sqlite` contains just those topics in SQLite format for the installed ROS 2 Humble, whose rosbag installation does not include the MCAP storage plugin. The original recording also contains camera and IMU topics.

The map was produced with ROS 2 Humble `slam_toolbox` in asynchronous mapping mode, using its default parameters (including 0.05 m resolution and `base_footprint`, `odom`, and `map` frames). Nav2's map saver writes the PGM occupancy image and YAML metadata. Grey represents unknown space, light pixels free space, and dark pixels occupied space. Inspect the map against the maze before using it: missing observations and mapping drift may make areas unsuitable for navigation.

To reproduce the map, use three terminals. These commands use a separate localhost-only ROS domain and replay simulated time; do not use them to control the rover. Run from the workspace root.

Terminal 1:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

Terminal 2, after SLAM starts:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
ros2 bag play rosbag/mapping_sqlite --clock 100 --rate 2
```

Terminal 3, after playback has completed but while SLAM is still running:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
ros2 run nav2_map_server map_saver_cli -f maps/assignment3/maze
```

The assignment also asks for navigation through the maze on a rover. This requires the actual maze and rover, a compatible live `/scan` and odometry/TF setup, localization on this saved map (for example Nav2 AMCL), and appropriate footprint, costmaps and controller configuration. Start the rover's established Nav2 bringup with the saved YAML, set its initial pose in RViz, and use navigation goals or waypoints after checking the map and robot configuration. Physical navigation has not been tested by the offline replay.

The completed map is 369 × 198 cells at 0.05 m/cell. The output shows a recognizable central layout but also streaks and scattered occupied cells outside it. SLAM logged some dropped scans during replay, including at the beginning while transforms became available. Treat this as a first result, check it against the real maze, and consider a slower replay or SLAM parameter tuning before relying on it for navigation. `maze.png` is a convenient view of the same pixels as `maze.pgm`.
