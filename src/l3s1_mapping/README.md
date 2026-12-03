# Lab 3 Session 1 — 2D LiDAR mapping

This ROS 2 Humble package runs SLAM Toolbox on the assignment recording and
produces a 5 cm occupancy grid on `/map`. Its Python node forwards the recorded
`odom → base_footprint` transform. The recording also contains RTAB-Map transforms
that connect the map to odometry. Leaving those out lets SLAM Toolbox estimate
its own `map → odom` transform from the LiDAR scans.

## Build and run

Install the playback, mapping, and map-saving dependencies if needed.

```bash
sudo apt install ros-humble-rosbag2-storage-mcap ros-humble-slam-toolbox ros-humble-nav2-map-server
source /opt/ros/humble/setup.bash
colcon build --packages-select l3s1_mapping
source install/local_setup.bash
```

From the repository root, use the same local-only ROS domain in both terminals.
Source the ROS and workspace setup files in each terminal.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=74
ros2 launch l3s1_mapping maze_mapping.launch.py
```

With the mapper running, play the extracted recording in the second terminal.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=74
ros2 bag play runs/assignment3/visualisationlab_v5.mcap -s mcap --clock 100 \
  --topics /scan /tf /tf_static --remap /tf:=/recorded_tf
```

In RViz, set the fixed frame to `map` and add a Map display for `/map`.
After playback finishes, keep the mapper running and save the grid.

```bash
ros2 run nav2_map_server map_saver_cli -f runs/assignment3/maze
```

The output is `maze.yaml` and `maze.pgm`. The YAML describes the map resolution,
origin, and occupancy thresholds. The PGM stores occupied, free, and unknown cells.
