# Lab 3 Session 1 — 2D LiDAR mapping

## Physical maze demo with Vizanti

### Map the current maze autonomously

Stop the previous rover session and place the rover just inside the maze,
with room to turn. From the rover's SSH shell, run:

```bash
cd ~/ugv_ws
bash start_rover.sh --maze-explore
```

Open [Vizanti](http://10.0.80.4:5100) and wait for an initial map and the
live scan. Start exploration from another SSH terminal:

```bash
cd ~/ugv_ws
bash start_rover.sh --maze-start
```

If startup reports unobserved cells under the footprint, inspect the LiDAR
for an obstruction close to the sensor. A blind sector can leave a wedge
of unknown space under the rover even on an empty floor. If the area around
the rover is clear, slowly change the rover's heading under supervision
while live SLAM is still running. Keep the wheels on the floor and avoid
translating the rover. Wait for the alternate view to fill in the area
around the rover in Vizanti, then retry `--maze-start`. If you need to pick
up or relocate the rover, restart the exploration launch at the new spot.

SLAM starts with an empty map. The explorer selects viewpoints near unknown
cells and follows short Nav2 paths through observed free space. It checks
clearance for a 0.18 m planning radius. It stops on stale data, a blocked
route, a controller failure, or when there are no reachable new viewpoints.
The default area is a 4 m radius from the start, with an eight-minute
runtime limit. These limits can be set with `max_radius:=3.0 max_seconds:=180.0`.
Keep the rover in sight. An open maze entrance may look like another
passage to the explorer. Narrow gaps can be rejected by the clearance check.

Stop motion and save the result while the exploration launch is still running:

```bash
bash start_rover.sh --maze-stop
bash start_rover.sh --maze-save maze_today
```

Check the result in Vizanti for duplicated walls and missing corridors.
The wheel-free LiDAR/IMU setup disables automatic loop closure to avoid
the map collapse seen in the earlier trials. Odometry can still drift.
Once the map looks usable, stop the exploration launch with Ctrl+C and run:

```bash
bash start_rover.sh --maze-demo map:=maps/assignment3/maze_today.yaml
```

### Navigate the saved maze

Run these commands from the rover's SSH shell, outside the container, in
`~/ugv_ws`. Stop any previous rover, mapping or navigation launch before
starting the demo so only one set of drivers and transforms is active.

```bash
cd ~/ugv_ws
bash start_rover.sh --maze-demo --build
```

Omit `--build` after the packages are built. Open
[Vizanti](http://10.0.80.4:5100) in a private browser window to use the demo's
default layout without changing your existing saved Vizanti settings.

1. Place the rover at a known point in the maze, ideally on a straight segment.
   In Vizanti, select **2D Pose Estimate** and drag from the rover's position
   toward its front. Check that the filtered LiDAR points follow the mapped
   walls, especially at corners. The controller waits for this localization
   before its local costmap can activate.
2. Select **2D Nav Goal** and drag from a nearby destination in the direction
   the rover should face when it arrives. The green path is a preview from our
   grid planner. If it is absent or leaves the intended maze passages, check
   the launch terminal and select another goal.
3. Use a second SSH terminal in `~/ugv_ws` to start or stop the route.

```bash
bash start_rover.sh --maze-start
# To cancel the route and zero the motor command:
bash start_rover.sh --maze-stop
```

The start command calls `/maze/start`. It recomputes the path from the latest
localized pose, publishes it on `/maze/path` and sends it to Nav2's
`FollowPath` action. Vizanti displays the saved map, live filtered LiDAR,
rover pose, route and local costmap. Review the terminal for goal reached,
canceled or aborted. Keep the rover in sight while it is moving.

The default map is `maps/assignment3/maze.yaml`, the saved 369 × 198 LiDAR
grid from the assignment recording. To use the map made from the rover's
own replay, or to use our Dijkstra mode, pass explicit launch arguments:

```bash
bash start_rover.sh --maze-demo map:=maps/assignment3/replay_no_loop.yaml algorithm:=dijkstra
```

The demo planner excludes occupied and unknown cells with a 0.18 m planning
radius, including extra clearance over the report's 0.170 m comparison.
The map YAMLs use a free threshold of 0.19 so the map saver’s gray PGM
pixels (205 of 255) load as unknown. The saved images are unchanged.
The Nav2 controller uses the 0.245 × 0.235 m chassis rectangle with padding
and checks the saved map plus live LiDAR in its rolling costmap. The drive
service limits speed to 0.10 m/s and rotation to 0.40 rad/s. It sends a
fixed route to the controller, so a newly blocked section may cause an
abort. Select a different goal or route after checking the cause.

To show the map being built live, run the separate mapping mode:

```bash
bash start_rover.sh --maze-map
```

Use the Vizanti joystick to drive slowly. This uses wheel-free odometry
and turns off automatic loop closure, matching the clearer replay setup.
To save the grid from another rover SSH terminal, while SLAM is still running:

```bash
docker exec -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}" ugv_jetson_ros_humble bash -c \
  'source /opt/ros/humble/setup.bash && ros2 run nav2_map_server map_saver_cli -f /home/ws/ugv_ws/maps/assignment3/maze_live --free 0.19'
```

Stop the mapping session with Ctrl+C, then use
`bash start_rover.sh --maze-demo map:=maps/assignment3/maze_live.yaml`
to navigate the saved grid. Use a fresh private browser session when
switching between the mapping and navigation layouts.

## Mapping from the assignment recording

This ROS 2 Humble package runs SLAM Toolbox on the assignment recording and
produces a 5 cm occupancy grid on `/map`. Its Python node forwards the recorded
`odom → base_footprint` transform. The recording also contains RTAB-Map transforms
that connect the map to odometry. Leaving those out lets SLAM Toolbox estimate
its own `map → odom` transform from the LiDAR scans.

### Build and run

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
ros2 bag play rosbag/visualisationlab_v5.mcap -s mcap --clock 100 \
  --topics /scan /tf /tf_static --remap /tf:=/recorded_tf
```

In RViz, set the fixed frame to `map` and add a Map display for `/map`.
After playback finishes, keep the mapper running and save the grid.

```bash
ros2 run nav2_map_server map_saver_cli -f maps/assignment3/maze_rebuilt --free 0.19
```

The output is `maze_rebuilt.yaml` and `maze_rebuilt.pgm`. The YAML describes the map resolution,
origin, and occupancy thresholds. The PGM stores occupied, free, and unknown cells.
