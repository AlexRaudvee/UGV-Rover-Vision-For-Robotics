# Lab 2 Session 3: curling

This package contains the curling controller and the separate path preview.

- `l2s3_curling/path_plan.py`: the five assignment targets (metres), straight-line
  planning, replanning after pose jumps or lateral drift, and arrival checks.
- `l2s3_curling/path_node.py`: ROS pose/goal subscriptions, path publication and
  Vizanti markers.
- `l2s3_curling/node.py` and `planner.py`: the obstacle-avoiding curling controller.
- `test/test_path_plan.py`: target coordinates and planner behaviour tests.

The path preview displays a route. The curling controller drives toward a fixed
field target using the marker EKF, avoids obstacles using LiDAR alone, and records decisions. The
shared detection, triangulation, pan tracking and EKF live in the Session 1/2 packages.

After rebuilding, select the curling target from the host with
`bash start_rover.sh curling:=true target_run:=1` (runs 1 through 5).
This starts the controller idle with private preview commands. Add
`curling_drive:=true` to enable motor output, then call `/curling_controller/start`.
See the [controller guide](CONTROLLER.md#start).
Vizanti's field and 3D views draw the controller's selected goal as a yellow duck,
including before movement starts. They also show a cyan LOCAL pose, a dashed
goal reference, an orange current-action preview and a prominent controller state
panel. The visual path planner remains separate;
select the same run if using its additional path/marker overlays.

## Grid path planner (parallel alternative)

`planning_controller` ([grid_planner.py](l2s3_curling/grid_planner.py),
[planning_node.py](l2s3_curling/planning_node.py)) plans a route instead of reacting.
It remembers the LiDAR obstacles of the last 5 s in the wheel/gyro frame, plans around
them on a 5 cm grid (A*) to the EKF-corrected goal, follows the route and replans about
once a second or when a new scan blocks it. It does not use the reactive controller's
gap/sidestep/look-around moves; it shares only the safety checks (clearance ahead,
turning circle, back-up) and everything in the ROS node (EKF guidance, arrival,
relocalization, services, status, Vizanti overlays). `~/planned_path` shows the whole
route. In Vizanti's Football Field and 3D views the route is drawn live (green; dashed
amber when partial) with the obstacle cells it avoided, and after each replan the previous
route fades out while the label gives the reason. The reactive `controller` remains the
rover launch default. Test-day steps for both: [TESTING.md](TESTING.md).

Both use the node name `curling_controller`, so run one or the other. Launch the rover
without `curling:=true`, then in a sourced container terminal:

```bash
ros2 launch l2s3_curling curling_planning.launch.py target_run:=1            # preview only
ros2 launch l2s3_curling curling_planning.launch.py target_run:=1 drive:=true
ros2 service call /curling_controller/start std_srvs/srv/Trigger '{}'
```

Settings are in `config/planning.yaml` (`grid_*`) on top of `config/controller.yaml`.
Simulation (`test/test_grid_planner.py`, occluded LiDAR, no ROS): it finishes a
1.5 m and a 2.1 m wall in front of the goal and a goal open only at the back, where the
reactive controller loops until the timeout, also with 35 % distance error and 20
degrees/metre heading drift in odometry (with a perfect EKF for the goal). Known limits:
gaps narrower than about 0.30-0.36 m can be missed on the 5 cm grid; a fully enclosed
goal makes it circle until the mission timeout, because it forgets the far side after 5 s;
planning took up to 47 ms on a PC, so measure it on the Jetson (status `route_info`).

## Music during a mission

On the robot host, start the rover with the optional music flags. To use the
separately launched path-planning controller, do not enable `curling:=true`:

```bash
cd ~/ugv_ws
bash start_rover.sh --build --music --path_to_music "/path/to/song.mp3" --delay 15 \
  oak_camera:=false depth_3d:=false wls:=false improved_detection:=false
```

Leave that terminal running. In a second terminal, start the planner without
music flags:

```bash
docker exec -it -e ROS_DOMAIN_ID=4 -e ROS_LOCALHOST_ONLY=0 ugv_jetson_ros_humble bash
source /opt/ros/humble/setup.bash && source /home/ws/ugv_ws/install/setup.bash
ros2 launch l2s3_curling curling_planning.launch.py target_run:=1 drive:=true
```

In a third sourced container terminal, apply the saved start and start the mission:

```bash
ros2 service call /football_field/apply_start std_srvs/srv/Trigger '{}'
ros2 service call /curling_controller/start std_srvs/srv/Trigger '{}'
# To stop:
ros2 service call /curling_controller/stop std_srvs/srv/Trigger '{}'
```

The path is to a readable audio file on the robot host, which needs `ffplay`
and a working audio output. Music starts when the start service accepts the mission,
and the controller holds zero velocity for the requested number of seconds.
The delay defaults to zero and can be fractional. Playback loops until the
mission completes, is stopped, or faults; the rover stops if playback fails.
Timing is approximate because player startup and audio buffering vary. Sensor
readiness or obstacles can delay actual movement beyond the requested delay.
The same flags also work with the reactive controller when `curling:=true` is
selected instead. Run only one controller at a time.

## Build and run

On the robot host, `bash start_rover.sh --build-only` includes this package.
Alternatively, inside the sourced ROS container at the workspace root:

```bash
colcon build --packages-select l2s2_localisation l2s3_curling
source install/setup.bash
```

The normal rover session starts the marker EKF and its corrected `map -> odom`
transform automatically. Run only the planner in another sourced container terminal:

```bash
ros2 run l2s3_curling path_planner --ros-args -p target_run:=1
```

Choose `target_run` from 1 to 5. The default pose input is `/marker_ekf/pose`;
`/goal_pose` accepts a clicked target. Outputs are `/path_planner/path`,
`/path_planner/markers` and `/path_planner/state`. The normal rover launch
does not automatically start the planner. Do not start a second marker EKF.

## Tests

From the workspace root (no ROS required):

```bash
PYTHONPATH=src/l2s3_curling python3 -m pytest -q src/l2s3_curling/test
```
