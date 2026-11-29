# Rover test day: reactive and planning controllers

Both controllers are built from this package and selected at launch. They use the same
node name (`curling_controller`), services, status and Vizanti views, so run only one at
a time; a second one faults on the shared command topic.

| | Reactive (`controller`) | Planning (`planning_controller`) |
|---|---|---|
| Strategy | Drive at the goal; gap / diagonal sidestep / look around when blocked | Plan a route round the obstacles of the last 5 s (5 cm grid, A*), follow, replan |
| Launch | `start_rover.sh ... curling:=true` (rover default) | `ros2 launch l2s3_curling curling_planning.launch.py` |
| Settings | `config/controller.yaml` | the same, plus `config/planning.yaml` |
| Vizanti | orange command preview | plus green route, red obstacle cells, grey previous route after a replan |

## 1. Build (host)

```bash
cd ~/ugv_ws
bash start_rover.sh --build-only        # includes l2s2_localisation, l2s3_curling, vizanti_server
```

Hard-refresh the browser (Ctrl+Shift+R) afterwards so Vizanti loads the new overlay.

## 2. Checks before driving (sourced container, workspace root)

These could not be run on the development PC (no ROS there):

```bash
PYTHONPATH=src/l2s3_curling:$PYTHONPATH python3 -m pytest -q src/l2s3_curling/test
PYTHONPATH=src/l2s2_localisation:$PYTHONPATH python3 -m pytest -q src/l2s2_localisation/test
node --test src/ugv_else/vizanti/vizanti_server/test/football_field_plan.test.mjs   # if Node is installed
```

Watch especially `test_relocalization.py` (second camera search) and `test_fused_arrival.py`.
Known failures unrelated to these changes: `test_pan_search::test_no_tag_still_turns_back_to_zero`,
and the EKF `map_to_odom` tests where the native AprilTag module is not built.

## 3. Reactive controller

```bash
bash start_rover.sh curling:=true target_run:=1                      # preview: no motor output
bash start_rover.sh curling:=true curling_drive:=true target_run:=1  # drive
ros2 service call /curling_controller/start std_srvs/srv/Trigger '{}'
```

What changed since the last rover runs, and what to watch:

- Sidesteps go to the nearest free lane on each side (no more 0.8 m steps away from the
  goal because of an unrelated box). A sidestep turn is no longer frozen by a box corner
  beside the bumper.
- Near the goal, a blocked STOP looks around after 5 s instead of waiting for the timeout.
- GOAL_OCCUPIED only for a blocker within 20 cm (along the route) of the goal.

## 4. Planning controller

Launch the rover **without** `curling:=true`, then in a second sourced terminal:

```bash
ros2 launch l2s3_curling curling_planning.launch.py target_run:=1             # preview first
ros2 launch l2s3_curling curling_planning.launch.py target_run:=1 drive:=true
ros2 service call /curling_controller/start std_srvs/srv/Trigger '{}'
```

In the Football Field or 3D view:

- **Green line**: the current route from the rover to the goal. **Dashed amber**: partial
  route (no way to the goal seen yet) or the stop beside an occupied goal.
- **Red squares**: obstacle cells the plan avoided (LiDAR, last 5 s, 10 cm thinning).
- **Grey dashed, fading for 2 s**: the previous route after a replan; the route label then
  reads `PLAN #n · replanned: <reason>` (first plan, periodic, goal moved (EKF correction),
  new scan blocks the route, route corridor blocked, backed up, could not back up further).
- **Panel line**: `Plan #n · length · to goal/partial · planning ms · reason`.

Also in `/curling_controller/status` → `navigation` / visualization → `route_info`. The
whole route is on `/curling_controller/planned_path` (nav_msgs/Path) for Vizanti's path widget.

First run: preview mode, push a box into the route by hand and watch the replan.
Check `planning_ms`: planning blocks the 20 Hz control tick. Up to 47 ms on the PC; if the
Jetson shows well over 200 ms, raise `grid_resolution` to 0.075 or lower `grid_pad`.

## 5. What to bring back

- `run_logs/avoidance_decisions/<run>/` (reactive: every sidestep with both options).
- The launch log lines `RELOCALIZE started/ended` and `-> DONE` (arrival sigma, second search).
- For the planner, a screen recording of Vizanti is the quickest way to judge replans.
- Real `sigma_position_m` at arrival: the second camera search triggers above 0.05 m;
  if two-marker stops are usually above that, raise `relocalize_position_std_m`.
