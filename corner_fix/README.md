# Corner fix test

Run everything from the top folder of the repo, in terminals where ROS is set up as usual.

## Get the branch

```bash
git fetch
git checkout lab3-corner-fix
```

## Run

**Terminal 1: rover and RViz**
```bash
ros2 launch ugv_bringup bringup_lidar.launch.py use_rviz:=true rviz_config:=nav_2d
```

**Terminal 2: Nav2 with the fix**
```bash
bash corner_fix/start_nav.sh
```

**Terminal 3: record (start before sending goals, Ctrl+C when done)**
```bash
bash src/l3s4_visual_map/record_trial.sh fix_1
```

In RViz: set **2D Pose Estimate**, then send a **Nav2 Goal** around a corner where it used to get stuck.

## If it still gets stuck or behaves worse

Stop Terminals 2 and 3 with Ctrl+C. Then start them again with one of these, and use a new name for the recording each time:

| Command | What it runs |
|---|---|
| `bash corner_fix/start_nav.sh` | all fixes (default) |
| `bash corner_fix/start_nav.sh light` | only the turn fixes |
| `bash corner_fix/start_nav.sh original` | the old settings, for comparison |

## While it is at a corner (optional)

```bash
ros2 topic echo /cmd_vel
```
Note what `angular.z` shows. Around 0.1–0.2 while it is stuck means the turn command is still too small.

## Send back

The folder `~/lab3_trials`, plus a short note of which command you used for each recording and what happened.

## What changed (compared with maps/assignment3/localization_params.yaml)

| Setting | Old | New | Why |
|---|---|---|---|
| Progress checker time / distance | 10 s / 0.5 m | 30 s / 0.2 m | the rover turns slowly, and Nav2 gave up in the middle of corners |
| Turn acceleration (`max_angular_accel`, `acc_lim_theta`) | 3.2 | 40 | turn commands can jump to full speed instead of creeping up |
| Footprint | 0.1 m circle | 24.5 cm square | the real rover is bigger than Nav2 thought (`fix` only) |
| Inflation (global / local) | 0.3 / 0.55 m | 0.5 / 0.5 m | the path keeps to the middle of corridors (`fix` only) |
