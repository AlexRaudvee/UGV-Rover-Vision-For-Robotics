# Lab 3: last rover session

Part 1 is the corner test (do it first, in the morning). Part 2 drives on the visual map. Part 3 is on
the laptop afterwards. Session 4 (`visual_map.py`, `compare_maps.py`) runs on the laptop and does not
need the rover: see Part 4.

Nothing here changes your existing code or Nav2 parameter files:
- `nav_tune.py` changes values only inside the running Nav2. Restarting Nav2 or `nav_tune.py restore` undoes them.
- `corner_params.py` writes a new parameter file and never touches yours.

| File | What it does |
|---|---|
| `nav_tune.py` | shows the corner-related Nav2 settings, applies fixes live, restores the originals |
| `corner_params.py` | Plan B: writes a copy of your parameter file with the fixes in it, for a relaunch |
| `corner_fixes.py` | the list of fixes and their values (edit the numbers here if needed) |
| `record_trial.sh` | records one bag per trial |
| `trial_report.py` | figures and tables per trial (laptop) |
| `test/run_tests.sh` | runs every tool on fake data; needs ROS Humble (WSL works) |

## 0. Get the folder onto the rover

Copy the whole `src/l3s4_visual_map` folder to wherever you run ROS commands for Nav2, then `cd` into it.
Everything below runs from that folder, in a terminal with ROS sourced and the same `ROS_DOMAIN_ID` as
Nav2. Inside the rover's docker container, first run `export TRIAL_DIR=/home/ws/lab3_trials` so that
bags and logs land in `/home/jetson/lab3_trials` on the rover itself.

## 1. Corner test (LiDAR map)

Before you start, pick 3–4 goals that each need a corner turn, including the corners where it got
stuck before. Write them down. Send the same goals in the same order in every trial, from the same
start pose.

**1. Start Nav2** the way you did for §3.2, with `maze_1x.yaml`, and set **2D Pose Estimate**.

**2. Look at the settings:**
```bash
python3 nav_tune.py show
```
It prints the values that matter for corners, saves them to `lab3_trials/nav_settings_<time>.json`
(this records which settings you really ran with), and lists likely problems, for example:
```
Things that can make corners fail:
  - local_costmap/local_costmap sees the rover as a 0.1 m circle; its corners reach 0.173 m. Try: apply footprint
  - Progress checker gives up after 10.0 s; turning on the spot does not count as progress. Try: apply progress
```

**3. Baseline trial, with nothing changed:**
```bash
bash record_trial.sh corner_base        # second terminal; Ctrl+C after the last goal
```
Send the goals. At each corner, note what the rover does:

| What you see | Next fix |
|---|---|
| stops, then after ~10 s spins or backs up by itself | `progress` |
| stops right next to the inner wall, won't turn | `footprint inflation` |
| jitters back and forth, path in RViz keeps changing | `inflation` |
| red live scan does not line up with the map walls in the turn | `localization` |

What the assignment recording shows: commanded 0.5 rad/s, the rover turns at only about 0.11 rad/s on
the spot (22%, the same in the gyro, `/odom` and the LiDAR odometry). A 90° turn takes about 14 s and a
U-turn about 28 s. Nav2's default progress check gives up after 10 s, so `progress` is the first fix to
try. Do not slow the turns down. Also make sure AMCL uses `/odom` (wheels + IMU, which matches the gyro)
and not `/odom_raw` (wheels only, which overstates rotation 2.7×).

**4. Apply one fix, then the same goals again:**
```bash
python3 nav_tune.py apply progress
bash record_trial.sh corner_progress
```
Every line should say `OK`. A `SKIP` means your setup does not have that setting; a `FAIL` gives the reason.

**5. If corners still fail, add the next fix and run again**, with a new trial name each time:
```bash
python3 nav_tune.py apply footprint inflation
bash record_trial.sh corner_footprint
```
Change one thing per trial so you can tell what helped. `python3 nav_tune.py list` shows every
fix and its values.

**Other commands:**
- `python3 nav_tune.py clear` clears both costmaps (removes false obstacle marks).
- `python3 nav_tune.py restore` puts back every original value.
- `python3 nav_tune.py set amcl update_min_a 0.15` sets any single value.

Every change is written with its time to `lab3_trials/nav_tune_log.txt`. Put the changes in the report.

### Plan B: relaunch with a new parameter file

Use this if `nav_tune.py` says `OK` but the rover behaves exactly the same (some settings are only read
at startup), or if you want the TEB footprint fix (TEB reads its footprint only at startup).
```bash
python3 corner_params.py /path/to/the/params/file/you/use.yaml ~/corner_params.yaml
```
With the stock launch file, the file in use is
`$(ros2 pkg prefix ugv_nav)/share/ugv_nav/param/amcl_teb.yaml` (or `amcl_dwa.yaml` for `use_localplan:=dwa`).
Restart Nav2 with `~/corner_params.yaml` where you normally pass your parameter file. `nav.launch.py`
picks its file itself, so with it, start the two parts separately:
```bash
ros2 launch ugv_bringup bringup_lidar.launch.py use_rviz:=true rviz_config:=nav_2d
ros2 launch nav2_bringup bringup_launch.py map:=/path/to/maze_1x.yaml params_file:=$HOME/corner_params.yaml
```
Then run `python3 nav_tune.py show` again: the values should be the fixed ones.

## 2. Visual map trials (if there is time)

Restart Nav2 with `map:=/path/to/maze_visual_aligned.yaml` (made in Part 4) and keep the fixes that
worked. Set the pose estimate. Then record `visual_1` and send the same goals.

Before leaving the rover: copy the bags off, for example `scp -r rover:~/lab3_trials runs/assignment3/`
(adjust the path to wherever `TRIAL_DIR` pointed). Check them with `ros2 bag info`: `/amcl_pose`,
`/odom` and `/rosout` must have messages. Also make RViz screen recordings and screenshots of at least
one corner before and after the fix.

## 3. Laptop afterwards: figures and numbers

Run this in a terminal with ROS Humble sourced (WSL works):
```bash
python3 src/l3s4_visual_map/trial_report.py --map runs/assignment3/maze_1x.yaml \
    runs/assignment3/lab3_trials/corner_base runs/assignment3/lab3_trials/corner_progress \
    runs/assignment3/lab3_trials/corner_footprint
```
Stuck spots are coloured by what the wheels were told to do:
- **red:** commanded but not moving (blocked by a wall, or slipping)
- **orange:** nothing commanded (the controller stopped by itself)

This tells the rows of the table in step 3 apart.
The output goes to `lab3_trials/reports/`:
- `<trial>_map.png`: driven path, goals (green reached, red not), stuck spots (red circles), and Nav2's
  "failed to make progress" and recovery events
- `<trial>_timeline.png`: speed and turn rate over time, with stuck periods shaded
- `<trial>_goals.csv`: per goal, the result, time, distance driven, stuck count and recoveries
- `trials_summary.csv`: one line per trial, which is the before/after table for §3.2

"Stuck" means a goal was running but the rover moved less than 5 cm and turned less than 10° for 8 s.
Change this with `--stuck-seconds`, `--stuck-distance` and `--stuck-angle`, and state the rule in the report.

## 4. Session 4 on the laptop (no rover needed)

You need these files from Vlad's `runs/assignment3/`: the RTAB-Map `maze_rgbd_cloud.ply` and
`maze_rgbd_camera_poses.txt`, plus `maze_1x.yaml/.pgm`.
```bash
python3 src/l3s4_visual_map/visual_map.py runs/assignment3/rtabmap_icp/maze_rgbd_cloud.ply runs/assignment3/visual \
    --poses runs/assignment3/rtabmap_icp/maze_rgbd_camera_poses.txt
python3 src/l3s4_visual_map/compare_maps.py runs/assignment3/maze_1x.yaml runs/assignment3/visual/maze_visual.yaml \
    runs/assignment3/compare --start 3.30 -0.56 --goal GX GY
```
Check these outputs:
- `visual/filtering.png`: the walls are kept and the clutter outside the maze is gone. Raise
  `--max-height` if the maze walls are taller than 0.5 m, and `--max-range` if walls are missing.
- `compare/map_overlay.png`: the red visual walls sit on the black LiDAR walls. If they don't, try
  `--guess X Y YAW_DEG`.

`compare/maze_visual_aligned.yaml/.pgm` is the visual map in LiDAR-map coordinates; give that file to
Nav2 in Part 2. The numbers for the report are in `visual/visual_map_stats.json` and
`compare/comparison.json`.
