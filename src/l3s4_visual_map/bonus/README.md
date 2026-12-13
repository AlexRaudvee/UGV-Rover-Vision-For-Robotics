# Bonus: navigating on visual input (offline)

These tools produce the bonus section of the Lab 3 report. No rover is needed: the assignment
recording is replayed in real time, RTAB-Map builds a 2D occupancy grid from the camera while it
plays, and Nav2's planner plans on the visual map as it grows. A recording cannot react to Nav2's
commands, so the controller and closed-loop driving are not tested.

## Run everything

```bash
source /opt/ros/humble/setup.bash
src/l3s4_visual_map/bonus/run_bonus.sh visualisationlab_v5.mcap maps/assignment3/maze.yaml bonus_out \
    [compare_visual/maze_visual_aligned.yaml]
```

The optional last argument is the Session 4 visual map after alignment (written by `compare_maps.py`);
with it, NavFn is also run on the Session 4 map. On WSL with mirrored networking, set `BONUS_NETNS=1`:
the ROS steps then run in a private network namespace, because local DDS traffic between nodes does
not get through otherwise. Mapping takes about as long as the recording (about 8 minutes);
`SKIP_MAPPING=1` reuses `bonus_out/online` from an earlier run.

## Steps

| Step | Script | Output in WORKDIR |
|---|---|---|
| 1 | `online_mapping.sh` replays the bag into RTAB-Map. The grid is built from depth only (`Grid/Sensor=1`), with the Session 4 settings plus ray-traced free space. Poses come from the recorded LiDAR odometry. | `online/` (database, `grid_bag` with every `/map` and `/mapPath`, logs) |
| 2 | `online_extract.py` writes the final grid and snapshots at 60/120/240/360 s as Nav2 maps; `pad_snapshots.py` pads the snapshots with unknown cells to the final extent, because Nav2 rejects goals outside the costmap | `online_maps/` |
| 3 | `../compare_maps.py` aligns the final map to the LiDAR map and scores the walls; `bonus_jobs.py` writes the planning requests | `compare_online/`, `bonus/jobs.json` |
| 4 | `nav2_planning.sh` starts the map server and planner server (`nav2_params.yaml`: NavFn in Dijkstra mode, robot radius 0.170 m, inflation 0.30 m, scaling 3.0, once without and once with unknown cells allowed) and runs `nav2_plan.py` | `bonus/nav2_results.json`, `bonus/nav2_logs/` |
| 5 | `bonus_eval.py` scores each path against the LiDAR walls (length, minimum clearance, length where the footprint would overlap a wall) and draws the figures | `bonus/path_eval.json`, `figures/` |

RTAB-Map under real-time replay is not deterministic, so repeated runs give slightly different maps
and alignments. Two runs gave 76/86 % and 74/87 % wall agreement and NavFn paths of 5.83 and 5.79 m
on the final map. In the second run the alignment differed by 2.3°, which put the goal inside the
robot radius of a wall in the 240 s and 360 s snapshots, so NavFn found no path there.

Map files use `free_thresh: 0.196`. With 0.25, Nav2's map server reads unknown pixels (205) as free.
