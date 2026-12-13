#!/usr/bin/env bash
# Bonus: online visual mapping + Nav2 planning on the visual map, end to end.
#
# Usage: run_bonus.sh BAG LIDAR_MAP_YAML WORKDIR [SESSION4_ALIGNED_YAML]
#   BAG                    assignment recording (visualisationlab_v5.mcap)
#   LIDAR_MAP_YAML         Session 1 LiDAR map (e.g. maps/assignment3/maze.yaml)
#   WORKDIR                new output folder
#   SESSION4_ALIGNED_YAML  optional: compare_maps.py's *_aligned.yaml of the Session 4 map,
#                          to add it to the NavFn comparison
# Environment: BONUS_NETNS=1 runs the ROS steps in a private network namespace (WSL),
#              SKIP_MAPPING=1 reuses WORKDIR/online from an earlier run.
# Needs ROS 2 Humble sourced, with rtabmap_ros and Nav2 installed, and python3 with
# numpy, scipy, matplotlib and pyyaml.
set -euo pipefail

if (( $# < 3 || $# > 4 )); then
    sed -n '2,13p' "$0" >&2
    exit 2
fi
here=$(dirname -- "$(realpath -- "$0")")
bag=$(realpath -- "$1")
lidar=$(realpath -- "$2")
work=$3
offline=${4:+$(realpath -- "$4")}

mkdir -p -- "$work"
work=$(realpath -- "$work")

# 1. Online visual mapping (real-time replay, about the length of the recording)
if [[ ${SKIP_MAPPING:-0} != 1 ]]; then
    bash "$here/online_mapping.sh" "$bag" "$work/online"
fi

# 2. Grids, snapshots and trajectory from the recorded /map and /mapPath
python3 "$here/online_extract.py" "$work/online/grid_bag" "$work/online_maps" 60,120,240,360
python3 "$here/pad_snapshots.py" "$work/online_maps"

# 3. Align the final online map to the LiDAR map and score it (same tool as Session 4),
#    using the Session 4 start (3.30, -0.56) and goal (4.155, 4.017)
rm -rf -- "$work/compare_online"
python3 "$here/../compare_maps.py" "$lidar" "$work/online_maps/maze_online.yaml" "$work/compare_online" \
    --start 3.30 -0.56 --goal 4.15532238700972 4.016916516220066 \
    --trajectory "$work/online_maps/trajectory.csv"
python3 "$here/bonus_jobs.py" --maps "$work/online_maps" --comparison "$work/compare_online/comparison.json" \
    --lidar "$lidar" ${offline:+--offline "$offline"} --output "$work/bonus/jobs.json"

# 4. Nav2 (map server + NavFn) on every map
bash "$here/nav2_planning.sh" "$work/bonus/jobs.json" "$work/bonus/nav2_results.json" "$work/bonus/nav2_logs"

# 5. Scores and figures
python3 "$here/bonus_eval.py" --maps "$work/online_maps" --comparison "$work/compare_online/comparison.json" \
    --lidar "$lidar" --results "$work/bonus/nav2_results.json" --figures "$work/figures" \
    --output "$work/bonus/path_eval.json"
echo "Done: figures in $work/figures, path scores in $work/bonus/path_eval.json"
