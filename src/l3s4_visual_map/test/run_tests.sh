#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
tools=$(dirname "$here")
repo=$(cd "$tools/../.." && pwd)
out=${1:-$(mktemp -d)}
mkdir -p "$out/trials"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78}

echo "== Session 4 on a fake maze"
python3 "$here/make_fake_maze.py" "$out/data"
python3 "$tools/visual_map.py" "$out/data/maze_rgbd_cloud.ply" "$out/visual" \
    --poses "$out/data/maze_rgbd_camera_poses.txt"
python3 "$tools/compare_maps.py" "$out/data/maze_1x.yaml" "$out/visual/maze_visual.yaml" "$out/compare" \
    --start 1.0 0.3 --goal 3.4 2.5

echo "== Trial report on a fake trial (15 s stuck at a corner)"
python3 "$here/make_fake_trial.py" "$out/trials/fake_1"
python3 "$tools/trial_report.py" "$out/trials/fake_1" --map "$out/visual/maze_visual.yaml"

echo "== nav_tune.py against stand-in Nav2 nodes"
python3 "$here/test_tune_inprocess.py" "$tools/nav_tune.py" "$here" "$out/tune_state" | grep -E "of [0-9] changes|FAIL|SKIP|RESTORE CHECK"

echo "== corner_params.py on the stock parameter files"
python3 "$tools/corner_params.py" "$repo/src/ugv_main/ugv_nav/param/amcl_teb.yaml" "$out/corner_params_teb.yaml" | tail -1
python3 "$tools/corner_params.py" "$repo/src/ugv_main/ugv_nav/param/amcl_dwa.yaml" "$out/corner_params_dwa.yaml" | tail -1

bash -n "$tools/record_trial.sh"
echo "== All tests ran. Outputs in $out"
