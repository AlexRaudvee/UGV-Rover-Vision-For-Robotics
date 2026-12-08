#!/usr/bin/env bash
set -euo pipefail

if (( $# != 1 )); then
    echo "Usage: $0 TRIAL_NAME   (e.g. lidar_1, lidar_tuned_1, visual_1)" >&2
    exit 2
fi

out=${TRIAL_DIR:-$HOME/lab3_trials}
mkdir -p "$out"
if [[ -e "$out/$1" ]]; then
    echo "$out/$1 already exists, pick a new trial name" >&2
    exit 1
fi

echo "Recording $out/$1 (Ctrl+C to stop)"
ros2 bag record -o "$out/$1" --include-hidden-topics \
    /amcl_pose /odom /odom/odom_raw /cmd_vel /goal_pose /plan /rosout /scan /tf /tf_static /map \
    /navigate_to_pose/_action/status /navigate_to_pose/_action/feedback \
    /navigate_through_poses/_action/status /navigate_through_poses/_action/feedback
