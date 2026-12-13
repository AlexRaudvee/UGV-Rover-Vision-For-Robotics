#!/usr/bin/env bash
# Bonus, step 4: start Nav2's map server and planner server (NavFn) and run the
# planning requests in JOBS through nav2_plan.py.
#
# Usage: nav2_planning.sh JOBS_JSON RESULTS_JSON LOG_DIR
# BONUS_NETNS=1 runs inside a private network namespace (see online_mapping.sh).
set -euo pipefail

if (( $# != 3 )); then
    echo "Usage: $0 JOBS_JSON RESULTS_JSON LOG_DIR" >&2
    exit 2
fi
if [[ ${BONUS_NETNS:-0} == 1 && -z ${BONUS_IN_NETNS:-} ]]; then
    exec unshare -rn env BONUS_IN_NETNS=1 bash -c 'ip link set lo up && exec bash "$0" "$@"' "$0" "$@"
fi

here=$(dirname -- "$(realpath -- "$0")")
jobs_file=$(realpath -- "$1")
results=$2
logs=$3
mkdir -p -- "$logs"
logs=$(realpath -- "$logs")

export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${BONUS_ROS_DOMAIN_ID:-83}
export ROS_LOG_DIR="$logs/ros_logs"

# map_server needs a map at startup; use the first job's map.
first_map=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))[0]["yaml"])' "$jobs_file")
sed "s#LIDAR_YAML#$first_map#" "$here/nav2_params.yaml" > "$logs/nav2_params.yaml"
params="$logs/nav2_params.yaml"

pids=()
# SIGTERM, not SIGINT: background jobs of a non-interactive shell ignore SIGINT.
stop_nodes() { for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; wait || true; }
trap 'status=$?; stop_nodes; exit $status' EXIT

# The planner is given explicit start poses; the costmap only needs some robot pose.
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id base_footprint \
    > "$logs/tf.log" 2>&1 & pids+=($!)
ros2 run nav2_map_server map_server --ros-args --params-file "$params" > "$logs/map_server.log" 2>&1 & pids+=($!)
ros2 run nav2_planner planner_server --ros-args --params-file "$params" > "$logs/planner.log" 2>&1 & pids+=($!)
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_bonus \
    --params-file "$params" > "$logs/lifecycle.log" 2>&1 & pids+=($!)
sleep 8
python3 "$here/nav2_plan.py" "$jobs_file" "$results"
