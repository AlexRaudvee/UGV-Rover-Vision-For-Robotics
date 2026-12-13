#!/usr/bin/env bash
# Bonus, step 1: online visual mapping.
# Replays the recording in real time into RTAB-Map, which builds a 2D occupancy
# grid from the OAK-D depth image only (poses from the recorded LiDAR odometry).
# Every grid update (/map) and the optimized path (/mapPath) are recorded.
#
# Usage: online_mapping.sh BAG OUTPUT_DIR
# Set BONUS_NETNS=1 to run inside a private network namespace (needed on WSL with
# mirrored networking, where local DDS traffic between nodes does not get through).
set -euo pipefail

if (( $# != 2 )); then
    echo "Usage: $0 BAG OUTPUT_DIR" >&2
    exit 2
fi

if [[ ${BONUS_NETNS:-0} == 1 && -z ${BONUS_IN_NETNS:-} ]]; then
    exec unshare -rn env BONUS_IN_NETNS=1 bash -c 'ip link set lo up && exec bash "$0" "$@"' "$0" "$@"
fi

bag=$(realpath -- "$1")
out=$2
mkdir -- "$out"
out=$(realpath -- "$out")
storage=()
case "$bag" in
    *.mcap) storage=(-s mcap) ;;
    *.db3) storage=(-s sqlite3) ;;
esac

export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${BONUS_ROS_DOMAIN_ID:-82}
export ROS_LOG_DIR="$out/ros_logs"

# Same grid as Session 4: 5 cm cells, 1.5 m depth range, floor below 0.10 m,
# obstacles up to 0.5 m; plus ray tracing of free space.
cat > "$out/grid_params.yaml" <<'EOF'
rtabmap:
  ros__parameters:
    Grid/Sensor: "1"
    Grid/3D: "false"
    Grid/RayTracing: "true"
    Grid/NormalsSegmentation: "false"
    Grid/MaxGroundHeight: "0.10"
    Grid/MaxObstacleHeight: "0.5"
    Grid/RangeMax: "1.5"
    Grid/CellSize: "0.05"
EOF

slam_pid=
rec_pid=
stop_nodes() {
    if [[ -n "$rec_pid" ]]; then
        kill -INT "$rec_pid" 2>/dev/null || true
        wait "$rec_pid" || true
        rec_pid=
    fi
    if [[ -n "$slam_pid" ]]; then
        kill -INT "$slam_pid" 2>/dev/null || true
        wait "$slam_pid" || true
        slam_pid=
    fi
}
# Keep the script's own exit status (an EXIT trap's last status would replace it).
trap 'status=$?; stop_nodes; exit $status' EXIT

"$(ros2 pkg prefix rtabmap_slam)/lib/rtabmap_slam/rtabmap" --ros-args \
    -p frame_id:=base_footprint \
    -r rgb/image:=/oak/rgb/image_rect -r depth/image:=/oak/stereo/image_raw \
    -r rgb/camera_info:=/oak/rgb/camera_info \
    -p approx_sync:=true -p approx_sync_max_interval:=0.08 -p qos_odom:=2 -r odom:=/rtabmap/icp_odom \
    -p subscribe_depth:=true -p publish_tf:=false -p odom_sensor_sync:=false \
    -p database_path:="$out/maze_online.db" --params-file "$out/grid_params.yaml" \
    > "$out/mapping.log" 2>&1 &
slam_pid=$!
ros2 bag record -o "$out/grid_bag" /map /mapPath > "$out/record.log" 2>&1 &
rec_pid=$!

sleep 6
kill -0 "$slam_pid"
ros2 bag play "$bag" "${storage[@]}" --disable-keyboard-controls \
    --topics /oak/rgb/image_rect /oak/stereo/image_raw /oak/rgb/camera_info /tf_static /rtabmap/icp_odom \
    > "$out/playback.log" 2>&1
sleep 4
stop_nodes

nodes=$(grep -a -c 'Rate=' "$out/mapping.log" || true)
echo "map nodes: $nodes"
(( nodes > 0 )) || { echo "RTAB-Map added no nodes; see $out/mapping.log" >&2; exit 1; }
