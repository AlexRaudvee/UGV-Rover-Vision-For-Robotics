#!/usr/bin/env bash
# Replay a recorded RGB-D stream into RTAB-Map and export the metric reconstruction.
set -euo pipefail

if (( $# < 2 || $# > 3 )); then
    echo "Usage: $0 BAG OUTPUT_DIR [PLAYBACK_RATE]" >&2
    exit 2
fi

bag_path=$1
output_dir=$2
playback_rate=${3:-1}
storage_args=()
case "$bag_path" in
    *.mcap) storage_args=(-s mcap) ;;
    *.db3) storage_args=(-s sqlite3) ;;
esac
mkdir -- "$output_dir"
output_dir=$(realpath -- "$output_dir")

export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${RGBD_ROS_DOMAIN_ID:-82}
export ROS_LOG_DIR="$output_dir/ros_logs"
rgb_topic=${RGBD_RGB_TOPIC:-/oak/rgb/image_rect}
depth_topic=${RGBD_DEPTH_TOPIC:-/oak/stereo/image_raw}
info_topic=${RGBD_INFO_TOPIC:-/oak/rgb/camera_info}
frame=${RGBD_BASE_FRAME:-base_footprint}
recorded_odom=${RGBD_ODOM_TOPIC:-}

slam_package=$(ros2 pkg prefix rtabmap_slam)
rgbd_args=(
    -p frame_id:="$frame"
    -r rgb/image:="$rgb_topic" -r depth/image:="$depth_topic"
    -r rgb/camera_info:="$info_topic"
)
odom_pid=
slam_pid=
stop_nodes() {
    if [[ -n "$slam_pid" ]]; then
        kill -INT "$slam_pid" 2>/dev/null || true
        wait "$slam_pid" || true
        slam_pid=
    fi
    if [[ -n "$odom_pid" ]]; then
        kill -INT "$odom_pid" 2>/dev/null || true
        wait "$odom_pid" || true
        odom_pid=
    fi
}
trap stop_nodes EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

replay_topics=("$rgb_topic" "$depth_topic" "$info_topic" /tf_static)
sync_args=(-p approx_sync:=false)
if [[ -n "$recorded_odom" ]]; then
    replay_topics+=("$recorded_odom")
    sync_args=(-p approx_sync:=true -p approx_sync_max_interval:=0.08 -p qos_odom:=2)
else
    odom_package=$(ros2 pkg prefix rtabmap_odom)
    "$odom_package/lib/rtabmap_odom/rgbd_odometry" --ros-args "${rgbd_args[@]}" \
        -r odom:=/rgbd_odom -p approx_sync:=false -p odom_frame_id:=rgbd_odom -p publish_tf:=true \
        > "$output_dir/odometry.log" 2>&1 &
    odom_pid=$!
fi
"$slam_package/lib/rtabmap_slam/rtabmap" --ros-args "${rgbd_args[@]}" \
    "${sync_args[@]}" -r odom:="${recorded_odom:-/rgbd_odom}" \
    -p subscribe_depth:=true -p publish_tf:=false -p odom_sensor_sync:=false \
    -p database_path:="$output_dir/maze_rgbd.db" \
    > "$output_dir/mapping.log" 2>&1 &
slam_pid=$!

# Give the nodes time to start before replaying the one-shot static transforms.
sleep 4
kill -0 "$slam_pid"
if [[ -n "$odom_pid" ]]; then
    kill -0 "$odom_pid"
fi
ros2 bag play "$bag_path" "${storage_args[@]}" --rate "$playback_rate" --disable-keyboard-controls \
    --topics "${replay_topics[@]}" \
    > "$output_dir/playback.log" 2>&1
sleep 2
stop_nodes

rtabmap-export --cloud --poses_camera --poses_format 11 --output maze_rgbd \
    --output_dir "$output_dir" "$output_dir/maze_rgbd.db" \
    > "$output_dir/export.log" 2>&1
test -s "$output_dir/maze_rgbd_cloud.ply"
test -s "$output_dir/maze_rgbd_camera_poses.txt"
