#!/usr/bin/env bash
# Run from the robot host over SSH, outside the ROS container.
set -euo pipefail

build_mode=skip
music_enabled=false
music_path=
music_delay=0
music_delay_set=false
launch_args=()
while (($#)); do
case "$1" in
    --build) build_mode=build ;;
    --build-only) build_mode=only ;;
    --music) music_enabled=true ;;
    --path_to_music|--delay)
        option=$1
        if (($# < 2)); then echo "$option requires a value" >&2; exit 2; fi
        if [[ $option == --path_to_music ]]; then music_path=$2; else music_delay=$2; music_delay_set=true; fi
        shift ;;
    -h|--help)
        cat <<'HELP'
Usage: bash start_rover.sh [--build | --build-only] [ROS launch arguments...]

  --build       Build updated packages, then start the complete rover session.
  --build-only  Build updated packages without starting robot nodes.
  --music       Play music for a curling mission (requires --path_to_music).
  --path_to_music PATH  Audio file on the robot host.
  --delay SECONDS       Wait this long after music starts before allowing motion (default: 0).

Examples:
  bash start_rover.sh --build
  bash start_rover.sh
  bash start_rover.sh objects:=false obstacles:=false polar_hist:=false oak_camera:=false
  bash start_rover.sh improved_detection:=false objects:=true obstacles:=true polar_hist:=true

Run on the robot host. Stop existing robot launches before starting a session.
Ctrl+C stops the foreground session. The container remains running.
HELP
        exit 0 ;;
    *) launch_args+=("$1") ;;
esac
shift
done
set -- "${launch_args[@]}"

script_dir=$(dirname "$(realpath "$0")")
music_config="$script_dir/run_logs/.rover_music.json"
music_port=
music_token=
if [[ $music_enabled == true ]]; then
    if [[ $build_mode == only || -z $music_path || ! -f $music_path || ! -r $music_path ]]; then
        echo '--music requires a readable --path_to_music file and a rover launch' >&2; exit 2
    fi
    if ! command -v ffplay >/dev/null; then echo '--music requires ffplay on the robot host' >&2; exit 2; fi
    if ! python3 -c 'import math,sys; x=float(sys.argv[1]); assert math.isfinite(x) and x>=0' "$music_delay" 2>/dev/null; then
        echo '--delay must be a finite, non-negative number of seconds' >&2; exit 2
    fi
fi
if [[ $music_enabled != true && ( -n $music_path || $music_delay_set == true ) ]]; then
    echo '--path_to_music and --delay require --music' >&2; exit 2
fi

if [[ $build_mode != only ]]; then
    mkdir -p -- "$script_dir/run_logs"
    exec {rover_lock}>"$script_dir/run_logs/.rover_session.lock"
    if ! flock -n "$rover_lock"; then
        echo 'A start_rover.sh session is already running; stop it before starting another.' >&2; exit 1
    fi
    # Remove a stale configuration left after an unclean shutdown.
    rm -f -- "$music_config"
    cleanup_rover() {
        rm -f -- "$music_config"
        if [[ -n ${music_pid:-} ]]; then
            kill "$music_pid" 2>/dev/null || true
            wait "$music_pid" 2>/dev/null || true
        fi
        if [[ -n ${music_dir:-} ]]; then rm -rf -- "$music_dir"; fi
    }
    trap cleanup_rover EXIT
fi

if [[ $music_enabled == true ]]; then
    music_path=$(realpath -- "$music_path")
    music_dir=$(mktemp -d)
    music_token=$(python3 -c 'import secrets; print(secrets.token_hex(24))')
    python3 "$script_dir/scripts/rover_music.py" "$music_path" "$music_dir/port" "$music_token" {rover_lock}>&- &
    music_pid=$!
    for ((i=0; i<100; i++)); do
        [[ -s $music_dir/port ]] && break
        if ! kill -0 "$music_pid" 2>/dev/null; then echo 'Music helper failed to start' >&2; exit 1; fi
        sleep .05
    done
    if [[ ! -s $music_dir/port ]]; then echo 'Music helper did not start' >&2; exit 1; fi
    music_port=$(<"$music_dir/port")
    # Other docker exec sessions do not inherit this launch's environment.
    # Publish connection details in the workspace shared with the container.
    python3 - "$music_config" "$music_port" "$music_token" "$music_delay" <<'PY'
import json, os, sys, tempfile
path, port, token, delay = sys.argv[1:]
fd, temporary = tempfile.mkstemp(prefix='.music-', dir=os.path.dirname(path))
try:
    with os.fdopen(fd, 'w') as output:
        json.dump(dict(port=int(port), token=token, delay=float(delay)), output)
    os.replace(temporary, path)
finally:
    if os.path.exists(temporary):
        os.unlink(temporary)
PY
fi

container_name=${ROVER_CONTAINER:-ugv_jetson_ros_humble}
container_workspace=${ROVER_WORKSPACE:-/home/ws/ugv_ws}

docker start "$container_name" >/dev/null

exec_options=()
if [[ "$build_mode" != only ]]; then
    exec_options=(-it)
fi

docker exec "${exec_options[@]}" \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}" \
    -e ROVER_MUSIC_PORT="$music_port" -e ROVER_MUSIC_TOKEN="$music_token" -e ROVER_MUSIC_DELAY="$music_delay" \
    -e UGV_MODEL="${UGV_MODEL:-ugv_rover}" \
    -e LDLIDAR_MODEL="${LDLIDAR_MODEL:-ld19}" \
    "$container_name" bash -c '
        set -e
        source /opt/ros/humble/setup.bash
        cd "$1"
        if [ -f install/setup.bash ]; then
            source install/setup.bash
        fi
        if [ "$2" != skip ]; then
            colcon build --packages-select apriltag --cmake-args -DBUILD_PYTHON_WRAPPER=ON -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF
            source install/setup.bash
            python3 scripts/clean_perception_metadata.py install
            MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --executor sequential --packages-select \
                usb_cam ldlidar rf2o_laser_odometry ugv_description ugv_bringup ugv_vision object_detection obstacle_detection polar_hist \
                detection_improved obstacle_avoidance_adv l2s1_marker_detection l2s2_localisation l2s3_curling \
                vizanti_cpp vizanti_server
        fi
        source install/setup.bash
        if [ "$2" = only ]; then
            exit 0
        fi
        # Safely hand over any identified rollout helpers to the daily launch.
        python3 scripts/stop_rover_helpers.py --domain "${ROS_DOMAIN_ID:-4}"
        # Use the editable source YAML directly: start-pose edits need no rebuild.
        exec ros2 launch ugv_bringup rover.launch.py \
            "field_config:=$1/src/ugv_main/ugv_bringup/param/football_field.yaml" \
            "marker_range_config:=$1/src/l2s2_localisation/config/marker_ranges.yaml" \
            "triangulation_config:=$1/src/l2s2_localisation/config/triangulation.yaml" \
            "pan_tracking_config:=$1/src/l2s2_localisation/config/pan_tracking.yaml" "${@:3}"
    ' rover-session "$container_workspace" "$build_mode" "$@"
