#!/usr/bin/env bash
# Run from the robot host over SSH, outside the ROS container.
set -euo pipefail

build_mode=skip
rover_mode=normal
while (($#)); do
case "$1" in
    --build) build_mode=build; shift ;;
    --build-only) build_mode=only; shift ;;
    --maze-demo) rover_mode=navigate; shift ;;
    --maze-map) rover_mode=mapping; shift ;;
    --maze-explore) rover_mode=explore; shift ;;
    --maze-save) rover_mode=save; shift; break ;;
    --maze-start|--maze-stop)
        rover_mode="${1#--maze-}"; shift; break ;;
    -h|--help)
        cat <<'HELP'
Usage: bash start_rover.sh [--build | --build-only] [--maze-demo | --maze-map | --maze-explore] [ROS launch arguments...]

  --build       Build updated packages, then start the complete rover session.
  --build-only  Build updated packages without starting robot nodes.
  --maze-demo   Load the saved Lab 3 LiDAR map, AMCL, path controller and Vizanti.
  --maze-map    Build a fresh LiDAR map with SLAM Toolbox and show it in Vizanti.
  --maze-explore  Start live mapping and prepare autonomous exploration.
  --maze-start  Start exploration or follow the route previewed in Vizanti.
  --maze-save [name]  Save the current map to maps/assignment3 (default maze_live).
  --maze-stop   Cancel the current route.

Examples:
  bash start_rover.sh --build
  bash start_rover.sh
  bash start_rover.sh objects:=false obstacles:=false polar_hist:=false oak_camera:=false
  bash start_rover.sh improved_detection:=false objects:=true obstacles:=true polar_hist:=true

Run on the robot host. Stop existing robot launches before starting a session.
Ctrl+C stops the foreground session. The container remains running.
HELP
        exit 0 ;;
    *) break ;;
esac
done

container_name=${ROVER_CONTAINER:-ugv_jetson_ros_humble}
container_workspace=${ROVER_WORKSPACE:-/home/ws/ugv_ws}

if [[ "$rover_mode" == start || "$rover_mode" == stop ]]; then
    exec docker exec -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}" "$container_name" \
        bash -c 'source /opt/ros/humble/setup.bash && exec timeout 10s ros2 service call "/maze/$1" std_srvs/srv/Trigger "{}"' maze-service "$rover_mode"
fi

if [[ "$rover_mode" == save ]]; then
    map_name=${1:-maze_live}
    if [[ $# -gt 1 || ! "$map_name" =~ ^[a-zA-Z0-9_-]+$ ]]; then
        echo "Use a map name with letters, digits, underscores or hyphens." >&2
        exit 1
    fi
    exec docker exec -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}" "$container_name" bash -c '
        set -e
        source /opt/ros/humble/setup.bash
        cd "$1"
        target="maps/assignment3/$2"
        if [ -e "$target.yaml" ] || [ -e "$target.pgm" ]; then
            echo "Map already exists. Choose a new name." >&2
            exit 1
        fi
        exec ros2 run nav2_map_server map_saver_cli -f "$target" --free 0.19 \
            --ros-args -p save_map_timeout:=10.0
    ' maze-save "$container_workspace" "$map_name"
fi

docker start "$container_name" >/dev/null

exec_options=()
if [[ "$build_mode" != only ]]; then
    exec_options=(-it)
fi

docker exec "${exec_options[@]}" \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}" \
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
            python3 scripts/clean_perception_metadata.py install
            MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --executor sequential --packages-select \
                ldlidar rf2o_laser_odometry ugv_bringup ugv_vision object_detection obstacle_detection polar_hist \
                detection_improved obstacle_avoidance_adv \
                vizanti_cpp vizanti_server l3s1_mapping
        fi
        source install/setup.bash
        if [ "$2" = only ]; then
            exit 0
        fi
        if [ "$3" = normal ]; then
            exec ros2 launch ugv_bringup rover.launch.py "${@:4}"
        fi
        exec 9>/tmp/ugv-lab3-maze.lock
        if ! flock -n 9; then
            echo "A maze session is already running. Stop it with Ctrl+C in its terminal." >&2
            exit 1
        fi
        exec ros2 launch l3s1_mapping maze_demo.launch.py workspace:="$PWD" mode:="$3" "${@:4}"
    ' rover-session "$container_workspace" "$build_mode" "$rover_mode" "$@"
