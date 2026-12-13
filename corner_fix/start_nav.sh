#!/bin/bash
cd "$(dirname "$0")/.." || exit 1
case "${1:-fix}" in
  fix) PARAMS=corner_fix/corner_fix_params.yaml ;;
  light) PARAMS=corner_fix/corner_fix_light_params.yaml ;;
  original) PARAMS=maps/assignment3/localization_params.yaml ;;
  *) echo "Use: bash corner_fix/start_nav.sh [fix|light|original]"; exit 1 ;;
esac
echo "Starting Nav2 with $PARAMS"
ros2 launch nav2_bringup bringup_launch.py map:="$PWD/maps/assignment3/maze.yaml" params_file:="$PWD/$PARAMS"
