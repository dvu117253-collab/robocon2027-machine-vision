#!/bin/bash
# Live view of the robots' cameras while a match is running: bash tools/watch_camera.sh [red|blue]
cd "$(dirname "$(readlink -f "$0")")/.."
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-28} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec python3 tools/watch_camera.py "$@"
