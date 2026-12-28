#!/bin/bash
# Version 1 (4-wheel robots): one 3-minute match of the red team.   bash run_match.sh [--headless]
cd "$(dirname "$(readlink -f "$0")")" || exit 1
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
# the controller may also come from a built workspace of the course (ROBOCON_WS)
ros2 pkg prefix forward_command_controller > /dev/null 2>&1 || source "${ROBOCON_WS:-$HOME/robocon2027_competition_ws}/install/setup.bash" 2> /dev/null
for p in ros_gz_sim gz_ros2_control diff_drive_controller joint_state_broadcaster forward_command_controller; do
  ros2 pkg prefix $p > /dev/null 2>&1 || { echo "Missing ROS package: sudo apt install ros-${ROS_DISTRO:-jazzy}-${p//_/-}"; exit 1; }
done
exec python3 run_match.py "$@"
