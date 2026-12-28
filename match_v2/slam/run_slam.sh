#!/bin/bash
# Plays one red-team match without a window, records the raw sensors, then runs SLAM on the recording and makes figures and a video.
#   bash slam/run_slam.sh [OUT_DIR]        (about 7 minutes; results in OUT_DIR/slam)
D=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd); cd "$D" || exit 1
O=${1:-$D/output/slam_$(date +%Y%m%d_%H%M%S)}; mkdir -p "$O"
HEADLESS=1 SPEED=${SPEED:-0.6} OUT_DIR="$O" bash run_match.sh red > "$O/match.txt" 2>&1 & M=$!
until grep -q "Waiting until" "$O/match.txt"; do kill -0 $M 2>/dev/null || { cat "$O/match.txt"; exit 1; }; sleep 1; done
export GZ_IP=127.0.0.1 GZ_PARTITION=robocon_$M
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-28} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 slam/record_sensors.py "$O/raw" red & R=$!
wait $M; tail -4 "$O/match.txt"; kill -INT $R 2>/dev/null; wait $R
export OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=3
python3 -W ignore slam/slam.py "$O/raw" "$O/slam" TR & A=$!
python3 -W ignore slam/slam.py "$O/raw" "$O/slam" BR & wait $A $!
python3 slam/show_slam.py "$O/raw" "$O/slam" --video
