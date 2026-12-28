#!/bin/bash
# Runs one 180-second match with the Gazebo window. Builds first if needed.
#   bash run_match.sh             both teams
#   bash run_match.sh red         red team only      (or: blue)
#   RECORD=1 bash run_match.sh      records the match to match_with_score.mp4, then exits
#   HEADLESS=1 bash run_match.sh   no window, exits when done
#   SPEED=0.6 bash run_match.sh       simulate at 0.6 of real time (slow computer, busy computer, or while recording)
# Each match writes to its own folder in output/
# After the match the window stays open for viewing. Close the Gazebo window or press Ctrl+C to stop everything.
D=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); cd "$D" || exit 1
if [ -z "$INNER" ]; then
  for d in "$@"; do case $d in red|blue) ;; *) echo "Unknown argument '$d'. Usage: bash run_match.sh [red] [blue]"; exit 1;; esac; done
  # ROS 2 Jazzy is already installed; build on the first run (or after code changes)
  set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
  colcon build --base-paths src --event-handlers console_direct- > .build.log 2>&1 || { tail -20 .build.log; echo "Build failed, see $D/.build.log"; exit 1; }
  source install/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-28} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  exec env INNER=1 RECORD="$RECORD" TIME_LIMIT="${TIME_LIMIT:-500}" bash "$D/run_match.sh" "$@"
fi
export GZ_PARTITION=robocon_$$ GZ_IP=127.0.0.1
TEAMS=${*:-red blue}; O=${OUT_DIR:-$D/output/$(date +%Y%m%d_%H%M%S)}; mkdir -p "$O"; export WORLD_DIR=$O; echo "Results: $O"; P=(); N="gz_partition:=$GZ_PARTITION gz_ip:=$GZ_IP"
launch() { local f=$1; shift; setsid "$@" > "$O/$f.log" 2>&1 & P+=($!); }
cleanup() { trap - EXIT INT TERM; echo "Shutting down..."; for p in "${P[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 4; for p in "${P[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done; }
trap cleanup EXIT; trap 'exit 130' INT TERM
alive() { pgrep -g "$FIELD" -f "gz sim" > /dev/null; }
wait_spawn() {  # wait_spawn file count seconds : wait until Gazebo has spawned that many objects
  for ((i = 0; i < $3; i++)); do
    [ "$(grep -c 'Entity creation successful' "$O/$1.log")" -ge "$2" ] && return 0
    sleep 1
  done
  echo "Gazebo did not spawn all objects within $3 seconds, see $O/$1.log"; exit 1
}

echo "Opening the field and placing the blocks (may take a minute the first time)..."; launch arena ros2 launch robocon2027_competition_simulator arena.launch.py $N; FIELD=${P[0]}
wait_spawn arena 53 240                        # 40 Earth blocks, 12 Sky blocks, 1 ball
for d in $TEAMS; do echo "Spawning the $d team"; launch "$d" ros2 launch robocon2027_robots "${d}_team.launch.py" $N; done
for d in $TEAMS; do wait_spawn "$d" 2 120; done
# bridge for true positions: ONLY for the referee's scoring, the robots do not read it
launch truth ros2 run ros_gz_bridge parameter_bridge '/world/robocon2027/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
launch referee env ${RECORD:+SCORE_FILE=$O/score.txt} ros2 run robocon2027_robots referee
if [ -n "$RECORD" ]; then
  # the create command ignores <pose> in the file, so the position must be repeated here. Do not use "gz service": it fails with a library version mismatch on some machines, and the camera is silently not created
  timeout 30 ros2 run ros_gz_sim create -world robocon2027 -file "$D/tools/film_camera.sdf" -name film_camera -x 0 -y -10.5 -z 8.5 -P 0.765 -Y 1.5708 > "$O/film_camera.log" 2>&1
  grep -q "creation successful" "$O/film_camera.log" || { echo "Could not create the film camera, see $O/film_camera.log"; exit 1; }
  launch record python3 tools/record.py "$O/raw_video.mp4"; QP=${P[-1]}
fi
echo "Waiting until the robots see the field..."
for d in $TEAMS; do for r in TR BR; do
  timeout 90 ros2 topic echo --once "/robot_${r}_$d/percept" std_msgs/msg/String > /dev/null 2>&1 || { echo "Robot ${r}_$d receives no lidar data. The graphics driver may be missing (OpenGL 3.3 or later is required)."; exit 1; }
done; done
sleep 8
echo "MATCH STARTED"; T0=$(date +%s)
timeout 30 ros2 service call /competition/start std_srvs/srv/Trigger > "$O/start.log" 2>&1 || echo "Could not call the start command, see $O/start.log"
n=0
while [ $(($(date +%s) - T0)) -lt "$TIME_LIMIT" ]; do
  m=$(grep -a "TOWER COMPLETE\|MUSTIKA\|VIOLATION\|BLOCK DROPPED\|TIME UP" "$O/referee.log" | tail -n +$((n + 1)))
  [ -n "$m" ] && { echo "$m"; n=$((n + $(wc -l <<< "$m"))); }
  grep -q "TIME UP" "$O/referee.log" && break
  alive || { echo "Gazebo was closed during the match"; exit 1; }
  sleep 1
done
echo "180 simulated seconds took $(($(date +%s) - T0)) real seconds"
if [ -n "$RECORD" ]; then
  sleep 4; kill -TERM "$QP"; for i in {1..15}; do kill -0 "$QP" 2>/dev/null || break; sleep 1; done
  mv "$O/raw_video.mp4" "$O/match.mp4"; mv "$O/raw_video.txt" "$O/match.txt"
  python3 tools/make_video.py "$O" "$O/match_with_score.mp4" && echo "Video: $O/match_with_score.mp4"
  exit 0
fi
[ -n "$HEADLESS" ] && { sleep 6; exit 0; }
echo "Close the Gazebo window (or press Ctrl+C) to exit."
while alive; do sleep 1; done
