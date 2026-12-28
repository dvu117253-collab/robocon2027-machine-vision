#!/bin/bash
# Runs one 180-second match with the Gazebo window. Builds first if needed.
#   bash chay.sh             both teams
#   bash chay.sh red         red team only      (or: blue)
#   QUAY=1 bash chay.sh      records the match to tran_co_diem.mp4, then exits
#   KHONG_CUA_SO=1 bash chay.sh   no window, exits when done
#   TOC_DO=0.6 bash chay.sh       simulate at 0.6 of real time (slow computer, busy computer, or while recording)
# Each match writes to its own folder in ket_qua/
# After the match the window stays open for viewing. Close the Gazebo window or press Ctrl+C to stop everything.
D=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); cd "$D" || exit 1
if [ -z "$TRONG" ]; then
  for d in "$@"; do case $d in red|blue) ;; *) echo "Khong hieu '$d'. Dung: bash chay.sh [red] [blue]"; exit 1;; esac; done
  # ROS 2 Jazzy is already installed; build on the first run (or after code changes)
  set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
  colcon build --base-paths src --event-handlers console_direct- > .bien_dich.log 2>&1 || { tail -20 .bien_dich.log; echo "Bien dich loi, xem $D/.bien_dich.log"; exit 1; }
  source install/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-28} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  exec env TRONG=1 QUAY="$QUAY" GIAY="${GIAY:-500}" bash "$D/chay.sh" "$@"
fi
export GZ_PARTITION=robocon_$$ GZ_IP=127.0.0.1
DOI=${*:-red blue}; O=${RA:-$D/ket_qua/$(date +%Y%m%d_%H%M%S)}; mkdir -p "$O"; export SAN_TAM=$O; echo "Ket qua: $O"; P=(); N="gz_partition:=$GZ_PARTITION gz_ip:=$GZ_IP"
chay() { local f=$1; shift; setsid "$@" > "$O/$f.log" 2>&1 & P+=($!); }
don() { trap - EXIT INT TERM; echo "Dang tat..."; for p in "${P[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 4; for p in "${P[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done; }
trap don EXIT; trap 'exit 130' INT TERM
song() { pgrep -g "$SAN" -f "gz sim" > /dev/null; }
doi_tha() {  # doi_tha file count seconds : wait until Gazebo has spawned that many objects
  for ((i = 0; i < $3; i++)); do
    [ "$(grep -c 'Entity creation successful' "$O/$1.log")" -ge "$2" ] && return 0
    sleep 1
  done
  echo "Gazebo khong tha du vat sau $3 giay, xem $O/$1.log"; exit 1
}

echo "Mo san va xep khoi (lan dau co the mat mot phut)..."; chay arena ros2 launch robocon2027_competition_simulator arena.launch.py $N; SAN=${P[0]}
doi_tha arena 53 240                        # 40 Earth blocks, 12 Sky blocks, 1 ball
for d in $DOI; do echo "Tha robot doi $d"; chay "$d" ros2 launch robocon2027_robots "${d}_team.launch.py" $N; done
for d in $DOI; do doi_tha "$d" 2 120; done
# bridge for true positions: ONLY for the referee's scoring, the robots do not read it
chay toado ros2 run ros_gz_bridge parameter_bridge '/world/robocon2027/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
chay trongtai env ${QUAY:+DIEM=$O/diem.txt} ros2 run robocon2027_robots referee
if [ -n "$QUAY" ]; then
  # the create command ignores <pose> in the file, so the position must be repeated here. Do not use "gz service": it fails with a library version mismatch on some machines, and the camera is silently not created
  timeout 30 ros2 run ros_gz_sim create -world robocon2027 -file "$D/cong_cu/may_quay.sdf" -name may_quay -x 0 -y -10.5 -z 8.5 -P 0.765 -Y 1.5708 > "$O/mayquay.log" 2>&1
  grep -q "creation successful" "$O/mayquay.log" || { echo "Khong tao duoc may quay, xem $O/mayquay.log"; exit 1; }
  chay quay python3 cong_cu/quay.py "$O/quay_tho.mp4"; QP=${P[-1]}
fi
echo "Cho robot nhin thay san..."
for d in $DOI; do for r in TR BR; do
  timeout 90 ros2 topic echo --once "/robot_${r}_$d/percept" std_msgs/msg/String > /dev/null 2>&1 || { echo "Robot ${r}_$d khong nhan duoc du lieu lidar. May co the thieu trinh dieu khien card do hoa (can OpenGL 3.3 tro len)."; exit 1; }
done; done
sleep 8
echo "BAT DAU TRAN"; T0=$(date +%s)
timeout 30 ros2 service call /competition/start std_srvs/srv/Trigger > "$O/start.log" 2>&1 || echo "Khong goi duoc lenh bat dau, xem $O/start.log"
n=0
while [ $(($(date +%s) - T0)) -lt "$GIAY" ]; do
  m=$(grep -a "THAP HOAN CHINH\|MUSTIKA\|VI PHAM\|LAT XE\|ROI HOP\|HET GIO" "$O/trongtai.log" | tail -n +$((n + 1)))
  [ -n "$m" ] && { echo "$m"; n=$((n + $(wc -l <<< "$m"))); }
  grep -q "HET GIO" "$O/trongtai.log" && break
  song || { echo "Gazebo da dong giua tran"; exit 1; }
  sleep 1
done
echo "180 giay mo phong mat $(($(date +%s) - T0)) giay that"
if [ -n "$QUAY" ]; then
  sleep 4; kill -TERM "$QP"; for i in {1..15}; do kill -0 "$QP" 2>/dev/null || break; sleep 1; done
  mv "$O/quay_tho.mp4" "$O/tran.mp4"; mv "$O/quay_tho.txt" "$O/tran.txt"
  python3 cong_cu/lam_video.py "$O" "$O/tran_co_diem.mp4" && echo "Video: $O/tran_co_diem.mp4"
  exit 0
fi
[ -n "$KHONG_CUA_SO" ] && { sleep 6; exit 0; }
echo "Dong cua so Gazebo (hoac bam Ctrl+C) de tat."
while song; do sleep 1; done
