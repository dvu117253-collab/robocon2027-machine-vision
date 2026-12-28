#!/usr/bin/env bash
# Run in ordinary Ubuntu terminals. Each long-running command gets its own terminal.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="${ROBOCON_WS:-$HOME/robocon2027_competition_ws}"
if [[ ! -f /opt/ros/jazzy/setup.bash || ! -f "$ws/install/setup.bash" ]]; then
  echo 'ROS 2 Jazzy or the built Robocon workspace could not be found.' >&2; exit 2
fi
source /opt/ros/jazzy/setup.bash
source "$ws/install/setup.bash"
package=robocon2027_competition_simulator
mode="${1:-help}"
shift || true
case "$mode" in
  autotest) exec python3 "$root/autotest.py" "$@" ;;
  audit) exec python3 "$root/geometry_audit.py" "$@" ;;
  sim) exec ros2 launch "$root/launch/competition_safe.launch.py" start_slam:=false start_navigation:=false "$@" ;;
  final) exec python3 "$root/final_project.py" "$@" ;;
  match) exec python3 "$root/match/run_match.py" "$@" ;;
  evaluate) exec python3 "$root/evaluate.py" "$@" ;;
  reference-map) exec python3 "$root/reference_map.py" "$@" ;;
  demo) exec python3 "$root/competition_demo.py" "$@" ;;
  match-ready) exec python3 "$root/match_control.py" ready "$@" ;;
  match-start) exec python3 "$root/match_control.py" start "$@" ;;
  match-stop) exec python3 "$root/match_control.py" stop "$@" ;;
  deploy) exec python3 "$root/match_control.py" deploy "$@" ;;
  retract) exec python3 "$root/match_control.py" retract "$@" ;;
  slam) exec ros2 launch "$root/launch/slam_robot1.launch.py" "$@" ;;
  rviz) exec ros2 launch "$package" rviz_robot1.launch.py "rviz_config:=$root/sim/robot1_slam.rviz" "$@" ;;
  teleop) exec ros2 run "$package" 1keyboard_control "$@" ;;
  check) exec python3 "$root/check.py" "${1:-sim}" ;;
  save-map)
    base="${1:-$root/maps/robot1_map}"
    if [[ "$base" = *.yaml || "$base" = *.pgm ]]; then echo 'Specify a base path, without .yaml or .pgm.' >&2; exit 2; fi
    if [[ -e "$base.yaml" || -e "$base.pgm" ]]; then echo "Map already exists. Choose a new base path to avoid overwriting: $base" >&2; exit 2; fi
    mkdir -p "$(dirname -- "$base")"
    ros2 run nav2_map_server map_saver_cli -t /robot1/map -f "$base" --fmt pgm --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=15.0
    test -s "$base.yaml" && test -s "$base.pgm" || { echo 'Map was not saved correctly' >&2; exit 1; }
    printf 'Saved map: %s.yaml\n' "$base"
    ;;
  nav)
    map="${1:-$root/maps/robot1_map.yaml}"
    [[ -s "$map" ]] || { echo "No map yet: $map. First run save-map." >&2; exit 2; }
    map="$(realpath "$map")"
    if ! nodes=$(timeout 8s ros2 node list --no-daemon); then
      echo 'Cannot inspect the ROS graph. Verify DDS/network permissions.' >&2; exit 2
    fi
    if grep -Fxq /robot1/slam_toolbox <<<"$nodes"; then
      echo 'Stop SLAM (Ctrl+C in its terminal) before starting Nav2/AMCL.' >&2; exit 2
    fi
    exec ros2 launch "$root/launch/nav_robot1.launch.py" "map:=$map" ;;
  *) cat <<HELP
Commands:
  $0 autotest        Run isolated end-to-end Gazebo + SLAM + Navigation smoke test
  $0 audit           Verify expanded URDF envelope and Start/Retry Zone geometry
  $0 sim             Competition setup: compact grippers, legal spawn, drive inactive
  $0 sim spawn_mode:=mapping  Free-space mapping test (not a match start)
  $0 final --rviz    Isolated RGB-D TR training mission (phase verified)
  $0 final --stage vision  Camera/TF/depth heartbeat only
  $0 final --stage navigation  Egress + vision and Nav2 approach
  $0 evaluate --runs 10  Repeat the mission headless and score it against ground truth
  $0 reference-map   Generate static reference occupancy from the original CAD
  $0 demo            Start isolated Gazebo and walk through setup/start/deploy interactively
  $0 match-ready     Verify both robot setups without starting the match
  $0 match-start     Simulated referee start; activate both drive controllers
  $0 deploy --robot robot1  Extend a stationary robot gripper after start
  $0 retract --robot robot1 Retract a stationary raised gripper during match
  $0 match-stop      Stop the simulated match and deactivate drive controllers
  $0 check sim       Check live clock, scans, odometry, TF and controllers
  $0 slam            Start mapping only
  $0 rviz            Open the existing robot1 RViz view
  $0 teleop          Keyboard drive while mapping (stop before Nav2)
  $0 check slam      Check mapping data and map->odom
  $0 save-map [BASE] Save without overwriting an existing map
  $0 nav [MAP.yaml]  Start map_server + AMCL + minimal Nav2
  $0 check nav       Check localization, Nav2 and command topic interfaces
HELP
    ;;
esac
