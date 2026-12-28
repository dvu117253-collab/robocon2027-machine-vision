# Old version, Robot1: SLAM Toolbox + Nav2 on ROS 2 Jazzy

> Old version, kept for reference. The main version is in [`match_v2/`](match_v2/README.md).

This test set uses the already built workspace `~/robocon2027_competition_ws`. It does not modify that workspace's files, maps or Git history. `run.sh sim` and `autotest` use the local overlay `launch/competition_safe.launch.py`, with the robot model, world and RViz files from `sim/`; the field mesh and the objects to grasp come from the built package; two overlay controller files in `config/` add the gripper slide. No colcon rebuild is needed. Run every command in a **normal Ubuntu terminal**, with the same ROS_DOMAIN_ID / RMW_IMPLEMENTATION. Do not run two navigation stacks or two sources of `map -> odom` at the same time.

## Final Project: autonomous RGB-D

The full mission has been run in Gazebo; repeated results are in `results/`. `./run.sh evaluate --runs 10` repeats the evaluation.

See [FINAL_PROJECT.md](FINAL_PROJECT.md) for the scope, files, algorithms, commands, evaluation criteria and test limits. Run `./run.sh final --stage vision`, then `./run.sh final --stage navigation --rviz`, and finally `./run.sh final --rviz`. This is a separate training scenario on the original field with a ground-level pad (it does not claim to deliver a block to the official Transfer Area). The CAD reference map is separate from the real SLAM map saved during the run. The standard modes `sim`/`autotest` still work on their own.

## Scored 3-minute match

`./run.sh match` plays a full 180-second match under Rulebook V1.1 with the red TR and BR and an independent scoring referee; add `--headless` for no window. `python3 match/evaluate.py 6` plays 6 matches in a row and writes the scores to `results/match_evaluation.csv`. There is no opponent, no Level 2 and no Mustika.

## Start position under Rulebook V1.1 (simulation)

Checked against 4.1.2, 11.5–11.7 and Appendix 3.2: Start/Retry cell 700 × 700 mm, maximum setup size 700³ mm; maximum operating size 1400 × 1000 × 1200 mm. `config/sim_layout.yaml` holds the area measured from the original mesh; robot1 (red) and robot2 (blue) stand in the two inner cells of the two teams, so they are not the TR/BR pair of one team. Both face +90° into the field and spawn at (-4.3300,-5.1698) and (4.3300,-5.1698) m.

- `./run.sh audit`: measures all primitive visual/collision geometry in the expanded URDF and checks the setup box, travel limits and footprint inside the cell for both robots. Offline result: 660 × 600 × 340 mm retracted; travel envelope with the gripper at 225 mm is 885 × 600 × 1190 mm; the Final version with a maximum static reach of 730 mm is 1390 × 600 × 1190 mm, and the camera makes the starting height about 568 mm. Minimum margin to the cell edge ~19.8 mm. This is a geometric check, not a check of physical motion or whole-match compliance.
- `./run.sh demo`: one-terminal, step-by-step demonstration. Starts Gazebo in its own ROS_DOMAIN_ID/GZ_PARTITION, waits for `match-ready` to confirm feedback, and waits for Enter before start and before deploy. Sends no goals or velocities by itself. The log is `runs/<timestamp>_demo_<pid>/gazebo.log`; Ctrl+C stops the processes created by the demo. Needs DDS over UDP and a real graphical desktop.
- `./run.sh match-ready`: checks the setup without starting the match; reports missing topics on timeout.
- `./run.sh sim`: spawns at the match pose with the slide retracted at q=0. The drive controller is loaded **inactive** during setup. Wait for `Competition setup ready`, printed once both lifts and slides are confirmed by joint_states.
- `./run.sh match-start`: only after the simulated referee signal; confirms the gripper is retracted, the robot is still and the controller is inactive, then calls `/competition/start` and activates the drive. No navigation/SLAM during setup.
- `./run.sh deploy --robot robot1`: slides the gripper to q=0.225 m after start; only with the lift raised, the robot still and fresh feedback. `./run.sh retract --robot robot1` retracts it when conditions allow. `./run.sh match-stop` stops the simulated match and deactivates the drive; restart Gazebo to reset the poses before a new match.
- Do not lower the lift while the gripper is retracted or moving (its geometry can intersect the body). The slide joint model is ideal; a real rail mechanism, self-collision and strength are not verified, and direct ROS commands have no interlock. The original competition_manager is only a simple timer/score counter; full BR/TR rules, forbidden zones, scoring rules, freeze/resume, stopping all actuators at the end of the match and match certification are not implemented.

**Experimental mapping must be separate from the match setup**, because the real start cell is next to the field edge and the current floor guard/PolygonStop are not designed for leaving the cell. `./run.sh autotest --rviz` always passes `spawn_mode:=mapping`, keeps the earlier spawn and deploys the gripper to the travel position after the lift is confirmed. For manual mapping use `./run.sh sim spawn_mode:=mapping`. Do not test in the match cell with autotest outside the mapping configuration.

## Automatic test

In a normal Ubuntu terminal run `./run.sh autotest --rviz`. The script starts Gazebo in its own ROS domain and Gazebo partition, confirms sensors/TF/controllers, builds a map with SLAM, navigates to up to 3 free points chosen from the live map, saves the map, stops SLAM, starts AMCL/Nav2 on the new map and sends one test goal. It does not use old maps. `--mapping-goals 5` increases the number of test goals; this still does not guarantee that the map covers the whole field.

Each run creates `runs/<timestamp_pid>` with `report.json`, one log per node, and `robot1_map.yaml`, `robot1_map.pgm` when saving succeeds. A goal passes when Nav2 returns SUCCEEDED, the estimated position error is <=0.35 m, the yaw error is <=0.35 rad and the robot moved >=0.20 m according to both TF and wheel odometry. The script stops only the process groups it created. Ctrl+C stops it safely. It sends no fake commands and does not replace Gazebo sensor data. This is a smoke test, not a certification of the whole field or of every obstacle-avoidance case.

`report.json` records PASS only if matching runtime evidence was observed. Runs from an environment with restricted sockets record NOT_RUN and create no map. Goal selection checks on synthetic grids are offline unit tests only.

## 1. Mapping

Change to this folder in each terminal (`cd` to the folder containing this README).

- Terminal 1: `./run.sh sim spawn_mode:=mapping` — wait until Gazebo has spawned the robot and the controllers are active.
- Terminal 2: `./run.sh check sim` — requires a running clock, data on /robot1/scan, odometry, drive controllers, TF odom->base, base->laser at exactly 0.175 m and the lift in travel position. If it fails, stop here and investigate.
- Terminal 3: `./run.sh slam` — SLAM for robot1 only (5 cm/cell); do not enable the default SLAM in competition.launch.
- Terminal 4: `./run.sh rviz` — Fixed Frame is robot1/map; if there is no map yet, wait for the nodes to become active.
- Terminal 5: `./run.sh teleop` — W/S forward/back; A/D turn; SPACE stop. Z (linear) and C (angular) reduce the speed. About 0.2–0.4 m/s and 0.3–0.5 rad/s are recommended while mapping. Teleop keeps driving until a stop command is sent and does not go through Nav2's collision_monitor; do not use it to judge automatic collision avoidance. Keep the robot in free space, away from walls and other robots; cover the areas to map and return to a scanned area for loop closure.
- Terminal 2: `./run.sh check slam` — also checks the OccupancyGrid, TF map->odom and active lifecycle.
- When RViz shows the needed area, press SPACE and Ctrl+C in teleop, then `./run.sh save-map`. The default map is `maps/robot1_map.yaml` and `.pgm`. Build a new map with a walled world; do not localise with a map from an old world. An existing map is not overwritten; pass a new base path to save again.

## 2. Navigation on a saved map

- Ctrl+C the SLAM terminal (do not run SLAM together with AMCL). If Gazebo is restarted, the robot returns to its spawn position. Keep RViz or reopen it.
- Terminal 3: `./run.sh nav` (or `./run.sh nav /absolute/path/to/map.yaml`).
- In RViz use **2D Pose Estimate** to set the initial position/heading to the robot's real position on the map (do not assume Gazebo coordinates equal map coordinates).
- `./run.sh check nav`. If map->odom is missing, check the initial pose. If the velocity pipeline mixes Twist and TwistStamped, do not send a goal before fixing it.
- Use **Nav2 Goal** in RViz to choose a free point 0.5–1 m from the robot, not close to obstacles; check the global and local paths and that the robot reaches the goal. Then try farther goals, curves and obstacle avoidance.
- Afterwards Ctrl+C Nav2, RViz and Gazebo in that order.

## 3. Interfaces to check

`/clock`, `/robot1/scan`, `/robot1/diff_drive_controller/odom`, `/robot1/map`, `/robot1/tf`, `/robot1/tf_static`, `/robot1/navigate_to_pose`.

TF: `robot1/map -> robot1/odom -> robot1/base_footprint -> robot1/base_link -> robot1/laser_link`. There is a single 360° 2D sensor on `/robot1/scan`, 0.175 m above base_footprint.

Pipeline: `controller_server / behavior_server -> /robot1/cmd_vel_nav -> velocity_smoother -> /robot1/cmd_vel_smoothed -> collision_monitor -> /robot1/diff_drive_controller/cmd_vel`. All must use `geometry_msgs/msg/TwistStamped` on the local Jazzy version. `check.py` reads ROS data and states and sends no velocity commands.

## 4. Configuration decisions / limits

- Map 0.05 m; 2D LiDAR at z=0.175 m, with the real scan `/robot1/scan` shared by SLAM/AMCL, the local/global costmaps and the collision monitor; SLAM range limit 11.9 m. The four additional 0.80 m walls were removed and the original world restored exactly. The original mesh rim at the field edge is 0.10 m high, below the 0.175 m LiDAR beam, so it cannot serve as a SLAM feature or laser obstacle. The original mesh and competition package are not modified. The overlay's own spawn position is in `config/sim_layout.yaml`. The new overlay does not start scan_conditioner; the legacy file is kept for regression tests. min_pass_through=0 is kept for the ideal Gazebo scan.
- Single-LiDAR design: body 0.60 x 0.60 x 0.10 m, body centre z=0.10 m, ground clearance 0.05 m, top 0.15 m. Wheels keep R=0.075 m with the axle at z=0.075 m (offset -0.025 m in base_link). Body mass stays 18 kg; the new inertia tensor of the uniform box is about diag(0.555,0.555,1.08) kg m². The LiDAR keeps 720 samples, 360 degrees, 15 Hz, range 0.1–12 m; it is mounted in the centre at z=0.175 < Sky Block height 0.20 m. The two extra sensors and their bridges, layers and displays were removed.
- Absolute lift/finger positions at the same joint value q are kept by a new lift offset z=0.07 m in base_link (the zero position is still 0.17 m above the floor); the new lift travel is -0.10 to +0.97 m; in mapping mode the gripper slide deploys 0.225 m after the lift reaches the travel pose. Because the lift blocks the scan plane at q=0, the launch file uses `park_lift.py` after the controllers spawn to set q=+0.12 m and confirms it with joint_states before SLAM starts. The gripper is then above the scan plane. The grasp mode command is not overwritten continuously. Autotest blocks/cancels goals if q<0.09 m or feedback is lost, because the scan may be blocked. Pick/place mode (lowering the lift and carrying objects) is not validated; do not use mapping/autotest while grasping.
- The asymmetric footprint includes fingers reaching x=0.585 m, inflation radius 0.70 m, cost scaling factor 4.0, goal clearance 0.70 m by circumscribed radius. Stop zone x=[-0.47,0.80] m, y=[-0.44,0.44] m, 2 points; RPP speed 0.20 m/s, forward limit 0.25 m/s. Recheck if the object size, sensor position, gripper or load changes. The Nav2 test does no pick/place; when raising/lowering the gripper or carrying an object the sensor may be blocked and a suitable envelope/self-filter must be evaluated.
- Autotest tries nearer goals (0.45 m) if the 0.8 m band has no candidate, without reducing clearance. It checks free-space connectivity, filters goals inside the floor (goal centre at least 0.85 m from the edge; the goal is cancelled if odometry comes within 0.78 m of the edge; this is a test guard, not a real safety guarantee; field 11.05 x 11.05 m, spawn pose (-4.35,-4.35,0), read from the configuration shared with Gazebo and the TF visualisation), waits for the Nav2 lifecycle to be active and renews the map subscription when switching to AMCL. The report records per-scan statistics, TF height, free/unknown cells and why goals were rejected. A goal is cancelled if wheel odometry moves 1.0 m while the map pose moves less than 0.20 m from the checkpoint; exploration then stops and offline navigation is not run. The report adds `initial_stop_zone`, `stop_zone_at_start` and `first_blocked_scan` (number and coordinates of points in the stop polygon, from real scans). No goal is sent while the stop zone is blocked, and a goal is cancelled if it stays blocked for 2 s; the Collision Monitor is unchanged.
- The robot1 spawn in overlay mapping mode moved from (-5,-5) to (-4.35,-4.35) m: the smallest distance to the two walls rises from 0.525 to 1.175 m, more than the 0.913 m circumscribed radius of the stop zone; the new spawn is kept although the extra walls are gone. Robot2 and the original package's start zone are unchanged. Do not use a map saved from the old spawn as the default for this test.
- The Nav2 nodes needed for navigation are started; docking/route servers and pick/place missions are not used. Nav2 and localisation have separate lifecycle managers. The offline autotest disables navigation autostart, waits for AMCL to be active, seeds it from the SLAM pose and confirms a new map->odom before calling ManageLifecycleNodes STARTUP.
- Python, YAML and Bash syntax, namespaces/message types and ROS executables were checked. This configuration was not tested with real Gazebo/DDS at the time of writing, because the sandbox could not open X11 or bind UDP. It must be run in the user's Ubuntu terminal to complete the test.

## 5. Regression test after failed run 20261226_213917_43750

The failed map had 17,442 cells: only 1,151 free, 22 occupied and 16,269 unknown. The maximum clearance by cell-centre distance was 0.461 m, below the required 0.58 m; no goal was sent. The old Nav2 was stopped while its lifecycle was still being configured.

```bash
python3 -m unittest discover -s tests -v
# Optional: test the Karto Jazzy SDK directly, no DDS/Gazebo needed.
g++ -O2 -std=c++17 -I/opt/ros/jazzy/include tests/test_karto_scan.cpp \
  -L/opt/ros/jazzy/lib -Wl,-rpath,/opt/ros/jazzy/lib \
  -lkartoSlamToolbox -lboost_serialization -o /tmp/robocon_karto_test
/tmp/robocon_karto_test
# Runtime test, in a normal Ubuntu terminal:
./run.sh autotest --rviz
```

The C++ test is a historical check of the scan conditioner (not enabled in the overlay); it uses synthetic scans and does not replace a real run. The sandbox could not bind UDP or access X11; the end-to-end result had to be confirmed by a new run. If it does not PASS, send report.json, slam.log, online_nav.log and offline_nav.log from the newest runs folder.

## 6. Test after lowering the body and using one LiDAR

Stop the old simulation with Ctrl+C and rerun `./run.sh autotest --rviz`. To only explore and save a map, use `./run.sh autotest --rviz --mapping-only --mapping-goals 8` (up to 8 goals if enough area was observed).
In RViz enable the LaserScan display and look at the Sky Blocks on /robot1/scan and the costmap. The 10 cm field rim does not appear in the 17.5 cm scan.
Read `initial_scan.height_m` (expected 0.175), `lift_travel_position_m` (expected near 0.12), `goal_selection` and `cancel_reason` in the new report. Do not use old maps made with a higher LiDAR.
Without the tall walls, the remaining fixed objects and surfaces provide the SLAM features; empty areas may lack data and increase drift. Do not infer that unknown cells are free. Initialise AMCL from the SLAM pose and check loop closure. Do not use this simulation configuration as a safety certification for a real robot.
