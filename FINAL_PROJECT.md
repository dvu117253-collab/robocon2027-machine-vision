# Final Machine Vision project — RGB-D Transporter Robot training mission

## Scope and status

The existing Gazebo arena and legal compact start are retained. `scene:=mission` is a *separate, simplified laboratory scene* with a red 200 mm test block, blue decoy, and green ground-level delivery pad. It is not the official Sky Block color/layout or full Robocon competition. The real raised Transfer Area requires a validated TR climbing/handoff solution and operating-area compliance; the current model cannot certify that task. No fake object attachment, teleport, simulator ground-truth localization or fabricated laser points are used. No commands are intended for real hardware.

The full mission has been run end to end in Gazebo; repeated-run results are in `results/evaluation.json` and `.csv`. This shows the training scenario works in simulation, not competition compliance.

## One-command runs

```bash
# Open the project directory (after migration):
cd ~/MachineVision/robocon_slam_nav
./run.sh final --stage vision             # RGB-D/TF heartbeat; no drive motion
./run.sh final --stage navigation --rviz # legal start, raw SLAM evaluation, AMCL, egress, survey, visual alignment
./run.sh final --headless                 # same mission without a Gazebo window
./run.sh evaluate --runs 10               # repeat headless, score against ground truth
./run.sh final --rviz                     # full experimental red-block pickup/transport/drop
```

Each command isolates its own ROS_DOMAIN_ID and GZ_PARTITION, checks actual setup feedback, starts/stops only its own processes, and saves `runs/<timestamp>_final_<pid>/report.json` and node logs. Use Ctrl+C to stop. The full mission automatically starts the *simulated* referee timer after readiness; it never starts a real match. If a stage fails, the run stops and reports the failing stage. `--stage vision` verifies camera stream synchronization/intrinsics/TF and publishes detections; zero detected objects at the legal start does not constitute a detection success.

## Scored match (Rulebook V1.1)

`./run.sh match [--headless]` plays a full 180 s match with TR and BR of the red team on the official layout; `python3 match/evaluate.py N` plays N in a row and tabulates every one in `results/match_evaluation.json`. Files: `match/field.py` (geometry, layout), `robot_core.py` (localisation, driving, gripper), `tr.py`, `br.py` (strategies), `referee.py` (independent scoring, video), `run_match.py`, `match.launch.py`; debugging helpers `phase.sh`, `diag.py`, `slip.py`, `show.py`. It uses `sim/match_robot.urdf.xacro`: a second pair of jaws (each block of a stack is clamped by itself) and rotating pads that turn a Sky Block red side up. TR and BR exchange nothing; the referee sends nothing to them.

Not modelled: opponents, Level 2, Mustika. Scores are therefore an unopposed upper practice result, not a prediction for a real match.

The sections below describe the earlier single-block training mission.

## Architecture

1. **Static CAD-reference map**: `reference_map.py` reads the original binary STL at z=0.175 m, rasterizes actual section segments, and marks solid surfaces occupied and their interiors unknown (filled interiors made AMCL drift into walls). This map is explicitly a known scene prior (not SLAM). It has no block positions/robot positions baked into it. It is used by AMCL/Nav2 because the low rim is below the scan and previous raw online SLAM runs could not choose reachable free goals.
2. **Independent measured SLAM**: `launch/slam_eval.launch.py` receives real scan data and mirrored odom/base transforms on `/robot1/slam_eval_tf`. Its `robot1/slam_eval_map -> robot1/odom` never publishes to the navigation TF stream. It exports `measured_slam_map.yaml`/`.pgm`; report contains actual known area, not an all-field coverage claim.
3. **RGB-D vision**: `vision_core.py` and `vision_node.py` pair color/depth frames, use HSV/connected components, reject implausible area and invalid depth, use camera intrinsics to project pixels to optical XYZ, transform to base coordinates, and estimate the cube center from the visible surface. Red/blue/yellow classes supported. Output `/robot1/vision/target` (PointStamped), `/robot1/vision/detections` (JSON diagnostics), `/robot1/vision/annotated` (annotated RGB Image). This is a color/depth center estimate, not a general 6-DoF or learned detector. The mission uses image/depth output, not the known spawn coordinate of the block, to select the pickup pose.
   Masks are cut at depth discontinuities so a same-coloured object at another range cannot merge with the target; detections centred below 4 cm are floor paint and are dropped.
   **Odometry**: `odom_icr.py` + `config/ekf_robot1.yaml` fuse encoder forward speed, IMU yaw rate and a calibrated turning-centre offset (0.14 m) into `odom -> base_footprint` (mission scene only).
4. **Navigation**: known legal start pose seeds AMCL (no Gazebo position input); Nav2 activation waits for AMCL TF. A slow straight compact egress through the existing velocity smoother/Collision Monitor precedes regular Nav2 planning. The initial path and live map/odometry pose must remain inside the training strip. No obstacle/footprint safety layer is switched off. The strip is a conservative training constraint, not a full TR/BR area rule engine.
5. **Manipulation**: normal slide extension 0.225 m retained. The ideal simulated slide now supports stationary reach up to 0.73 m to grasp a 200 mm block from outside the travel stop polygon. A live scan checks the reach corridor (target cluster only allowed for pickup); wheels must be stationary. The dimensions including RGB-D are 660 × 600 × 568 mm at setup, maximum robot envelope 1390 × 600 × 1190 mm. A real mechanical rail/support and actuator force design have not been validated. The long-reach mode is not used while driving; the mission raises the actual block and retracts to travel pose before the transport goal. Gripper closure alone is not counted as successful pickup.
6. **Mission verification**: the report only marks `pickup_verified` after RGB-D sees the raised red object inside the travel envelope; `transport_verified` checks it after navigation; `delivery_verified` observes the red object at low height near the ground pad after release. Physics contact and reliable recognition must be validated in Gazebo; this is not an independent competition score judge.

## Evaluation plan

Run offline checks:

```bash
python3 -m unittest discover -s tests -v
./run.sh audit
./run.sh reference-map --out maps/reference
```

Offline tests verify RGB-D projection and class segmentation with synthetic fixtures, invalid depth rejection, transforms, stationary reach, map cross-sections, training corridor, and existing SLAM/navigation safeguards. No synthetic sensing is published to the live robot.

`evaluate.py` repeats the mission one run at a time (parallel simulations overload the machine and cause timeouts). Odd runs use the default block position, even runs a seeded random one passed only to the scene through `MISSION_RED_XY`. `evidence_node.py` records both videos, detections and Gazebo ground truth per run and publishes nothing. `ground_truth_success` is judged from block physics alone: lifted above 0.25 m, then resting on the floor within 0.20 m of the pad centre.

Not covered by this training mission: lighting changes, two-coloured Sky Blocks, Earth Blocks, the ramp and raised Transfer Area, BR, and official scoring (see the scored match above).

Rebuild the report: `python3 report/make_figures.py BEFORE_RUN AFTER_RUN`, then `python3 report/build_report.py` (needs `python-docx`).

## Failure triage

- `legal_compact_setup`: Gazebo/controller/slide setup; inspect `gazebo.log`, `match_ready.log`.
- `rgbd_stream`: camera topic names/bridge, matching dimensions/time, `vision.log`, optical TF.
- `localization`: verify CAD reference map, live raw scan and AMCL TF; don't use fake wall reflections.
- `passive_slam_started`: separate TF mirror and SLAM lifecycle; inspect `slam_eval.log`.
- `start_zone_egress` or `survey_turn`: inspect real lidar and Collision Monitor, AMCL vs odom discrepancy, path region. Do not disable guards to make a run pass.
- `vision_target` or `vision_alignment`: inspect annotated image, depth readings, time sync.
- `gripper_closed` / `pickup_verified`: inspect physical contact, friction, slide/lift feedback and image; a failed pickup must remain FAIL.
- `delivery_verified`: check pad location and actual release, not the commanded joint position alone.
