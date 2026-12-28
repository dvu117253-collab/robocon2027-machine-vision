# Robocon 2027 match with 8-wheel robots (TR + BR)

## Commands
```bash
SPEED=0.6 bash run_match.sh red              # red team with the Gazebo window (or: blue; nothing = both teams)
HEADLESS=1 SPEED=0.6 bash run_match.sh red   # no window, exits by itself
RECORD=1 SPEED=0.6 bash run_match.sh red     # record the match as a video with the score
SPEED=0.6 bash tools/batch.sh NAME red blue "red blue"    # several matches, summary in output/NAME/summary.txt
bash tools/watch_camera.sh red               # second terminal, during a match: live camera view
bash slam/run_slam.sh output/my_slam         # play a match, record the sensors, run SLAM, make figures and a video
python3 -m pytest -q tests                   # tests, no Gazebo needed
```
`SPEED=0.6` simulates at 0.6 of real time so that the computer can keep up. The match still lasts 180 simulated seconds. Each match writes its logs to `output/`.

**Image processing video:** during a match run `python3 tools/record_camera.py output/cam red` (same ROS environment as `tools/watch_camera.sh`), then `python3 tools/vision_demo.py output/cam demo.mp4 --from 57 --to 122`.

## Where things are
| File | Task |
|---|---|
| `src/robocon2027_robots/urdf/` | 8-wheel robot model |
| `src/robocon2027_robots/robocon2027_robots/camera.py` | image processing: HSV masks, homography, centroids |
| `.../vision.py`, `perceive_node.py` | LiDAR + camera: blocks, towers, ball, other robots |
| `.../locate.py` | localisation on the field map (IMU + LiDAR) |
| `.../core.py`, `mpc.py`, `size.py` | path planning and following, MPC, size limits |
| `.../moves.py`, `strategy.py` | gripping and placing; strategy |
| `.../referee.py` | automatic referee (the only program that reads true positions, besides the evaluation tools) |
| `slam/slam.py` | SLAM without the field drawing, on recorded data |
| `src/robocon2027_competition_simulator/` | field and competition manager of the course |

The method and all measurements are described in the [report](https://github.com/dvu117253-collab/robocon2027-machine-vision/blob/main/docs/FinalProject_Report.pdf).
