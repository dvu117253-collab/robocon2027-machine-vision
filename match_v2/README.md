# Robocon 2027 match with the 8-wheel robots (TR + BR)

The original package was written by a team member ([`README_original.md`](README_original.md)). This version runs on ROS 2 Jazzy and was changed to follow the rules.

## Run
```bash
bash run_match.sh red                     # red team, with the Gazebo window (or: blue; nothing = both teams)
HEADLESS=1 bash run_match.sh red      # no window, exits by itself
RECORD=1 bash run_match.sh red              # record the match as a video
SPEED=0.6 bash run_match.sh red          # simulate at 0.6 of real time (slow or busy computer)
bash tools/batch.sh NAME red red blue "red blue"   # several matches in a row, summary in output/NAME/summary.txt
python3 -m pytest -q tests           # tests without Gazebo
bash tools/watch_camera.sh red       # second terminal, during a match: live camera view with recognition and colour masks
```
Requires: ROS 2 Jazzy, Gazebo Sim 8, `ros_gz`, `actuator_msgs`, `rmw_cyclonedds_cpp`, OpenCV, NumPy.

## Sensors
- 3D LiDAR, 40 layers × 640 rays, 12.5 Hz: localisation on the field map, positions of blocks and other robots.
- Ordinary colour camera, 640 × 480, 5 Hz, **no depth image**: block colour, upper face of Sky Blocks, Mustika ball.
- 100 Hz IMU and joint angles.

The robots do not read true positions from Gazebo; only the referee and the evaluation tools do.

## Image processing (`camera.py`)
1. Gaussian filter, conversion to HSV, red / blue / yellow thresholds, morphological opening and closing.
2. The LiDAR gives the block position → project the 4 corners of the block face into the image → a homography rectifies the face to a square front view.
3. Compare the centroids of the red and blue halves → direction of our own half; several images vote.
4. Mustika ball: when the LiDAR sees only a few points, the camera must confirm yellow at that exact place.

**Show it step by step:** during a match run `python3 tools/record_camera.py output/cam red` (same ROS environment as `tools/watch_camera.sh`), then
`python3 tools/vision_demo.py output/cam demo.mp4 --from 57 --to 122`. The video shows the camera image, colour masks, projected faces, rectified faces, votes and the result.

## SLAM (`slam/`)
`slam.py` builds a 3D map and tracks the robot in it from the LiDAR and IMU only, **without the field drawing**: IMU prediction, point-to-plane ICP against the map built so far, keyframes, and an occupancy grid that removes blocks that were carried away. It runs on recorded data and is not part of the control loop: during a match the robots localise on the known field map (`locate.py`).
```bash
bash slam/run_slam.sh output/my_slam      # plays a match, records the sensors, runs SLAM, writes error figures (json), pictures and slam.mp4
```

## Changes from the original package
| Problem | Fix |
|---|---|
| Robot up to 1457 mm tall (rule: 1200) | `size.py`: the arm lowers itself while the legs extend, looking ahead along the trajectory; BR fingers 23 mm shorter |
| Regrasping the second Sky Block at 1.0 m made the robot too tall | BR carries one block per trip |
| Colour read from a few pixels | the image processing chain above |
| TR scraped the wall and tipped over on the stairs | return to the centre line before the first step |
| L2 columns placed off-centre, close to leaving the cell | placement point moved to the cell centre |
| The referee did not check dimensions | the referee measures length / width / height from the joint angles and reports violations |
| Match timer followed real time, so a slow computer cut the match short | the timer follows simulation time |

The height counts the robot only, not the block it holds (rules 11.6 and 11.7 say "the dimensions of TR/BR").
