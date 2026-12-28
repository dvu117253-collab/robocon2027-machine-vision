# Robocon 2027: autonomous TR and BR robots

Final project of team ROAB for **ME4509E Machine Vision**. Two robots play a complete 180 s Robocon 2027 match in Gazebo on their own: they localise themselves, find blocks with a 3D LiDAR, read their colours with an ordinary camera, build towers and place the Mustika ball.

![Match, 1230 points](docs/match_v2.jpg)

**Results:** [report (PDF)](docs/FinalProject_Report.pdf) · [videos](https://github.com/dvu117253-collab/robocon2027-machine-vision/releases/tag/v1.0)

## Two robot versions
| | [Version 1](match_v1) | [Version 2](match_v2) (final) |
|---|---|---|
| Robot model | [4 wheels](match_v1/urdf), cannot climb the 300 mm step to L2 | [8 wheels on lifting axles](match_v2/src/robocon2027_robots/urdf), climbs to L2 |
| Sensors used in the match | 2D LiDAR, IMU, wheel odometry, colour image | 3D LiDAR, IMU, joint sensors, colour image |
| Result | 55-95 points (8 matches, 7 with a complete tower) | **1230 points** in all 6 single-team matches of the final series |
| Mustika ball | not possible | placed on the central pillar |

## Run it
Requires Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8 and a graphics card with OpenGL 3.3.

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-actuator-msgs ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-xacro ros-jazzy-robot-state-publisher python3-colcon-common-extensions python3-opencv python3-scipy python3-matplotlib
sudo apt install ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control        # only for version 1
git clone https://github.com/dvu117253-collab/robocon2027-machine-vision.git
cd robocon2027-machine-vision

bash run.sh v2 red      # version 2, one team (builds itself the first time)
bash run.sh v2          # version 2, two teams
bash run.sh v1          # version 1, red team
```
`run.sh` simulates at 0.6 of real time so that the computer can keep up; a match still lasts 180 simulated seconds. Use `SPEED=1` for real time. More commands (video, camera view, SLAM): [`match_v2/README.md`](match_v2/README.md)

Matches are not identical from run to run. In one later test of version 2 the robots dropped an Earth column and then the Mustika, and scored 740 points; the next run scored 1230 again.

## How the robot developed
| Step | Problem | What we changed |
|---|---|---|
| Version 1 | First complete match with 4-wheel robots: one L1 tower, at most 95 points | |
| New model | L2 towers and the Mustika need a robot that climbs steps | 8 wheels on lifting axles, 3D LiDAR, colour camera without depth |
| Rules | Robot up to 1457 mm tall, limit 1200 mm | The arm lowers itself when the legs extend |
| Image processing | Sky Block direction misread from a few pixels | HSV masks, homography, centroids and voting |
| Series 10, 11 | 9/10 and 10/10 matches passed at real time on an idle computer | |
| Series 12, 13 | 5/8 and 7/12: blocks dropped when the computer was busy | Match clock follows simulation time, simulation at 0.6 of real time |
| **Series 14** | **12/12 passed**, no violation; two-team matches 770-860 against 605-610 | |
| SLAM | The match uses a known field map | Separate program that builds the map from LiDAR and IMU, position error 3-18 mm in two matches |

![Version 1](docs/match_v1.jpg)

## Image processing and SLAM
![Image processing steps](docs/image_processing.jpg)
![Map built by SLAM](docs/slam_map.png)

## Credits
Team ROAB: Vũ Tiến Đạt (SLAM and localisation), Vũ Thành Vinh (8-wheel robot model, algorithms), Lương Hồng Phúc (image processing), Meslia Lemoine (strategy). The field comes from the [course simulator](https://github.com/shinichiba/robocon2027_competition_ws). Part of the code was written and debugged with an AI tool (Claude Code).
