# Robocon 2027: autonomous TR and BR robots in simulation

Final project for **ME4509 Machine Vision** ([course page](https://sites.google.com/view/bblab/teaching/machinevision_me4509)). The two robots of each team localise themselves, detect blocks with a 3D LiDAR and an ordinary colour camera, build towers, flip Sky Blocks and place the Mustika ball within a 180 s match.

> **Work in progress.** Reliability is still being tested, see Results.

## Where to start
| Folder | Content |
|---|---|
| [`match_v2/`](match_v2/README.md) | **Main version.** 8-wheel robots that climb steps, full match with an automatic referee |
| [`match/`](match), [`README_old_robot.md`](README_old_robot.md), [`FINAL_PROJECT.md`](FINAL_PROJECT.md) | Old version with a different robot and an RGB-D camera, kept for reference. It needs the `robocon2027_competition_ws` workspace, which is not in this repository |
| `report/` | Report builder of the old version; the new report is not written yet |

## Run the main version
Requires Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8, `ros_gz`, `actuator_msgs`, `rmw_cyclonedds_cpp`, OpenCV, NumPy and a graphics card with OpenGL 3.3.

```bash
git clone https://github.com/dvu117253-collab/robocon2027-machine-vision.git
cd robocon2027-machine-vision/match_v2
bash chay.sh red                 # one team, with the Gazebo window; builds itself the first time
bash chay.sh                     # two-team match
TOC_DO=0.6 bash chay.sh red      # slow or busy computer: simulate slower than real time
python3 -m pytest -q tests       # tests, no Gazebo needed
```

## Results
A match **passes** when: a single team scores the full 1230 points with no violation; in a two-team match there is no violation and no robot tips over or gets stuck.

| Batch | Passed | Notes |
|---|---|---|
| 10 | 9/10 | real-time speed, idle computer |
| 11 | 10/10 | real-time speed, idle computer |
| 12 | 5/8 | recording video at the same time, computer overloaded, stopped early |
| 13 | 7/12 | real-time speed, computer busy with other work |

A new batch, with the match clock in simulation time and a speed of 0.6, is running. In two-team matches both teams run the same program; other opponent strategies have not been tested.

## Working together
1. Create your own branch: `git switch -c my-task`.
2. Edit in `match_v2/src/`, run `python3 -m pytest -q tests` and at least one match.
3. Push the branch and open a Pull Request into `main`.

Run outputs (`ket_qua/`), videos and build files are not committed. This repository is public: do not commit student IDs, phone numbers or passwords.

## Credits
The 8-wheel robot model and the first version of the program in `match_v2/` were written by a team member ([original README](match_v2/README_original.md)). The two ROS packages in `match_v2/src/` declare the Apache-2.0 licence. Part of the code was written and debugged with the help of an AI tool (Claude Code).
