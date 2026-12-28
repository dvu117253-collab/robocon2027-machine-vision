# Robocon 2027: autonomous TR and BR robots in simulation

Final project for **ME4509 Machine Vision** ([course page](https://sites.google.com/view/bblab/teaching/machinevision_me4509)). The two robots of each team localise themselves, detect blocks with a 3D LiDAR and an ordinary colour camera, build towers, flip Sky Blocks and place the Mustika ball within a 180 s match.

## Where to start
| Folder | Content |
|---|---|
| [`match_v2/`](match_v2/README.md) | **Main version.** 8-wheel robots that climb steps, full match with an automatic referee |
| [`match/`](match), [`README_old_robot.md`](README_old_robot.md), [`FINAL_PROJECT.md`](FINAL_PROJECT.md) | Old version with a different robot and an RGB-D camera, kept for reference. It needs the `robocon2027_competition_ws` workspace, which is not in this repository |
| `report/` | Report builder of the old version |

**Report and videos:** [`docs/FinalProject_Report.pdf`](docs/FinalProject_Report.pdf); the four videos are in the [release](https://github.com/dvu117253-collab/robocon2027-machine-vision/releases/tag/v1.0).

## Run the main version
Requires Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8, `ros_gz`, `actuator_msgs`, `rmw_cyclonedds_cpp`, OpenCV, NumPy and a graphics card with OpenGL 3.3.

```bash
git clone https://github.com/dvu117253-collab/robocon2027-machine-vision.git
cd robocon2027-machine-vision/match_v2
bash run_match.sh red                 # one team, with the Gazebo window; builds itself the first time
bash run_match.sh                     # two-team match
SPEED=0.6 bash run_match.sh red      # slow or busy computer: simulate slower than real time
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
| **14** | **12/12** | 6 single-team + 6 two-team matches, simulated at 0.6 of real time |

From batch 14 on, the match clock follows simulation time and the simulation runs at 0.6 of real time, so a busy computer has much less effect on the result. Batches 12 and 13 mostly failed when the control programs could not keep up; this explanation fits the logs but was not proven by a separate experiment. The robots have **not** been shown to be reliable at full real-time speed on a busy computer.

In batch 14 every single-team match scored 1230 points; in two-team matches one team scored 770-860 and the other 605-610.

In two-team matches both teams run the same program; other opponent strategies have not been tested.

## Working together
1. Create your own branch: `git switch -c my-task`.
2. Edit in `match_v2/src/`, run `python3 -m pytest -q tests` and at least one match.
3. Push the branch and open a Pull Request into `main`.

Run outputs (`output/`), videos and build files are not committed. This repository is public: do not commit student IDs, phone numbers or passwords.

## Credits
The 8-wheel robot model and the first version of the program in `match_v2/` were written by a team member ([original README](match_v2/README_original.md)). The two ROS packages in `match_v2/src/` declare the Apache-2.0 licence. Part of the code was written and debugged with the help of an AI tool (Claude Code).
