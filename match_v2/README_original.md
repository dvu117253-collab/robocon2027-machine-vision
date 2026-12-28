> README of the original package, translated from Vietnamese. It describes the package as delivered; files such as `cai_dat.sh`, `pixi.toml`, `robot/` and `video/` are not in this repository.

# Robocon 2027 simulation: autonomous TR and BR robots, red and blue teams

The two robots of each team see with LiDAR, camera and IMU, build towers and then place the yellow ball on the centre pole. A match lasts 180 seconds. Sample video: `video/mau_doi_xanh_180s.mp4`.

## Requirements
- 64-bit Linux (tested on Ubuntu 24.04). ROS and Gazebo need not be installed beforehand, no `sudo` needed. Other ROS versions on the machine are not affected.
- A graphics card with OpenGL 3.3 or later, because the LiDAR and camera are rendered on it. Tested machine: 16 GB RAM, RTX 4050.
- 8 GB of free disk space and a network connection for the first installation (downloads about 0.8 GB).
- Windows: Ubuntu in WSL2 may work, but was not tested.

## Run
Extract to a path without spaces or accented letters, for example `~/robocon2027_mo_phong`. Open a terminal in that folder:

    bash cai_dat.sh          # once only
    bash chay.sh             # two-team match, with the Gazebo window

| Command | Effect |
|---|---|
| `bash chay.sh red` | red team only (or `blue`: blue team only) |
| `QUAY=1 bash chay.sh` | records the whole match to `ket_qua/tran_co_diem.mp4`, then exits |

Finished towers, the ball and the score are printed in the terminal. At the end of the match the robots stop; close the Gazebo window to exit. Logs are in `ket_qua/`, and each run overwrites them.

## Content
| Place | Content |
|---|---|
| `robot/*.urdf` | final robot models as URDF: TR and BR, red and blue |
| `robot/*.sdf` | the same robots in Gazebo's XML format (SDF) |
| `src/robocon2027_robots` | robot code: control, perception, strategy, scoring referee, source xacro |
| `src/robocon2027_competition_simulator` | the field |
| `pixi.toml`, `pixi.lock` | list of ROS 2 Lyrical, Gazebo and libraries, locked to the tested versions |
| `cong_cu/` | video recording, timing |

At run time the robots are generated from `src/robocon2027_robots/urdf/*.xacro`. The files in `robot/` are exports for viewing or use elsewhere; editing them does not change the simulation.

## Troubleshooting
- **Message about spaces or accented letters in the path:** move the folder and run again.
- **Installation interrupted by a network loss:** run `bash cai_dat.sh` again; what was downloaded is kept.
- **Robot receives no LiDAR data:** install or update the graphics driver.
- **Slow computer, match slower than real time:** the match still lasts 180 simulated seconds, it only takes longer.
- **Folder moved after installation:** `chay.sh` reinstalls by itself.

To uninstall, delete this folder. Downloaded packages stay in `~/.cache/rattler` and can be deleted if pixi is not used for anything else.

## Good to know
- One change to the original field: a lining ring was added to the cup holding the yellow ball, because in the original the ball was stuck and could not be taken out. It is between `<!-- LOT` and `<!-- het LOT -->` in `robocon2027_arena.sdf`.
- The robots are sometimes taller than the 1200 mm allowed by the rules: BR up to 1457 mm, TR up to 1329 mm. Not fixed yet.
