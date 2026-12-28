# Version 1: 4-wheel robots

The first version, kept to show how the project developed. The final version is [`match_v2`](../match_v2).

```bash
bash run_match.sh               # red team, with the Gazebo window
bash run_match.sh --headless    # no window
```
Logs and `score.json` are written to `output/`. The field model is shared with version 2, so keep both folders.

| File | Task |
|---|---|
| `urdf/robot_4wheel.urdf.xacro` | robot model, used for both TR and BR |
| `robot_core.py` | localisation (wheels, gyro, 2D LiDAR on a slice of the field mesh), driving, gripper |
| `tr.py`, `br.py` | programs of the two robots |
| `referee.py` | automatic referee |
| `results.csv` | the 8 evaluation matches: 95 points six times, 85 and 55 once |
