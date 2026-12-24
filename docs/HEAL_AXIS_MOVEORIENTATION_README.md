# heal/heal_axis_moveorientation.py

Meant to move along an axis **and** change the orientation. The second part is not written:

> **`--roll`, `--pitch` and `--yaw` are accepted but do nothing.** The script behaves exactly like `heal_axis_move.py`.

To rotate the tool, use `heal/heal_rotate.py`.

## Before you run
- The HEAL launch (`/joint_states`, `/robot_description` and `/velocity_controller/commands`).
- No other program may command the same arm: close any teleop or other move script first.

## Commands
```bash
python3 heal/heal_axis_moveorientation.py +z 0.05                 # 5 cm up
python3 heal/heal_axis_moveorientation.py -z 0.02 --speed 0.01    # 2 cm down, slowly
python3 heal/heal_axis_moveorientation.py +x 0.02 --frame tool    # along the tool's own X
```
The distance is in **metres** and always positive; the sign goes on the axis.

## Options
| Option | Default | Meaning |
|---|---|---|
| `--speed` | 0.02 | peak m/s (maximum 0.1) |
| `--frame` | `base` | `base` = `base_link` axis; `tool` = the tool's own axis at the start |
| `--tol` | 0.001 | final position tolerance, m |
| `--yes` | off | no Enter prompt |
| `--max-lag` | max(0.03, speed x 0.6) | stop if the arm falls this far behind, m |
| `--lambda-max` | 0.1 | damping near a singularity |
| `--skip-check` | off | skip the simulation before the move (not recommended) |
| `--log FILE`, `--no-log` | `logs/heal_axis_move_<time>.csv` | CSV log |

Safety checks and output are the same as in [HEAL_AXIS_MOVE_README.md](HEAL_AXIS_MOVE_README.md).
Its logs are also named `heal_axis_move_<time>.csv`.

**Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
