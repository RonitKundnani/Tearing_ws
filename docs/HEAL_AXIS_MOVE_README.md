# heal/heal_axis_move.py

Moves the HEAL tool tip (`rq_tool_tip`) a set distance along one axis. The orientation is held.

## Before you run
- The HEAL launch (`/joint_states`, `/robot_description` and `/velocity_controller/commands`).
- No other program may command the same arm: close any teleop or other move script first.

## Commands
```bash
python3 heal/heal_axis_move.py +z 0.05                 # 5 cm up
python3 heal/heal_axis_move.py -z 0.02 --speed 0.01    # 2 cm down, slowly
python3 heal/heal_axis_move.py +x 0.02 --frame tool    # along the tool's own X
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

## Safety
- Refuses more than 0.30 m, goals below z = 0.05 m, and goals more than 0.80 m from the shoulder (moves back inward are allowed).
- Simulates the path first and refuses near a joint limit or singularity. It then prints the distance that is safe.
- HEAL's wrist is singular at joint5 = +-90 deg. If the message names joint5, turn that joint away first.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

## After the move
It prints the distance moved, the error, and how well the arm followed the commands (speed ratio and delay).
The limits are in `utils/heal_common.py` and are shared with the other HEAL scripts.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
