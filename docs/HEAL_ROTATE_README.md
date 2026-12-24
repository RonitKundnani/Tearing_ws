# heal/heal_rotate.py

Rotates the HEAL tool about one axis while its tip (`rq_tool_tip`) stays in place.

## Before you run
- The HEAL launch (`/joint_states`, `/robot_description` and `/velocity_controller/commands`).
- No other program may command the same arm: close any teleop or other move script first.

## Commands
```bash
python3 heal/heal_rotate.py +z 20                 # +20 deg about base Z
python3 heal/heal_rotate.py -x 10 --frame tool    # -10 deg about the tool's own X
python3 heal/heal_rotate.py +z 10 --speed 0.05    # slower
```
The angle is in **degrees** and always positive; the sign of the axis gives the direction (right-hand rule).

## Options
| Option | Default | Meaning |
|---|---|---|
| `--frame` | `base` | `base` = axis of `base_link`; `tool` = the tool's own axis at the start |
| `--speed` | 0.10 | peak rad/s (maximum 0.30) |
| `--tol` | 0.5 | final orientation tolerance, deg |
| `--yes` | off | no Enter prompt |
| `--skip-check` | off | skip the simulation before the move (not recommended) |
| `--log FILE`, `--no-log` | `logs/heal_rotate_<time>.csv` | CSV log |

## Safety
- Refuses more than 90 deg at once.
- Simulates the whole rotation first, and refuses near a joint limit or singularity. It then prints the angle that is safe.
- Stops if the tip drifts more than 15 mm, or the rotation lags too far behind (0.08 rad, more at high speed).
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
