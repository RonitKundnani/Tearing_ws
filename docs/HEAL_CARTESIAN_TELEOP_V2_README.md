# teleop/heal_example_cartesian_teleop_V2.py

Drives HEAL by keyboard. A simple teleop without recording or gripper; `prmth_tele_op.py` is the fuller version.

## Before you run
- The HEAL launch (`/joint_states`, `/robot_description` and `/velocity_controller/commands`).
- No other program may command the same arm: close any teleop or other move script first.

## Command
```bash
python3 teleop/heal_example_cartesian_teleop_V2.py
python3 teleop/heal_example_cartesian_teleop_V2.py --ros-args -p v:=0.03    # slower
```
Click the window first: keys only work while it has focus.

## Keys
| Key (hold) | Action |
|---|---|
| `q`/`a`, `w`/`s`, `e`/`d` | + / - X, Y, Z |
| `r`/`f`, `t`/`g`, `y`/`h` | + / - roll, pitch, yaw |
| `Esc` | stop |
| `x` | exit |

## Parameters
| Parameter | Default | Meaning |
|---|---|---|
| `v` | 0.075 | speed, m/s and rad/s |
| `tip_link` | `end-effector` | frame that is moved |
| `damping` | 0.05 | damping of the inverse kinematics |
| `exit_key` | `x` | exit key |

## Things to know
- There is no check for joint limits, collisions or singularities.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
