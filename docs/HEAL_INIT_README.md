# heal/heal_init.py

Brings HEAL to a saved start pose, moving all joints together. This is not the all-zero home used by `tasks/reset_arms.py`.

## Before you run
- The HEAL launch (`/joint_states`, `/robot_description` and `/velocity_controller/commands`).
- No other program may command the same arm: close any teleop or other move script first. The script refuses and names the other program.

## Command
```bash
python3 heal/heal_init.py
```
It prints the present angles, the target and the size of each joint's move, then waits for **Enter**.

## Home angles
| Joint | rad |
|---|---|
| joint1 | -0.90792 |
| joint2 | 0.869769 |
| joint3 | 0.337065 |
| joint4 | -0.460476 |
| joint5 | 1.99165 |
| joint6 | 0.209929 |

Change them in `INIT_JOINTS` at the top of the script.

## Things to know
- The fastest joint moves at 0.25 rad/s (`MAX_JOINT_VEL`).
- The tool does **not** move in a straight line, and the path is not checked for collisions. Make sure the way is free.
- Stops if `/joint_states` goes silent or the move takes too long.
- `utils/heal_approach.py` and `utils/joint_motion.py` use the mover in this file.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
