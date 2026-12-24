# heal/heal_dls_ik.py

Moves HEAL's `rq_tool_tip` to a pose in `base_link`. `camera/aruco_to_robot.py` prints ready commands for it.

> **It moves at once: no Enter prompt, and no check of reach, joint limits or collisions.**

## Before you run
- The HEAL launch (`/joint_states`, `/robot_description` and `/velocity_controller/commands`).
- No other program may command the same arm: close any teleop or other move script first.

## Command
```bash
python3 heal/heal_dls_ik.py X Y Z QX QY QZ QW [MAX_RUNTIME_S]
```
Metres, quaternion x y z w.

## Things to know
- Speed limits: 0.04 m/s and 0.04 rad/s, so large turns are slow.
- Ends when the pose is reached, or after `MAX_RUNTIME_S` (default 25 s), wherever the arm is then.
- For short moves prefer `heal/heal_axis_move.py`: it checks the path and asks first.
- It has its own copy of the velocity commander and does not use `utils/`.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
