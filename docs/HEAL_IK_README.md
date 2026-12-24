# heal/heal_ik.py

Moves HEAL's `end-effector` frame to a pose in `base_link`: it solves the joint angles first, then moves the joints.

## Before you run
- The HEAL launch (`/joint_states`, `/robot_description` and `/velocity_controller/commands`).
- No other program may command the same arm: close any teleop or other move script first. The script refuses and names the other program.

## Commands
```bash
python3 heal/heal_ik.py                        # the saved vertical pose
python3 heal/heal_ik.py X Y Z QX QY QZ QW      # any pose (metres, quaternion x y z w)
```
It prints the solution and how far each joint will turn, then waits for **Enter**. Look at the largest joint move before you accept: it can be more than 100 deg.

The saved pose is `TARGET_POS` / `TARGET_QUAT` at the top of the script. The older tearing pose is there as a comment.

## Things to know
- The frame is `end-effector`, **not** `rq_tool_tip` as in the other HEAL move scripts. Do not swap poses between them.
- The tool does not move in a straight line, and collisions are not checked.
- `IK DID NOT converge` means the pose is out of reach or outside the joint limits. Nothing moves.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
