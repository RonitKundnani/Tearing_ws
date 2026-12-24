# teleop/prmth_tele_op.py

Drives HEAL by keyboard or by pushing it by hand, and records waypoints. It was written for the buzz-wire task.

## Before you run
- The HEAL launch (`/joint_states`, `/robot_description` and `/velocity_controller/commands`).
- No other program may command the same arm: close any teleop or other move script first.

## Command
```bash
python3 teleop/prmth_tele_op.py
python3 teleop/prmth_tele_op.py --ros-args -p waypoint_period_s:=1.0     # a waypoint every second
python3 teleop/prmth_tele_op.py --ros-args -p handguide_dry_run:=true    # show the hand force, do not follow it
```
Click the window first: keys only work while it has focus.

## Keys
| Key | Action |
|---|---|
| `q`/`a`, `w`/`s`, `e`/`d` (hold) | + / - X, Y, Z |
| `r`/`f` (hold) | turn joint6 (gripper) |
| `t`/`g`, `y`/`h` (hold) | + / - pitch, yaw |
| `Shift` (hold) | slow |
| `Space` | hand guiding on / off; hands off for about 1 s while it zeroes |
| `z` | zero the hand force again |
| `o` | start / stop recording |
| `p` | save a waypoint now |
| `u` | remove the last waypoint |
| `c` | close the gripper |
| `v` twice | open the gripper |
| `b` twice | gripper to `gripper_set_value` (0.5) |
| `Esc` | stop all motion |
| `x` | exit and save |

## Hand guiding, first time
1. Start with `-p handguide_dry_run:=true`.
2. Press `Space` with your hands off, and wait for `ACTIVE`.
3. Push the gripper toward +X: `F x` must become positive. If not, add `-p effort_sign:=1.0`.
4. Then run it without the dry run. Hand guiding only changes the position; rotate with the keys.

## Waypoints
Saved in `buzzwire_waypoints_<date>_<time>.csv` **in the folder you start it from**, with time, pose, joint angles and gripper state. Change it with `-p waypoint_file:=PATH`; `none` turns it off.

From another terminal:
```bash
ros2 service call /buzzwire/save_point std_srvs/srv/Trigger
ros2 service call /buzzwire/undo_point std_srvs/srv/Trigger
ros2 service call /buzzwire/record std_srvs/srv/SetBool "{data: true}"
```

## Useful parameters
| Parameter | Default | Meaning |
|---|---|---|
| `v` | 0.075 | keyboard speed, m/s and rad/s |
| `waypoint_period_s` | 5.0 | seconds between automatic waypoints |
| `handguide_max_lin` | 0.05 | fastest hand-guided motion, m/s |
| `handguide_force_limit` | 80 | hand guiding switches off above this force, N |
| `gripper_mode` | `process` | `none` disables the gripper keys |

The full list is in `defaults` in the script.

## Things to know
- There is no check for collisions or singularities.
- The script's help text mentions `buzz_point.py` and `heal_buzzwire_teach.py`. Neither is in this folder; use the commands above.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
