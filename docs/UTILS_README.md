# utils/ - shared code

These files are imported by the scripts. Except for the two gripper files, running them does nothing useful.

## paths.py
Every file location: robot models, calibrations, and the two ROS workspaces outside this folder. Change a path here only.
`FRANKA_ROS_WS` and `ADDVERB_ROS_WS` can also be set as environment variables.

## robots.py
`FRANKA` and `HEAL`: topics, frames, joint limits, reach, lowest height and lag limits. Used by the task, the grasp scripts and the transform check.
`franka/axis_move.py` and `franka/franka_rotate.py` have their own limits at the top of the file.

## heal_common.py
HEAL's joint limits, speeds, damping and singularity limits, with the helper functions that use them.
**Shared by all HEAL move scripts that import it:** a change here changes all of them.

## kinematics.py
| Name | Use |
|---|---|
| `Kin` | forward kinematics and Jacobian from a URDF file |
| `simulate` | follows a straight line on the model; reports limits, singularities and reach |
| `limit_problem` | is a joint too close to its limit? |
| `load_tf` | reads `franka_to_heal.yml` |
| `quat_to_rot`, `rot_to_quat`, `quat_from_rotvec` | rotation conversions (quaternions x y z w) |
| `heal_quat_matching` | HEAL orientation that matches the Franka gripper |

## arm_motion.py
| Name | Use |
|---|---|
| `Arm` | one arm: `pose()`, `move(point, quaternion, label)`, `close()` |
| `check_target` | checks a move and returns the reason if it is not possible |
| `read_joint_states` | reads the present joints once |

Always call `Arm.close()` in a `finally` block, and start ROS with `SignalHandlerOptions.NO`. Otherwise Ctrl+C can leave the arm moving.

## marker_rotate.py
`run` finds an axis of the marker with cam2 and rotates one arm about it. Used by both `*_rotate_marker.py` scripts; the rotation itself comes from `franka_rotate.py` and `heal_rotate.py`, so a change there also changes these.

## marker_move.py
`run` moves one arm in a straight line along an axis of the marker. Used by both `*_axis_move_marker.py` scripts. The axis comes from `marker_rotate.py` and the motion from `arm_motion.py`.

## joint_motion.py
| Name | Use |
|---|---|
| `move_joints` | moves all joints of either arm together, with the mover of `heal/heal_init.py`; stops if the arm is blocked |
| `body_points`, `arm_gaps` | centre line of an arm, and its distance to the other arm during a joint move |

## heal_approach.py
| Name | Use |
|---|---|
| `plan_joint_approach` | finds HEAL joint angles for a pose, away from singularities |
| `joint_path_problem` | does the tool or wrist go too low on the way? |
| `joint_move` | makes the joint-space move |
| `find_tilt` | smallest gripper lean that makes a target reachable |
| `solve_ik` | inverse kinematics on the model |

## aruco.py
`detect_marker` returns the median pose of one marker. The other functions convert it to a robot frame and check that it can be trusted.
`MARKER_SIZE` (0.060 m) here is used by the task and the grasp scripts.

## dls_velocity_commander.py
ROS node that turns a wanted tool velocity into joint velocities, 100 times a second. The motion comes from the `custom_ds` function that a script passes in.
For HEAL it also limits how fast the joint velocities may change.

## quintic_planner.py
Smooth joint-space path between two sets of joint angles (`QuinticJointSpacePlanner`). No script uses it at the moment.

## gripper_commands/
| File | Class |
|---|---|
| `franka_gripper.py` | `FrankaGripperController`: `open_gripper`, `close_gripper`, `homing_gripper`, `set_load` |
| `heal_dynamixel_gripper.py` | `GripperController`: `open_gripper`, `close_gripper`, `set` |

Running one of these files directly **moves that gripper**. Use the scripts in `gripper/` instead.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
