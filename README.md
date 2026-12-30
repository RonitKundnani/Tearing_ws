# tearing_ws

Two arms, **Franka FR3** and **Addverb HEAL**, take a page from a paper stand, lift it, twist it
and tear it. A fixed RealSense camera (cam2) finds the ArUco marker on the stand.

Run every command from this folder, with the system Python that ROS uses.

## Run the task

**1. Start the two robot launches and the camera:**
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30
```

**2. Build up in this order.** Close any teleop first, and keep the e-stop in reach. **Ctrl+C** stops the arms; do not close
the terminal while an arm moves, because then no stop command is sent.
```bash
python3 tasks/tearing_task.py --dry-run                        # nothing moves
python3 tasks/tearing_task.py --no-grippers --until approach   # stop above the page
python3 tasks/tearing_task.py --no-grippers --until descend    # check the grasp points by eye
python3 tasks/tearing_task.py --until lift                     # stop before the twist
python3 tasks/tearing_task.py --until twist                    # stop before the tear
python3 tasks/tearing_task.py                                  # full run
```

| Stage | What happens | Moves |
|---|---|---|
| 1 check | drivers, camera and grippers are up; nobody else commands the arms | nothing |
| 2 detect | marker pose, taken once before an arm can block the camera | nothing |
| 3 plan | every move of both arms simulated; refused as a whole if one fails | nothing |
| 4 open | both grippers open | fingers |
| 5 approach | HEAL, then Franka, to a point above the page | one arm at a time |
| 6 descend | Franka, then HEAL, straight down to the grasp point | one arm at a time |
| 7 grip | Franka closes, then HEAL | fingers |
| 8 lift | both arms up at the same time; if one stops, both stop | both arms |
| 9 twist | both tools turn in place about the marker's X: Franka -70, HEAL +70 deg | both arms |
| 10 tear | Franka moves along the marker's -Z, HEAL along +Z | both arms |
| 11 hold | hold the page; `r` releases it | nothing |

**3. Afterwards, put everything back:** both grippers open, then Franka goes home, then HEAL. Close the task first.
```bash
python3 tasks/reset_arms.py --dry-run     # nothing moves
python3 tasks/reset_arms.py               # Enter before every step
python3 tasks/reset_arms.py --auto        # one Enter for everything
```

### Settings: `config/tearing.yml`

| Setting | Now | Confirmed on the robots? |
|---|---|---|
| `franka.id`, `heal.id` | 10, 10 | **yes**, both arms use marker 10 |
| `franka.offset_x`, `franka.up` | 0.06, 0.125 | no |
| `heal.offset_x`, `heal.up` | -0.1, 0.12 | no |
| `franka.turn`, `heal.turn` | off (both grippers point down) | no |
| `approach.clearance` | 0.08 | no |
| `lift.distance` | 0.10 | no |
| `twist.franka`, `twist.heal` | -70, 70 | angles run with the `*_rotate_marker.py` scripts, not in the task |
| `tear.axis`, `tear.franka`, `tear.heal` | z, -0.10, 0.10 | no |

`offset_x` and `up` are the old `--offset-x` and `--hover` (with `--hover-axis y`). Try a value for one run with
`--set franka.up=0.13`; when it is right, write it in the file and update this table.
Each run saves its settings, grasp poses, errors and result in `logs/tearing_<time>.yml`.

## Files and run commands

Each script has a guide with its options, limits and safety notes.
"Simulated" = tested with simulated arms, camera and grippers, not yet from this folder on the real ones.

### Task and grasping
| File | Guide | What it does | Run | Status |
|---|---|---|---|---|
| `tasks/tearing_task.py` | [guide](docs/TEARING_TASK_README.md) | the whole sequence above | `python3 tasks/tearing_task.py --dry-run` | up to the lift: run on the real robots; twist and tear: simulated |
| `tasks/reset_arms.py` | [guide](docs/RESET_ARMS_README.md) | opens both grippers, then Franka home, then HEAL home | `python3 tasks/reset_arms.py` | simulated; `--dry-run` on the real arms |
| `grasp/franka_aruco_grasp.py` | [guide](docs/ARUCO_GRASP_README.md) | Franka alone to a marker | `python3 grasp/franka_aruco_grasp.py --id 10 --marker-plane vertical --hover-axis y --hover 0.125 --offset-x 0.06` | simulated |
| `grasp/heal_aruco_grasp.py` | [guide](docs/ARUCO_GRASP_README.md) | HEAL alone to a marker | `python3 grasp/heal_aruco_grasp.py --id 10 --marker-plane vertical --hover-axis y --hover 0.125 --offset-x -0.06` | simulated |

The two grasp scripts go straight to the point, without stopping above the page first.

### Grippers
| File | Guide | What it does | Run | Status |
|---|---|---|---|---|
| `gripper/franka_gripper_cmd.py` | [guide](docs/FRANKA_GRIPPER_CMD_README.md) | open / close / home the Franka hand | see below | simulated |
| `gripper/heal_gripper_cmd.py` | [guide](docs/HEAL_GRIPPER_CMD_README.md) | open / close / set the HEAL gripper | see below | simulated |

```bash
# Franka
python3 gripper/franka_gripper_cmd.py open                 # fully open (8 cm)
python3 gripper/franka_gripper_cmd.py open --width 0.05    # open to 5 cm
python3 gripper/franka_gripper_cmd.py close                # close on whatever is there (40 N)
python3 gripper/franka_gripper_cmd.py close --force 30     # gentler
python3 gripper/franka_gripper_cmd.py home                 # calibrate the fingers; keep the hand empty

# HEAL
python3 gripper/heal_gripper_cmd.py open                     # fully open
python3 gripper/heal_gripper_cmd.py close                    # fully close (force 100, driver units)
python3 gripper/heal_gripper_cmd.py close --force 40         # gentler
python3 gripper/heal_gripper_cmd.py set 0.5                  # half open (0 = closed, 1 = open)
```

The fingers move at once, without an Enter prompt. The robot launch must be running. `done` does not
mean that something is held: check by eye. For HEAL it only means the command was sent, so also read the driver's
answer printed above it (`success=True` or `False`). `tasks/tearing_task.py` opens and closes the grippers itself;
its forces are `grip.franka_force` and `grip.heal_force` in `config/tearing.yml`.

### Franka
| File | Guide | What it does | Run | Status |
|---|---|---|---|---|
| `franka/axis_move.py` | [guide](docs/AXIS_MOVE_README.md) | straight move along one axis | `python3 franka/axis_move.py +z 0.05` | simulated |
| `franka/franka_axis_move_marker.py` | [guide](docs/FRANKA_AXIS_MOVE_MARKER_README.md) | straight move along an axis of the ArUco marker | `python3 franka/franka_axis_move_marker.py +x 0.05` | simulated |
| `franka/franka_rotate.py` | [guide](docs/FRANKA_ROTATE_README.md) | rotate the tool in place | `python3 franka/franka_rotate.py +z 20` | simulated |
| `franka/franka_rotate_marker.py` | [guide](docs/FRANKA_ROTATE_MARKER_README.md) | rotate the tool in place about an axis of the ArUco marker | `python3 franka/franka_rotate_marker.py -z 20` | simulated; `--check-only` on the real arm |
| `franka/franka_dls_ik.py` | [guide](docs/FRANKA_DLS_IK_README.md) | go to a pose of `fr3_hand_tcp`. **Moves at once, no Enter prompt** | `python3 franka/franka_dls_ik.py X Y Z QX QY QZ QW` | simulated |

### HEAL
| File | Guide | What it does | Run | Status |
|---|---|---|---|---|
| `heal/heal_init.py` | [guide](docs/HEAL_INIT_README.md) | saved start pose; not the all-zero home of `reset_arms.py` | `python3 heal/heal_init.py` | simulated |
| `heal/heal_ik.py` | [guide](docs/HEAL_IK_README.md) | go to a pose of `end-effector`; no arguments = saved vertical pose | `python3 heal/heal_ik.py X Y Z QX QY QZ QW` | simulated |
| `heal/heal_dls_ik.py` | [guide](docs/HEAL_DLS_IK_README.md) | go to a pose of `rq_tool_tip`. **Moves at once, no Enter prompt** | `python3 heal/heal_dls_ik.py X Y Z QX QY QZ QW` | simulated |
| `heal/heal_axis_move.py` | [guide](docs/HEAL_AXIS_MOVE_README.md) | straight move along one axis | `python3 heal/heal_axis_move.py +z 0.05` | simulated |
| `heal/heal_axis_move_marker.py` | [guide](docs/HEAL_AXIS_MOVE_MARKER_README.md) | straight move along an axis of the ArUco marker | `python3 heal/heal_axis_move_marker.py -x 0.05` | simulated |
| `heal/heal_rotate.py` | [guide](docs/HEAL_ROTATE_README.md) | rotate the tool in place | `python3 heal/heal_rotate.py +z 20` | simulated |
| `heal/heal_rotate_marker.py` | [guide](docs/HEAL_ROTATE_MARKER_README.md) | rotate the tool in place about an axis of the ArUco marker | `python3 heal/heal_rotate_marker.py +z 20` | simulated; `--check-only` on the real arm |
| `heal/heal_axis_moveorientation.py` | [guide](docs/HEAL_AXIS_MOVEORIENTATION_README.md) | same as `heal_axis_move.py`; `--roll/--pitch/--yaw` do nothing yet | `python3 heal/heal_axis_moveorientation.py +z 0.05` | simulated |

`end-effector` and `rq_tool_tip` are different frames: do not swap poses between those scripts.

### Camera (no robot moves)
| File | Guide | What it does | Run | Status |
|---|---|---|---|---|
| `camera/aruco_detection.py` | [guide](docs/ARUCO_DETECTION_README.md) | are markers 10 and 11 seen? | `python3 camera/aruco_detection.py` | simulated |
| `camera/pose_calculation.py` | [guide](docs/POSE_CALCULATION_README.md) | marker positions | `python3 camera/pose_calculation.py` | simulated |
| `camera/xyz_distance.py` | [guide](docs/XYZ_DISTANCE_README.md) | the same, plus X/Y/Z distance between the two | `python3 camera/xyz_distance.py` | simulated |
| `camera/aruco_to_robot.py` | [guide](docs/ARUCO_TO_ROBOT_README.md) | marker poses in both robot frames | `python3 camera/aruco_to_robot.py --ids 10` | simulated |

### Force
| File | Guide | What it does | Run | Status |
|---|---|---|---|---|
| `force/record_force.py` | [guide](docs/RECORD_FORCE_README.md) | no robot moves: records and plots the force on Franka's hand, zeroed first | `python3 force/record_force.py --name lift` | tested on the real Franka standing still; pulling simulated |
| `force/record_force_angle.py` | [guide](docs/RECORD_FORCE_ANGLE_README.md) | no robot moves: records and plots force, displacement and turning angle of Franka's hand together | `python3 force/record_force_angle.py --name twist_and_pull` | used on the real Franka for a twist and pull |
| `force/franka_force_pull.py` | [guide](docs/FRANKA_FORCE_PULL_README.md) | force controller: the Franka pulls with a chosen force along a marker axis | `python3 force/franka_force_pull.py -z 5 --travel 0.02` | used on the real Franka with paper |

**Results:** [results/README.md](results/README.md) - force of the page while twisting and pulling, with graphs.

### Teleop, checks, old
| File | Guide | What it does | Run | Status |
|---|---|---|---|---|
| `teleop/prmth_tele_op.py` | [guide](docs/PRMTH_TELE_OP_README.md) | HEAL by keyboard or hand guiding, records waypoints | `python3 teleop/prmth_tele_op.py` | starts; keys not tested |
| `teleop/heal_example_cartesian_teleop_V2.py` | [guide](docs/HEAL_CARTESIAN_TELEOP_V2_README.md) | HEAL by keyboard | `python3 teleop/heal_example_cartesian_teleop_V2.py` | starts; keys not tested |
| `transform_check/franka_then_heal_point.py` | [guide](docs/FRANKA_THEN_HEAL_POINT_README.md) | both arms visit the same point, to test the transform | `python3 transform_check/franka_then_heal_point.py X Y Z QX QY QZ QW` | simulated |
| `archive/heal_axis_move_old.py` | [guide](docs/HEAL_AXIS_MOVE_OLD_README.md) | old version, crashes while stopping | do not use on the robot | - |

### Shared code in `utils/` (not run directly, [guide](docs/UTILS_README.md))
| File | What it holds |
|---|---|
| `paths.py` | every file location and the ROS workspace paths |
| `robots.py` | topics, frames and limits of both arms |
| `heal_common.py` | HEAL limits, damping and lag limits, shared by the HEAL scripts |
| `kinematics.py` | rotation math, transforms, move simulation |
| `arm_motion.py` | moves one arm along a checked straight line |
| `marker_rotate.py` | finds the marker axis and runs both `*_rotate_marker.py` scripts |
| `marker_move.py` | runs both `*_axis_move_marker.py` scripts |
| `joint_motion.py` | joint-space move of either arm, distance between the arms |
| `heal_approach.py` | HEAL joint-space move, for when a straight line is not possible |
| `aruco.py` | marker detection; `MARKER_SIZE` for the task and grasp scripts |
| `dls_velocity_commander.py` | velocity controller node used by the move scripts |
| `quintic_planner.py` | joint-space planner (not used at the moment) |
| `gripper_commands/` | one class per gripper. Running these files directly moves the gripper |

`MARKER_SIZE` is set separately in `camera/pose_calculation.py` and `camera/xyz_distance.py`.

### Settings and models
| File | Meaning |
|---|---|
| `config/tearing.yml` | settings of the task |
| `config/cam2_to_franka.yml` | cam2 to Franka base, measured |
| `config/cam2_to_heal.yml` | cam2 to HEAL base = `franka_to_heal` x `cam2_to_franka` |
| `config/franka_to_heal.yml` | Franka base to HEAL base, from the two cam1 files |
| `config/cam1_to_franka.yml`, `config/cam_to_robot_heal_real.yml` | cam1 to each robot base |
| `urdf/fr3.urdf`, `urdf/heal.urdf` | robot models for the checks before a move |

If the camera or a robot base moves, the calibration must be redone and the computed files recalculated. The
`update_transforms.py` named in their headers is not in this folder. Quaternions are **w x y z** in these
files and **x y z w** on the command line.

## Outside this folder

Only the built ROS 2 workspaces with the drivers and gripper messages: `franka_ros2_ws` and `addverb_ws`.
Their paths are in `utils/paths.py`; `FRANKA_ROS_WS` and `ADDVERB_ROS_WS` override them.
