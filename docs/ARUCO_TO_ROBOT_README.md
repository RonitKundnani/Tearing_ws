# camera/aruco_to_robot.py

Prints marker poses in the camera frame and in both robot base frames. No robot moves.

## Before you run
Start the camera:
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30
```

## Commands
```bash
python3 camera/aruco_to_robot.py --ids 10                 # both robots
python3 camera/aruco_to_robot.py --ids 10 --robot heal    # HEAL only
python3 camera/aruco_to_robot.py --ids 10 --robot none    # camera frame only
```

## Options
| Option | Default | Meaning |
|---|---|---|
| `--ids` | all | marker IDs |
| `--robot` | `both` | `both`, `franka`, `heal` or `none` |
| `--hover` | 0.05 | distance of the printed GRASP pose from the marker, m |
| `--size` | 0.060 | black square's side, m |
| `--report` | 30 | frames per printout |
| `--calib-franka`, `--calib-heal` | `config/cam2_to_*.yml` | calibration files |

## Output
For each marker: `CAMERA` pose, `marker` pose in each robot base, and a `GRASP` pose with the gripper pointing into the marker face. All are `X Y Z QX QY QZ QW`.

## Things to know
- The printed `franka_dls_ik.py` / `heal_dls_ik.py` commands **move the robot at once** if you run them, without any check.
- For a standing marker the GRASP pose is horizontal, into the board. That is not how the page is gripped.
- A marker seen small or head-on can give a wrong orientation here. The grasp scripts handle this with `--marker-plane`; this one does not.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
