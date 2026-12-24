# axis_move.py

Moves the Franka FR3 end effector a set distance along one Cartesian axis (±x, ±y, ±z), starting from wherever the arm is now. Orientation is held fixed during the move.

It uses `utils/dls_velocity_commander.py` without changes. The trajectory is passed to the commander as its `custom_ds`.

## Usage

```bash
python3 franka/axis_move.py <axis> <distance_m> [options]
```

| Example | Effect |
|---|---|
| `python3 franka/axis_move.py +z 0.10` | 10 cm up (base frame) |
| `python3 franka/axis_move.py -z 0.02 --speed 0.01` | 2 cm down at a peak speed of 1 cm/s |
| `python3 franka/axis_move.py -x 0.05` | 5 cm toward −x |
| `python3 franka/axis_move.py +z 0.02 --frame tool` | 2 cm along the gripper's own z axis |

Distance is in **metres** (`0.10` = 10 cm).

### Options

| Option | Default | Meaning |
|---|---|---|
| `axis` | — | `+x -x +y -y +z -z` |
| `dist` | — | distance in metres, from 0 up to 0.30 |
| `--speed` | `0.02` | peak speed in m/s (maximum 0.1) |
| `--frame` | `base` | `base`: axis in `fr3_link0`. `tool`: axis in the end-effector frame at the start pose |
| `--tol` | `0.001` | final position tolerance in metres |
| `--yes` | off | skip the "Press Enter" confirmation |
| `--joint-topic` | `/NS_1/franka/joint_states` | joint state topic |

## What happens when you run it

1. The script waits for `robot_description` and joint states. Until you start the move it sends **zero velocity**, so the arm holds still.
2. It reads the current pose with forward kinematics (FK). This is the start pose `p0, q0`.
3. It prints the start, goal, direction and duration, then waits for Enter.
4. The arm moves to `p1 = p0 + dist · axis`.
5. Once the arm is within `--tol` of the goal for 0.3 s, the script publishes zero velocity and exits. It then prints the distance moved, the final error and the maximum tracking error.

The move always starts from the **current pose**, never from a home position.

## Trajectory

The position along the axis follows a minimum-jerk (quintic) curve:

```
s(τ) = 10τ³ − 15τ⁴ + 6τ⁵,    τ = t / T
p_d(t) = p0 + d · s(τ) · u
```

Velocity and acceleration are zero at both ends, so the motion starts and stops smoothly. The duration is `T = 1.875 · d / speed`, which makes the peak speed equal `--speed`. For example, 10 cm at 2 cm/s takes 9.4 s.

Each control tick (100 Hz), the commander receives this twist:

```
v = v_d(t) + Kp · (p_d(t) − p)      planned velocity + position correction
ω = Kr · log(q0 · q⁻¹)              hold the start orientation
```

The DLS solver converts the twist into joint velocities.

## Safety

The script refuses to start if:
- the distance is greater than 0.30 m
- the goal is below z = 0.05 m
- the goal is more than 0.78 m from the shoulder (`fr3_joint2`, at z = 0.333 m) and farther out than the start. Full stretch is 0.858 m, and the arm is singular near it. Moves back toward the robot are always allowed.

It stops the arm (publishes zero velocity) if:
- the arm falls behind the planned path by more than `max(10 mm, speed × 0.25 s)`. That is 10 mm at the default 2 cm/s and 25 mm at 10 cm/s; the limit used is printed before the move.
- the arm has not settled at the goal 5 s after the planned end
- you press Ctrl-C

**For a first run, use a small, slow move**, such as `-z 0.02 --speed 0.01`. Check the printed goal before pressing Enter.

## Configuration

These constants are at the top of `axis_move.py`:

| Constant | Value | Purpose |
|---|---|---|
| `ROBOT_NS` | `/NS_1` | topic namespace |
| `BASE_LINK`, `TIP_LINK` | `fr3_link0`, `fr3_link8` | KDL chain |
| `JOINT_NAMES` | `fr3_joint1..7` | joint names, in the order the velocity controller expects |
| `KP_POS`, `KR_ORI` | 2.0, 1.0 | feedback gains (1/s) |
| `MAX_DIST`, `MIN_Z`, `MAX_REACH` | 0.30, 0.05, 0.78 m | goal limits (`MAX_REACH` is measured from `SHOULDER`) |
| `MAX_TRACK_ERR`, `TRACK_LAG_S` | 0.01 m, 0.25 s | abort threshold: `max(MAX_TRACK_ERR, speed × TRACK_LAG_S)` |
| `ANGULAR_SPEED` | 0.10 rad/s | angular velocity cap |
| `DLS_DAMPING` | 0.05 | DLS damping λ |

The linear velocity cap is set automatically to `1.5 · speed + 0.005` m/s. This leaves room for the correction term on top of the planned velocity.

## Notes

- Positions are of `fr3_link8`, not the gripper tip. Orientation is held fixed, so every point on the gripper moves by the same distance and in the same direction.
- On the command line, `-x`, `-y` and `-z` would normally be read as option flags. The script handles this, so `-z 0.02` works as written.

## Requirements

### Files
```
franka/axis_move.py
utils/__init__.py
utils/dls_velocity_commander.py
```
`utils/` must stay next to the `franka/` folder, as it is in `tearing_ws`.

### Packages (ROS 2 Humble, Python 3.10)

| Import | Install |
|---|---|
| `rclpy`, `geometry_msgs`, `sensor_msgs`, `std_msgs` | `source /opt/ros/humble/setup.bash` |
| `urdf_parser_py` | `sudo apt install ros-humble-urdfdom-py` |
| `PyKDL` | `sudo apt install python3-pykdl` |
| `kdl_parser_py` | not packaged for ROS 2. Install it from source: the `kdl_parser_py` folder of the ROS 1 `kdl_parser` repo, with `pip install .` |
| `numpy` | `sudo apt install python3-numpy` |

Use the system Python that ROS uses (`python3` / `/bin/python`), not a conda or venv Python.

To check that everything imports, run this from `~/tearing_ws`:
```bash
source /opt/ros/humble/setup.bash
python3 -c "import rclpy, PyKDL, kdl_parser_py, urdf_parser_py, numpy; from utils.dls_velocity_commander import DLSVelocityCommander; print('ok')"
```

### Robot side
- `/NS_1/robot_description`, published latched (transient local)
- `/NS_1/franka/joint_states`
- a joint velocity controller listening on `/NS_1/joint_velocity_controller/commands` (`Float64MultiArray`, 7 values)
