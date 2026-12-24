# franka_aruco_grasp.py / heal_aruco_grasp.py

These scripts find an ArUco marker with **cam2** and move a robot's gripper to it:

- `franka_aruco_grasp.py` moves the Franka FR3. The tool frame is `fr3_hand_tcp` (the point between the finger tips).
- `heal_aruco_grasp.py` moves the Addverb HEAL. The tool frame is `rq_tool_tip` (the Robotiq 85 finger tips).

Both scripts have the same steps and the same options. HEAL has three extra options: `--approach`, `--max-tilt` and the joint-space approach.

The scripts do not open or close the gripper. They use `utils/dls_velocity_commander.py` without changes.

## Before you run

These must be running, all with `ROS_DOMAIN_ID=37`:

| What | Topics the script uses |
|---|---|
| RealSense camera, with **depth aligned to colour** | `/camera/camera/color/image_raw`, `/camera/camera/color/camera_info`, `/camera/camera/aligned_depth_to_color/image_raw` |
| Franka (for the Franka script) | `/NS_1/franka/joint_states`, `/NS_1/joint_velocity_controller/commands`, `/NS_1/robot_description` |
| HEAL driver (for the HEAL script) | `/joint_states`, `/velocity_controller/commands`, `/robot_description` |

You do not need a separate detection node. Each script does its own detection.

Close any teleop or IK script that commands the same arm. The HEAL controller stops if two programs publish to it at once.

To check that the camera is running:
```bash
ros2 topic hz /camera/camera/color/image_raw          # ~15-30 Hz
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
```

## Commands

Run everything from `~/tearing_ws`. The marker used in these examples is ID 10 on the standing board. Each motion waits for **Enter**, and **Ctrl+C** stops the arm.

### Franka

```bash
cd ~/tearing_ws

# 4 cm above the marker (along its green +Y arrow), no descent
python3 grasp/franka_aruco_grasp.py --id 10 --marker-plane vertical --hover-axis y --hover 0.04

# same, shifted 3 cm along the marker's red +X arrow (use -0.03 for the other side)
python3 grasp/franka_aruco_grasp.py --id 10 --marker-plane vertical --hover-axis y --hover 0.04 --offset-x 0.03

# marker lying FLAT on an object: hover 5 cm above it, then descend slowly onto it
python3 grasp/franka_aruco_grasp.py --id 10 --marker-plane horizontal

# flat marker: only hover above it, never descend (a good first test)
python3 grasp/franka_aruco_grasp.py --id 10 --marker-plane horizontal --no-descend

# flat marker: stop the descent 3 cm above the marker centre
python3 grasp/franka_aruco_grasp.py --id 10 --marker-plane horizontal --grasp-offset 0.03
```

### HEAL

```bash
cd ~/tearing_ws

# 4 cm above the marker (along its green +Y arrow), no descent
python3 grasp/heal_aruco_grasp.py --id 10 --marker-plane vertical --hover-axis y --hover 0.04

# 4 cm above, 3 cm along the marker's -X; the gripper may lean up to 20 deg if it cannot point straight down
python3 grasp/heal_aruco_grasp.py --id 10 --marker-plane vertical --hover-axis y --hover 0.04 --offset-x -0.03 --max-tilt 20

# marker lying FLAT: hover, then descend
python3 grasp/heal_aruco_grasp.py --id 10 --marker-plane horizontal

# force a joint-space approach (for example, when HEAL starts stretched out)
python3 grasp/heal_aruco_grasp.py --id 10 --marker-plane vertical --hover-axis y --hover 0.04 --approach joint
```

### To check the plan without moving

Run any of the commands above and type anything other than Enter (for example `n`) at the first prompt. The script stops before anything moves. It prints:

- the marker position in the robot base,
- the hover pose as `X Y Z QX QY QZ QW`,
- the result of the path check.

## What the script does

1. **Detect.** The marker is detected in 60 camera frames.
   - **Position** comes from the depth camera at the marker centre. It does not depend on the printed marker size.
   - **Orientation** comes from the marker corners.
   - The median of the 60 frames is used. Nothing moves during this step.
2. **Transform.** The marker pose is converted from the camera frame to the robot base:
   - Franka: `config/cam2_to_franka.yml`
   - HEAL: `config/cam2_to_heal.yml`
3. **Target.** The script works out the hover point and the gripper orientation (see the next sections).
4. **Check.** The whole move is simulated on the robot's URDF model with the same control law. The check covers reach, minimum height, joint limits and singularities. If anything fails, the script refuses before moving.
5. **Move.** Each step waits for Enter:
   1. the arm moves to the **hover** pose;
   2. it **descends** slowly to the grasp pose. This step is skipped with `--no-descend` or any `--hover-axis` other than `approach`;
   3. it goes **back up** to the hover pose;
   4. optionally, it returns to its **start** pose.

## Where the target is

The marker axes are as drawn on the camera image:

- **red = +X**
- **green = +Y**
- **blue = +Z**, out of the marker face toward the camera

| Option | Effect |
|---|---|
| `--offset-x D` | Moves the target point D metres along marker +X (negative = −X). This is applied first. |
| `--hover-axis y --hover D` | Hover point = target point + D along marker +Y. On a standing board this is "D above the marker". The script never descends in this mode. |
| `--hover-axis approach --hover D` (default) | Hover point = D back along the gripper axis from the grasp point. With a top-down gripper this is D straight up. |
| `--grasp-offset D` | Grasp point = marker centre moved D along the approach axis (+ = stop above, − = go below). |

## Gripper orientation (`--orient`)

| Value | Gripper |
|---|---|
| `topdown` (default) | Points straight down. Only the marker's yaw (its rotation on the table) is used. |
| `marker` | Points into the marker face and follows the marker's tilt. It is refused if the tilt varies by more than 5° between frames. |
| `keep` | Keeps the arm's current orientation. Only the position changes. |

In both scripts, the fingers close across the marker's X direction: along the marker's Y line for a flat marker, and through the board for a standing one. A two-finger gripper looks the same turned 180°, so the script picks whichever of the two turns needs less wrist rotation. `--yaw-offset DEG` turns the gripper further.

## Important options

| Option | Default | Meaning |
|---|---|---|
| `--id` | none | marker ID (required) |
| `--marker-plane` | `auto` | `vertical` = the marker is standing up; `horizontal` = it lies flat. **Give one of these.** A marker seen small or head-on has two orientations that fit almost equally well. `auto` refuses when it can't tell them apart. |
| `--position` | `depth` | `depth` = position from the depth camera. `aruco` = position from the marker size, which needs an exact `--size`. |
| `--size` | `0.060` | black square side in metres. Change it in one place: `MARKER_SIZE` in `utils/aruco.py`. |
| `--frames` | `60` | number of frames averaged |
| `--speed` | `0.03` | peak m/s to the hover pose (maximum 0.08) |
| `--descend-speed` | `0.015` | peak m/s for the descent (maximum 0.03) |
| `--min-z` | `0.05` | refuse targets below this height in metres. This keeps the fingers off the table. |
| `--max-tilt` | `0` | HEAL only. If straight down is not reachable, the gripper may lean by up to this many degrees, in 5° steps. The tip still goes to the exact point. |
| `--approach` | `auto` | HEAL only. `line` = straight Cartesian line. `joint` = joint-space move to an IK solution. `auto` = line if it passes the checks, otherwise joint. |
| `--no-window` | off | do not show the camera image |

## Safety checks (the script refuses and nothing moves)

| Message starts with | What it means and what to do |
|---|---|
| `marker ... seen in only` | The marker is not visible in enough frames. Check the camera view and lighting. |
| `refusing: median uncertain` / `per-frame jitter` | The detection is unstable. Make sure the marker is not partly hidden or blurred. |
| `refusing: the marker orientation is ambiguous` | Add `--marker-plane vertical` or `--marker-plane horizontal`. |
| `target ... from the shoulder >` | The target is out of the arm's reach. Move the marker closer to that arm. |
| `target z ... <` | The target is too low. Use `--grasp-offset` or `--no-descend`. |
| `path check: FAIL - joint limit` / `singular` | The straight path is not possible. **HEAL:** the script tries a joint-space approach automatically; add `--max-tilt 20` to allow a leaning gripper. **Franka:** start from a different pose, or move the marker. |
| `no IK solution with sigma_min >= 0.04` | HEAL cannot reach that pose healthily. Try `--max-tilt 20`, or move the marker 6-9 cm toward HEAL's base. |
| `already publish(es) to /velocity_controller/commands` | Another program (teleop or IK) is commanding HEAL. Close it first. |

## Things to know

- **Standing board.** With the default `topdown` orientation the gripper hovers above the marker centre. A descent would hit the board or its stand, so use `--hover-axis y` or `--no-descend` for a standing marker.
- **HEAL's reach.** HEAL's elbow (joint3) is limited to ±57° in the URDF. With the gripper pointing straight down, HEAL reaches only about 0.6 m out. Targets near that edge need `--max-tilt` or a closer marker.
- **Joint-space moves (HEAL).** In a joint-space move the gripper does not travel in a straight line. Watch the path and keep the e-stop in reach.
- **Check the result by eye.** After a move, check the gripper against the marker. A constant offset of several centimetres in one direction points to the camera-to-robot calibration (`config/cam2_to_*.yml`), not to the motion.
- **Viewer.** `camera/aruco_to_robot.py` only prints marker poses for both arms; it does not move anything. It uses the marker size, not depth, for position, and it does not have the `--marker-plane` fix, so do not trust its orientations for a standing board.
