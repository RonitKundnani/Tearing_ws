# franka/franka_axis_move_marker.py

Moves the Franka tool (`fr3_hand_tcp`) in a straight line along an axis of the **ArUco marker**. The orientation is held.
`axis_move.py` does the same along an axis of the robot or of the tool.

## Before you run
- The Franka launch, and the camera with aligned depth:
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30
```
- cam2 must see the marker: an arm in front of it blocks the view.
- No other program may command the same arm. The script refuses and names the other program.

## Commands
```bash
python3 franka/franka_axis_move_marker.py +x 0.05 --check-only   # find the marker and check, nothing moves
python3 franka/franka_axis_move_marker.py +x 0.05                # 5 cm along the marker's X
python3 franka/franka_axis_move_marker.py +y 0.02 --speed 0.01    # 2 cm up along the page, slowly
```
The distance is in **metres** and always positive; the sign goes on the axis.

| Marker axis | `+` moves the tool (seen by cam2) |
|---|---|
| X, red | to the right |
| Y, green | up |
| Z, blue | out of the page, towards the camera |

## Options
| Option | Default | Meaning |
|---|---|---|
| `--check-only` | off | find the axis and check the move; nothing moves |
| `--speed` | 0.02 | peak m/s (maximum 0.1) |
| `--id` | 10 | marker id |
| `--marker-plane` | `vertical` | `horizontal` if the marker lies flat |
| `--frames` | 60 | camera frames used |
| `--no-window` | off | do not show the camera image |
| `--yes` | off | no Enter prompt |
| `--no-log` | off | no CSV log (default `logs/franka_axis_move_marker_<time>.csv`) |

## Things to know
- Only the **direction** comes from the marker. The move starts where the tool is now, not at the marker.
- The axes are the marker's, whatever way the tool points. They do not turn with the tool.
- The marker is read once, before the move. If the stand moves, start the script again.
- The final error is up to 2 mm.

## Safety
- Refuses more than 0.30 m, goals below z = 0.05 m and goals more than 0.78 m from the shoulder.
- Simulates the path first and refuses near a joint limit or singularity. It says how far along the path the problem is.
- Stops if the arm falls behind the path or does not reach the goal.
- The stand, the page and the other arm are **not** checked. It does not measure force: if both grippers hold the page, the move pulls on it.
- Tested with simulated arms and a picture of the real camera; not yet on the real arm.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
