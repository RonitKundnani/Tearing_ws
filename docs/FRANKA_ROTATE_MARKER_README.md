# franka/franka_rotate_marker.py

Rotates the Franka tool about an axis of the **ArUco marker**, while the tip (`fr3_hand_tcp`) stays in place.
`franka_rotate.py` does the same about an axis of the robot or of the tool.

## Before you run
- The Franka launch, and the camera with aligned depth:
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30
```
- cam2 must see the marker: an arm in front of it blocks the view.
- No other program may command the same arm. The script refuses and names the other program.

## Commands
```bash
python3 franka/franka_rotate_marker.py -z 20 --check-only   # find the marker and check, nothing moves
python3 franka/franka_rotate_marker.py -z 20                # -20 deg about the marker's Z
python3 franka/franka_rotate_marker.py +x 10                # about the marker's X
```
The angle is in **degrees** and always positive; the sign of the axis gives the direction (right-hand rule).

| Marker axis | Points | Turning about `+` looks like (seen by cam2) |
|---|---|---|
| X, red | to the right of the marker | the top of the tool comes towards the camera |
| Y, green | up | the front of the tool goes to the right |
| Z, blue | out of the page, towards the camera | counter-clockwise |

## Options
| Option | Default | Meaning |
|---|---|---|
| `--id` | 10 | marker id |
| `--check-only` | off | find the axis and check the rotation; nothing moves |
| `--marker-plane` | `vertical` | `horizontal` if the marker lies flat |
| `--tip` | `fr3_hand_tcp` | point held in place; `fr3_link8` = the flange |
| `--speed` | 0.10 | peak rad/s (maximum 0.30) |
| `--tol` | 0.5 | final orientation tolerance, deg |
| `--frames` | 60 | camera frames used |
| `--no-window` | off | do not show the camera image |
| `--yes` | off | no Enter prompt |
| `--no-log` | off | no CSV log (default `logs/franka_rotate_marker_<time>.csv`) |

## Things to know
- Only the **direction** of the axis comes from the marker. The axis passes through the tip, so the tool does not circle around the marker.
- The marker is read once, before the move. If the stand moves, start the script again.
- From head-on, the marker's left/right angle is hard to see. Compare the printed axis with the real page, above all after moving the stand.

## Safety
- The rotation itself is the one of `franka_rotate.py`: at most 90 deg, simulated first, refused near a joint limit or singularity, stopped if the tip drifts.
- The stand, the page and the other arm are **not** checked.
- Tested with simulated arms and a picture of the real camera; on the real arm only `--check-only`.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
