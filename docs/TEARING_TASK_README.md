# tasks/tearing_task.py

Both arms take the page from the stand and lift it together, stage by stage. The tearing itself is not written yet.

## Before you run
- The Franka and HEAL launches, including both grippers.
- The camera, with aligned depth:
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30
```
- No other program may command the same arm: close any teleop or other move script first. The script checks this and refuses otherwise.

## Commands
```bash
python3 tasks/tearing_task.py --dry-run                        # nothing moves
python3 tasks/tearing_task.py --no-grippers --until approach   # stop above the page
python3 tasks/tearing_task.py --no-grippers --until descend    # check the grasp points by eye
python3 tasks/tearing_task.py --set lift.distance=0.03         # full run, small lift
python3 tasks/tearing_task.py                                  # full run
```

## Stages
Every motion waits for **Enter**; anything else ends the run there.

| Stage | What happens |
|---|---|
| 1 check | arms, camera and grippers are up; nobody else commands the arms |
| 2 detect | marker pose from cam2, once, before an arm can block the view |
| 3 plan | every move of both arms is simulated; the run is refused if one fails |
| 4 open | both grippers open |
| 5 approach | HEAL, then Franka, to a point above the page |
| 6 descend | Franka, then HEAL, straight down to the grasp point |
| 7 grip | Franka closes, then HEAL |
| 8 lift | both arms up at the same time |
| 9 hold | the page is held; `r` opens both grippers |

HEAL goes first in stage 5 because it may need a curved joint-space move, which is safer while the Franka is away.
In stage 8, if one arm stops, or the arms move more than `lift.max_mismatch` relative to each other, both stop.

## Options
| Option | Meaning |
|---|---|
| `--dry-run` | stages 1-3 only |
| `--until STAGE` | stop after `check`, `detect`, `plan`, `open`, `approach`, `descend`, `grip`, `lift` or `hold` |
| `--no-grippers` | leave the fingers alone |
| `--set SECTION.NAME=VALUE` | change one setting for this run; can be repeated |
| `--config FILE` | another settings file (default `config/tearing.yml`) |
| `--no-window` | do not show the camera image |

## Settings (`config/tearing.yml`)
| Setting | Value | Meaning |
|---|---|---|
| `franka.id`, `heal.id` | 10, 10 | marker used by each arm (confirmed) |
| `franka.offset_x`, `heal.offset_x` | 0.06, -0.06 | sideways from the marker centre, m (**not confirmed**) |
| `franka.up`, `heal.up` | 0.125 | up from the marker centre, m (**not confirmed**) |
| `franka.turn`, `heal.turn` | -90, 90 | gripper angle about the marker's +Z (out of the page), degrees. 0 = pointing down; -90 = pointing left, 90 = pointing right, as seen by cam2 |
| `marker.plane`, `marker.frames` | vertical, 60 | how the marker stands; camera frames used |
| `approach.clearance` | 0.08 | height above the grasp point where the arms stop first, m (**not confirmed**) |
| `approach.speed`, `approach.ang_speed`, `approach.descend_speed` | 0.03, 0.15, 0.015 | peak m/s, rad/s, m/s |
| `grip.franka_force`, `grip.heal_force` | 40, 100 | N for Franka, driver units for HEAL |
| `lift.distance`, `lift.speed` | 0.10, 0.01 | m (**not confirmed**), peak m/s |
| `lift.max_mismatch` | 0.015 | allowed relative motion during the lift, m |
| `safety.min_tip_distance` | 0.10 | refuse if the gripper tips would come closer, m (first guess) |

Grasp point = marker centre + `offset_x` along the marker's X (red) + `up` along its Y (green).

## After a run
- To open both grippers and send both arms home: `python3 tasks/reset_arms.py` ([guide](RESET_ARMS_README.md)).
- Otherwise the arms stay where they are. Raise them with `franka/axis_move.py +z 0.08` and `heal/heal_axis_move.py +z 0.08`.
- If the run stops after stage 7 began, the grippers stay closed. Open them with the scripts in `gripper/`.
- Settings, grasp poses, errors and the result are saved in `logs/tearing_<time>.yml`.

## If it refuses
| Message | What to do |
|---|---|
| `not ready: ...` | start what is listed, or close the program that is named |
| `marker ... is not steady` | improve the light, or uncover the marker |
| `HEAL: no IK solution ...` | move the stand closer to HEAL, or start HEAL from another pose |
| `target ... from the shoulder` | out of reach: move the stand closer to that arm |
| `gripper tips would come closer` | increase the offsets |
| `Franka: singular ...` with `franka.turn: -90` | the stand is out of reach for this angle: move it about 10 cm to the left as seen by cam2 |
| `the arms would cross` | the signs of `offset_x` are swapped |

## Limits
- Only the gripper tips are checked against each other. Elbows, the stand and the table are **not** checked.
- The script cannot feel whether the page is held. Check by eye before the lift.
- Tested with simulated arms, camera and grippers only.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
