# force/franka_force_pull.py

The Franka pulls with a chosen **force** along an axis of the ArUco marker, instead of moving a chosen distance.
It is separate from `tasks/tearing_task.py`: the task does not use it.

## How it works
It runs on top of the joint velocity controller that is already active, 100 times a second. No other controller has to be loaded.

| Phase | Speed along the pull direction |
|---|---|
| 1 slack | 3 mm/s (or `--speed`, if slower) until the paper is tight (2 N, or half of `FORCE` if that is less) |
| 2 pull | `gain x (wanted force - measured force)`. The wanted force rises at `--rate` up to `FORCE`. The script feels how stiff the paper is and lowers the gain by itself when it is stiff |
| 3 finish, only with `--after-break continue` | `--speed x (1 - measured force / FORCE)` until `--travel` |

Too little force: the arm moves on. Force reached: it stands still. Too much: it gives way. The other directions and the
orientation are held in place. When the paper tears, the arm cannot go faster than `--speed`.

The running velocity controller ignores joints that are told to start slower than 0.001 rad/s. The script knows this and starts
slow joints with one short larger command, so that small force errors still move the arm.

## Before you run
- The Franka launch, and the camera with aligned depth. cam2 must see the marker.
- No other program may command the Franka. Close `tearing_task.py` first.
- The path for the full `--travel` must be free: the script does not know the stand, the page or HEAL.

## Commands
```bash
python3 force/franka_force_pull.py -z 5 --check-only             # nothing moves
python3 force/franka_force_pull.py -z 5 --travel 0.02            # pull with up to 5 N, at most 2 cm
python3 force/franka_force_pull.py -z 15                         # rise to 15 N, stop when the paper lets go
python3 force/franka_force_pull.py -z 15 --after-break continue  # then keep pulling until --travel
```
The force is in **newtons** and always positive; the sign goes on the axis. After the twist of the task, the Franka pulls
back along the marker's `-z`.

## First tests, in this order
1. **Sign and size of the reading.** Run `python3 force/record_force.py --name hand_pull` and pull the hand firmly. The force must
   change by several newtons.
2. **Air, no paper:** `python3 force/franka_force_pull.py -z 5 --travel 0.02`. It must end with `TRAVEL`. `highest pull` is then the error
   of the reading while the arm moves (0.5 to 1 N on the real arm). Use forces well above it.
3. **Page held by both grippers, small force:** `-z 3 --travel 0.02`. It should end with `HELD`. `TRAVEL` means that nothing
   was pulling back: no page, or a page that is too slack.
4. **Paper, rising force:** `-z 15 --travel 0.05`. `LET GO` prints the force at which the paper tore or slipped.

## With the page
```bash
python3 tasks/tearing_task.py --until twist      # stops with the page held by both grippers
python3 force/franka_force_pull.py -z 15         # HEAL stands still and holds, the Franka tears
python3 tasks/reset_arms.py                      # both open, both go home
```

## Options
| Option | Default | Meaning |
|---|---|---|
| `--travel` | 0.10 | stop after this distance, m (at most 0.30) |
| `--speed` | 0.005 | speed limit, m/s (at most 0.03) |
| `--rate` | 1 | how fast the wanted force rises, N/s |
| `--gain` | 0.002 | the most m/s for every newton of error; stiff paper lowers it automatically. Smaller if the force shakes |
| `--hold` | 3 | stop after holding the force this long, s |
| `--after-break` | `stop` | `continue` = keep pulling after the paper lets go |
| `--check-only` | off | find the axis and check the path |
| `--id`, `--marker-plane`, `--frames`, `--no-window`, `--yes` | | as in [franka_axis_move_marker.py](FRANKA_AXIS_MOVE_MARKER_README.md) |

## How it ends
| Message | Meaning |
|---|---|
| `LET GO` | the force dropped to less than half. Torn **or slipped** out of a gripper: check by eye |
| `HELD` | the force was reached and held; the paper did not tear |
| `TRAVEL` | the distance limit was reached |
| `STOPPED: force ...` | more than 6 N above the wanted force. If it happens as the paper goes tight: `--speed 0.001 --gain 0.0001` |
| `STOPPED: ... wrong sign ...` | the force points more than 3 N the wrong way |
| `STOPPED: ... stands still` | the arm did not move for 5 s although it was told to |
| `STOPPED: ... shaking` | very stiff paper: use `--speed 0.001 --gain 0.0001` |
| `STOPPED: ... messages stopped` | no force or joint data for 0.1 s |

It also stops at a joint limit, near a singularity, and if the hand is pulled 1 cm sideways or turned by 6 deg.
Every run saves `logs/force_pull_<time>.csv` and `.png`.

## Limits
- The force is **estimated** by the Franka from its joint torques. It drifts by about 1 N and is less exact while the arm moves.
- It is zeroed at the start. If the paper is already tight then, that tension counts as 0.
- At most 25 N: the Franka's own safety stop is at about 40 N.
- HEAL has no force sensor and cannot be force controlled. It has to stand still and hold.
- Tested with a simulated Franka and simulated paper. On the real arm an earlier version moved without paper only.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves,
  because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
