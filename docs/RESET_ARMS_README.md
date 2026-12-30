# tasks/reset_arms.py

Puts everything back after a run: opens both grippers, sends **Franka** home, then **HEAL**.

## Before you run
- The Franka and HEAL launches, including both grippers. The camera is not needed.
- `tasks/tearing_task.py` and every other script that moves an arm must be closed. The script names the program if one is still open.
- Take the page, or let it drop: it falls when the grippers open.
- Look at the way home of both arms. The stand, the table and people are **not** known to the script.

## Commands
```bash
python3 tasks/reset_arms.py --dry-run     # only check and plan: nothing moves
python3 tasks/reset_arms.py               # asks for Enter before every step
python3 tasks/reset_arms.py --auto        # asks once, then does everything
```
Use the first two until you have seen the whole way home on the real arms.

| Option | Meaning | Default |
|---|---|---|
| `--dry-run` | steps 1 and 2 only | |
| `--auto` | one Enter for everything | Enter before every step |
| `--lift M` | go up at least this far before going home, m; 0 = off | 0.08 |

## Steps
| Step | What happens |
|---|---|
| 1 check | arms and grippers are up; nobody else commands the arms |
| 2 plan | both ways home are checked; if one fails, nothing moves |
| 3 open | both grippers. Franka's is skipped if it is already open |
| 4 franka | straight up, then all joints together to home |
| 5 heal | the same, when Franka is home |

Going up first takes the fingers off the page. If 8 cm is not enough to stay clear of the stand, the script tries 12, 16 and
20 cm. An arm that is already high (tool above 0.45 m) goes home directly, and an arm that is already home stays there.
If a step fails or you stop it, the steps after it do not run.

## Home positions
| Arm | Joints (rad) | Same as |
|---|---|---|
| Franka | 0, -0.785, 0, -2.356, 0, 1.571, 0.785 | `move_to_start_controller` |
| HEAL | all 0 | `heal_going_home.py` in RC-DS |

Change them in `FRANKA_HOME` and `HEAL_HOME` at the top of the script. `heal/heal_init.py` goes to a **different** saved pose.

## If it refuses
| Message | What to do |
|---|---|
| `not ready: ...` | start what is listed, or close the program that is named |
| `... close to the stand` or `cannot follow the line` | move that arm away from the stand with `franka/axis_move.py` or `heal/heal_axis_move.py`. If the gripper is already clear of the page and the stand, use `--lift 0` |
| `would pass ... from the other arm` | move one arm away first |
| `the Franka gripper did not open` | read the driver's message above it; `python3 gripper/franka_gripper_cmd.py home` recalibrates the fingers (keep the hand empty) |
| `... does not follow - is something holding the arm?` | the arm was blocked and stopped. Free it, then start again |

## Limits
- The tool does **not** go home in a straight line. The two arms are checked against each other along their centre lines
  (15 cm, or the present distance if they are already closer), and the tool must stay 3 cm above its present height near the stand.
  After a tear the tool is already clear of the page. If it is at least 5 cm away and only moves further away, it may go lower,
  but near the page it stays 3 cm above the grasp height. The page position comes from the newest `logs/tearing_<time>.yml`,
  so do not move the stand before the reset.
- HEAL does not report its finger position, so it always gets the open command. Read the driver's answer (`success=True` or
  `False`) and check by eye.
- The fastest joint moves at 0.25 rad/s, the way up at 0.03 m/s.
- Tested with simulated arms and grippers; on the real arms only `--dry-run`.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while an arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
