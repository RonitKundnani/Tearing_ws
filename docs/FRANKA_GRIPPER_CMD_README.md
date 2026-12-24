# gripper/franka_gripper_cmd.py

Opens, closes or calibrates the Franka hand.

**The fingers move at once, without an Enter prompt.**

## Before you run
The Franka launch with its gripper (`/NS_1/franka_gripper/...`).

## Commands
```bash
python3 gripper/franka_gripper_cmd.py open                 # fully open (8 cm)
python3 gripper/franka_gripper_cmd.py open --width 0.05    # open to 5 cm
python3 gripper/franka_gripper_cmd.py close                # close on whatever is there
python3 gripper/franka_gripper_cmd.py close --force 30     # gentler
python3 gripper/franka_gripper_cmd.py home                 # calibrate the fingers; keep the hand empty
```

## Options
| Option | Default | Meaning |
|---|---|---|
| `--width` | open: 0.08 | open: target width, m. close: expected object width |
| `--epsilon` | 0.005 | close with `--width`: accepted width error, m |
| `--max-width` | 0.08 | close without `--width`: counts as done if the fingers stop below this, m |
| `--force` | 40 | grasp force, N (maximum 70) |
| `--speed` | 0.05 | finger speed, m/s (maximum 0.1) |
| `--set-load KG` | unchanged | close: also set the payload mass |
| `--reset-load` | off | open: also set the payload to 0 kg |
| `--ns` | `/NS_1` | Franka namespace |

## Things to know
- `close` without `--width` also succeeds when the fingers shut on nothing. Check by eye that something is held.
- Uses `utils/gripper_commands/franka_gripper.py`.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
