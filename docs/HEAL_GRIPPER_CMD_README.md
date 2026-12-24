# gripper/heal_gripper_cmd.py

Opens, closes or partly opens the HEAL gripper.

**The fingers move at once, without an Enter prompt.**

## Before you run
The HEAL launch with its gripper controller (service `/gripper_controller/command`). The script says so if it is missing.

## Commands
```bash
python3 gripper/heal_gripper_cmd.py open                   # fully open
python3 gripper/heal_gripper_cmd.py close                  # fully close
python3 gripper/heal_gripper_cmd.py close --force 40       # gentler
python3 gripper/heal_gripper_cmd.py set 0.5                # half open (0 = closed, 1 = open)
```

## Options
| Option | Default | Meaning |
|---|---|---|
| `--force` | 100 | grasp force, in the driver's units |
| `--timeout` | 10 | seconds to wait for the answer |

## Things to know
- `done` only means the command was sent. Read the driver's answer above it: `success=True` or `success=False`.
- Uses `utils/gripper_commands/heal_dynamixel_gripper.py`.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
