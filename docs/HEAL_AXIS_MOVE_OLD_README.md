# archive/heal_axis_move_old.py

The first version of `heal_axis_move.py`, kept for reference.

> **Do not use it on the robot.** It crashes at the end of a move, has no path check before moving and no protection near a singularity.

Use `heal/heal_axis_move.py` instead. It takes the same axis and distance:
```bash
python3 heal/heal_axis_move.py +z 0.05
```

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
