# force/record_force.py

Records the force on Franka's hand and plots it. It only listens: **no robot moves**, so it can run in a second terminal
while another script moves the arms.

## Before you run
Start the Franka launch. HEAL and the camera are not needed.

## Commands
```bash
python3 force/record_force.py                          # record until Ctrl+C
python3 force/record_force.py --name lift --time 30    # 30 seconds, "lift" in the file names
```

| Option | Meaning | Default |
|---|---|---|
| `--time` | stop after this many seconds | until Ctrl+C |
| `--name` | text added to the file names | none |
| `--zero-time` | seconds used to zero the reading | 2 |

**Ctrl+C** stops and saves. It does not stop a robot: a script that moves an arm must be stopped in its own terminal.

## What happens
1. **Zero:** the average reading over 2 s is taken as zero. Keep the arm still and the hand untouched until `RECORDING` appears.
   The script refuses if the arm moves, the force is not steady, or the reading never changes.
2. **Record:** the force is shown 4 times a second and every sample is kept (about 1000 per second).
3. **Save** in `logs/` (not uploaded to GitHub):
   - `force_<time>_<name>.csv`: every sample
   - `force_<time>_<name>.png`: total force, force by axis, and hand travel over time

It then prints the maximum force, the fastest drop within 50 ms, the force at the end and the hand travel. A sudden drop can
mean that the paper tore **or** slipped out of a gripper: check by eye.

## First check: pull by hand
Do this once, to see that the numbers and directions make sense.
1. Start `python3 force/record_force.py --name hand_check --time 20` with no move script running.
2. After `RECORDING`, pull the hand gently along one base axis, let go, then do the other two.
3. The matching axis should change most, and everything should return to about 0 when you let go. Note whether pulling
   towards + gives a + or a - number; this sign has not been checked yet.

## Recording a lift
1. Terminal 1: run the task up to the prompt before the lift, with the page gripped.
2. Terminal 2: start the recording and wait for `RECORDING`.
3. Terminal 1: press Enter to lift.

Zeroing with the page gripped also hides any pull that is already in the page. To see that pull too, start the recording
before the grippers close.

## CSV columns
| Column | Meaning |
|---|---|
| `time_s` | seconds from the start, from the robot's clock |
| `fx_N`, `fy_N`, `fz_N`, `total_N` | force, zeroed |
| `tx_Nm`, `ty_Nm`, `tz_Nm` | torque, zeroed |
| `x_m`, `y_m`, `z_m` | hand position |
| `travel_mm` | straight distance from where the recording started |

Directions are those of Franka's base (`fr3_link0`).

## Things to know
- Franka has no force sensor at the wrist: it **estimates** the force from its joint torques. At rest the noise is about
  0.03 N. While moving the error is larger, and it has not been measured yet. To see it, record the same move without paper.
- The zero shifts with time and arm position (1 N between two checks), so start a new recording for every tear.
- It gives a warning above 30 N. `joint_velocity_controller` sets Franka's own safety stop at about 40 N. This script does not stop the arm.
- Only Franka is recorded. HEAL's `/ft_data` gives only zeros, because its driver is set to "no force sensor"
  (`ft_type: 0.0`).

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
