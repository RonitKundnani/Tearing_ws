# force/record_force_angle.py

Records the **force, displacement and turning angle** of Franka's hand together and plots all of them over the same time.
It only listens: **no robot moves**, so it runs in a second terminal while another script moves the arms.

It is [record_force.py](RECORD_FORCE_README.md) plus the angle.

## Before you run
Start the Franka launch. HEAL and the camera are not needed for the recording itself.

## Commands
```bash
python3 force/record_force_angle.py --name twist_and_pull             # record until Ctrl+C
python3 force/record_force_angle.py --name twist_and_pull --time 150  # stop by itself after 150 s
```

| Option | Meaning | Default |
|---|---|---|
| `--time` | stop after this many seconds | until Ctrl+C |
| `--name` | text added to the file names | none |
| `--zero-time` | seconds used to zero the force | 2 |

**Ctrl+C** stops and saves. It does not stop a robot: a script that moves an arm must be stopped in its own terminal.

## Recording a twist and pull
1. **Terminal 1:** `python3 tasks/tearing_task.py --until twist`. Go on until it asks about the twist, with the page lifted.
   Add `--no-grippers` for the run without a page.
2. **Terminal 2:** `python3 force/record_force_angle.py --name twist_and_pull`. Wait for `RECORDING`.
3. **Terminal 1:** confirm the twist and let it finish.
4. **Terminal 1:** `python3 force/franka_force_pull.py -z 5 --after-break continue` for the pull.
5. **Terminal 2:** Ctrl+C when the pull has ended.

Start the recording **before** the twist: displacement and angle count from the moment `RECORDING` appears, and the force is
zeroed just before it. Keep the arm still and the hand untouched until then.

## What you get
In `logs/` (not uploaded to GitHub):
- `force_angle_<time>_<name>.png`: four graphs over the same time: total force, force by axis, displacement, angle
- `force_angle_<time>_<name>.csv`: every sample, about 1000 per second

It also prints the maximum force and the fastest force drop, each with the angle and displacement at that moment. A fast drop can
be the paper tearing, the paper slipping, **or the robot itself**: compare with a run without a page.

| Column | Meaning |
|---|---|
| `time_s` | seconds from the start, from the robot's clock |
| `fx_N`, `fy_N`, `fz_N`, `total_N` | force, zeroed |
| `tx_Nm`, `ty_Nm`, `tz_Nm` | torque, zeroed |
| `x_m`, `y_m`, `z_m` | hand position |
| `travel_mm` | displacement: straight distance from where the recording started |
| `angle_deg` | angle between the hand now and at the start of the recording, measured |

Directions are those of Franka's base (`fr3_link0`).

## Things to know
- The angle has no sign and no axis: a twist of -90 deg shows as 90, and any other turn of the hand counts too.
- Only Franka is recorded, not HEAL.
- The force is Franka's own estimate from its joint torques. While twisting without a page it already shows up to 4 N, see
  [results](../results/README.md).
- If the robot sends no hand pose, the script stops before recording.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
