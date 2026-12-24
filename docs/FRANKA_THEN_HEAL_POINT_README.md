# transform_check/franka_then_heal_point.py

Tests the Franka-to-HEAL transform: the Franka goes to a point and back, then HEAL goes to the same point.
If the transform is right, the HEAL tip ends where the Franka fingertip was.

## Before you run
- Both robot launches.
- No other program may command the same arm: close any teleop or other move script first.
- HEAL's tip must be at least 15 cm from the point at the start.

## Commands
```bash
python3 transform_check/franka_then_heal_point.py 0.3443 -0.4287 0.3223 0.6951 0.7184 0.0232 0.0139
python3 transform_check/franka_then_heal_point.py X Y Z QX QY QZ QW --heal-hover 0.03    # HEAL stops 3 cm above
```
The pose is that of `fr3_link8` (the flange) in `fr3_link0`, unless you give `--franka-tip`.

## Steps (each waits for Enter)
1. Both paths are simulated. Nothing moves if one fails.
2. Franka goes to the pose. **Mark where its fingertip is.**
3. Franka goes back to its start.
4. HEAL goes to the same point.
5. The result is printed. HEAL can then go back to its start.

## Options
| Option | Default | Meaning |
|---|---|---|
| `--franka-tip` | `fr3_link8` | frame the pose refers to; `fr3_hand_tcp` = fingertip |
| `--heal-hover` | 0 | HEAL stops this far above the point, m |
| `--match-orientation` | off | HEAL also takes the Franka gripper's orientation |
| `--tf` | `config/franka_to_heal.yml` | transform to test |
| `--speed` | 0.03 | peak m/s of both arms (maximum 0.08) |
| `--ang-speed` | 0.15 | peak rad/s |

## Reading the result
The printed error only says how well HEAL reached the **calculated** point. The real test is the distance you measure between your mark and the HEAL tip: that is the error of the transform.

**Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
