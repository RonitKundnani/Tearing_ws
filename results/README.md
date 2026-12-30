# Force needed to tear a page: twist, then pull

Two arms hold a page by its top edge, twist it, and the Franka then pulls its side back. This experiment measures how much
of the force on the Franka's hand comes from the page. Recorded on 30 December 2026, three runs with a page and one without.
The numbers compare the first page run with the run without a page; the [second](#second-run-with-a-page) and
[third](#third-run-with-a-page) page runs also measured the angle.

## Result

![Force with a page, without a page, and the difference](difference.png)

- **The tear probably starts at 70 to 80 deg of the twist.** The force rose to 5.4 N at 70 deg in the second run and to 4.7 N at
  80 deg in the third, and then fell suddenly.
- **Pull: the page needs about 0.7 to 1.2 N** (1.2, 0.7 and 0.8 N in the three runs), nearly constant from 20 to 95 mm.
- **Twist: the page adds about 0.8 N at first, and up to about 2.4 N later on**, about 21 s into the twist, when it is pulled
  tight sideways.
- **The robot's own reading is as large as the page's force.** Without any page it shows 0.9 N during the pull and up to 4 N
  during the twist.
- **Twisting first is what makes the tear easy.** Without the twist, the page was stretched instead and the force passed 16 N
  without a tear.

Only three page runs and one run without a page were made, so treat these values as rough, not as material data.

## What was done

1. Both grippers hold the page 16 cm apart, pointing down, and lift it 10 cm.
2. **Twist:** both hands turn in place about the marker's X axis, Franka -90 deg and HEAL +90 deg, in 29.5 s.
3. **Pull:** HEAL stands still. The Franka moves 10 cm back along the marker's -Z, away from the camera.

The second run repeats this without a page and with the fingers left alone. The difference of the two is the force of the page.
The force is the Franka's own estimate from its joint torques, about 1000 readings per second. HEAL has no force sensor.

## Numbers

**Pull**, average from 20 to 95 mm:

| | Along the pull | Sideways, away from HEAL | Up | Total |
|---|---|---|---|---|
| With page | 1.88 N | -0.14 N | 0.66 N | 2.00 N |
| Without page | 0.66 N | 0.35 N | 0.46 N | 0.88 N |
| **Difference = page** | **1.22 N** | -0.48 N | 0.21 N | 1.33 N |

The total of the difference is not the difference of the totals, because forces have directions.

**Twist**, page only:

| Time since the twist started | Along the pull | Sideways, away from HEAL | Up |
|---|---|---|---|
| 2 to 14 s | 0.8 N | -0.2 N | 0.0 N |
| 14 to 18 s | 1.4 N | -0.3 N | 0.9 N |
| 20 to 26 s | 0.3 N | 2.1 N | 0.1 N |
| 26 to 29.5 s | 0.4 N | 1.7 N | 0.1 N |

## What it means

**The twist starts the tear, the pull continues it.** In the first run the force does not show the moment it starts: its small
sudden drops during the twist also appear without a page, so they come from the robot. The second
and third runs show a clear drop, at 70 and 80 deg.

**The rise at 14 to 18 s of the twist is not a reliable page force.** The page run is smooth there; the run without a page dips, and
subtracting that dip makes the peak in the graph.

**The 4 N peak in the twist is not the page.** The highest total is 3.9 N with a page and 4.0 N without.

**The page may still have been attached after 10 cm.** With the arm standing still after the pull, the page run still showed about 1.1 N
more along the pull than the run without. A page torn right through would give about 0. The reading is not exact enough to be sure.

**Without the twist the page gets stretched.** In an earlier run (`logs/force_pull_20261230_151655.csv`) the Franka pulled back straight
after the lift:

| Hand moved back | Along the pull | Sideways, away from HEAL |
|---|---|---|
| 22 mm | 3.3 N | -0.2 N |
| 33 mm | 5.7 N | 9.2 N |
| 38 mm | 7.6 N | 14.1 N |

The grippers moved apart from 160 to 164 mm, which pulled the page tight between them. The script stopped at 16 N total.

**A steady move suits the pull better than force control.** About 1 N is no larger than the robot's own error, so there is nothing
reliable to control. The `tear` stage of `tasks/tearing_task.py` makes such a move, with both arms.

## Second run with a page

Same steps, recorded with `force/record_force_angle.py`, which also measures how far the hand has turned. These are full readings:
the robot's own force is **not** subtracted.

![Force against displacement and angle](force_angle_20261230_173216_twist_and_pull_2_force_vs_displacement_angle.png)

| Angle in the twist | Total force |
|---|---|
| 0 to 50 deg | about 3 N |
| 50 to 62 deg | falls to 2.3 N |
| 62 to 70 deg | climbs to 5.4 N, pulled tight sideways |
| **70 to 71 deg** | **falls to about 3.6 N within 0.2 s** |
| 71 to 90 deg | about 4 N, 3.5 N at the end |

**The drop at 70 deg is most likely the start of the tear**, 24.1 s into the recording. It is 1.8 N in 0.2 s; the largest drop that
fast was 0.3 N without a page and 0.5 N in the first page run. A page slipping in a gripper would look the same, so this still has to
be confirmed by eye.

**Pull**, average from 20 to 95 mm, same directions as above:

| | Along the pull | Sideways, away from HEAL | Up | Total |
|---|---|---|---|---|
| Second run with page | 1.39 N | -0.16 N | 0.45 N | 1.47 N |
| Minus the run without a page | **0.73 N** | -0.50 N | -0.01 N | 0.89 N |

All values over time:

![Second recording with the page](force_angle_20261230_173216_twist_and_pull_2.png)

## Third run with a page

Same steps and same recorder as the second run. Full readings, the robot's own force is **not** subtracted.

![Force against displacement and angle](force_angle_20261230_174821_twist_and_pull_3_force_vs_displacement_angle.png)

| | Second run | Third run |
|---|---|---|
| Lowest force before the climb | 2.3 N at 61 deg | 2.6 N at 68 deg |
| Highest force | 5.4 N at 70 deg | 4.7 N at 80 deg |
| Total force falls within 0.2 s by | 1.8 N | 0.9 N |
| Sideways force falls | 4.1 to 1.8 N | 3.0 to 1.5 N |
| Time in the recording | 24.1 s | 32.2 s |
| Total force in the pull, 20 to 95 mm | 1.47 N | 1.53 N |
| Along the pull, minus the run without a page | 0.73 N | 0.75 N |

**Both runs show the same pattern:** the page is pulled tight sideways, then the sideways force falls suddenly. In the third run this
comes about 10 deg later and is half as large, but still about twice the largest drop outside that moment in any run.

All values over time:

![Third recording with the page](force_angle_20261230_174821_twist_and_pull_3.png)

## How far to trust it

- **Few runs.** The three page runs differ by up to 0.5 N in the pull and 10 deg in the tear angle. There is only one run without a
  page, and all differences depend on it.
- **Different speeds.** The Franka pulled at 3.1 mm/s with the page and 4.8 mm/s without. The pull is therefore compared at the same
  distance, not the same time. Part of the difference may still come from the speed.
- **Slightly different start.** The hand started the pull about 2 cm further back in the run without a page.
- **The zero matters.** Both recordings are zeroed before the twist. Zeroed just before the pull instead, the page's force is
  0.7 to 0.8 N, because the tension left by the twist is then subtracted too.

## Files

| File | Content |
|---|---|
| `force_20261230_154035_twist_and_pull.csv`, `.png` | recording with the page |
| `force_20261230_155219_no_paper.csv`, `.png` | recording without a page |
| `force_angle_20261230_173216_twist_and_pull_2.csv`, `.png` | second recording with the page, with the angle |
| `force_angle_20261230_173216_twist_and_pull_2_force_vs_displacement_angle.png` | force against displacement and against angle, second run |
| `force_angle_20261230_174821_twist_and_pull_3.csv`, `.png` | third recording with the page, with the angle |
| `force_angle_20261230_174821_twist_and_pull_3_force_vs_displacement_angle.png` | force against displacement and against angle, third run |
| `difference.png` | first graph, from the first page run |
| `difference_twist.csv` | both runs and the difference, every 0.1 s of the twist |
| `difference_pull.csv` | both runs and the difference, every mm of the pull |
| `make_difference.py` | makes the three difference files from the two recordings |

The first two recordings are copies; the originals are in `logs/`. The second and third page runs are only here. Their x, y and z are the axes of the Franka's base. The difference files
use the directions along the pull, sideways and up.

### The two recordings

With the page. Twist from 10.2 to 39.7 s, waiting, pull from 62.2 to 96.2 s:

![Recording with the page](force_20261230_154035_twist_and_pull.png)

Without a page. Twist from 4.6 to 34.0 s, waiting, pull from 68.6 to 92.6 s:

![Recording without a page](force_20261230_155219_no_paper.png)

## Repeat it

From `~/tearing_ws`. Start the recorder when the task asks about the twist, then confirm the twist:
```bash
python3 tasks/tearing_task.py --until twist                            # add --no-grippers for the run without a page
python3 force/record_force.py --name twist_and_pull --time 120         # second terminal, at the twist question
python3 force/franka_force_pull.py -z 5 --after-break continue         # first terminal, after the twist
```
To compare new recordings, copy them here, change `PAGE` and `EMPTY` at the top of `make_difference.py`, and run
`python3 results/make_difference.py`.

---
All scripts: [README](../README.md).
