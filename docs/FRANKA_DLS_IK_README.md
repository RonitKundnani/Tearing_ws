# franka/franka_dls_ik.py

Moves the Franka to a pose of `fr3_hand_tcp` in `fr3_link0`.

> **It moves at once: no Enter prompt, and no check of reach, joint limits or collisions.** Check the numbers before you press Enter in the terminal.

## Before you run
- The Franka launch (joint states, `robot_description` and the joint velocity controller under `/NS_1`).
- No other program may command the same arm: close any teleop or other move script first.

## Commands
```bash
python3 franka/franka_dls_ik.py X Y Z QX QY QZ QW [MAX_RUNTIME_S]
```
Metres, quaternion x y z w. Saved poses:
```bash
# home
python3 franka/franka_dls_ik.py 0.3075333646397907 0.000517652333133968 0.4864385083215182 0.9999766711987857 -0.005849213673706785 -0.0031938637432072908 -0.0014976621731076026
# tearing position
python3 franka/franka_dls_ik.py 0.4022321560564896 -0.24359735621940376 0.6163552049613175 0.500499489020399 0.517798338332828 -0.5157013437695306 0.46415220170153476
# vertical position
python3 franka/franka_dls_ik.py 0.37953874645287095 -0.32527269377762347 0.3477520891645813 0.7155014867156979 0.6982853238968318 -0.019666303692363555 0.008274384388109
```
The script also holds a fourth pose, starting with `-1.139`. It is out of the Franka's reach: do not use it.

## Things to know
- Speed limits: 0.03 m/s and 0.10 rad/s (`MAX_CARTESIAN_VEL`, `MAX_ANGULAR_VEL`).
- Ends when the pose is reached, or after `MAX_RUNTIME_S` (default 30 s), wherever the arm is then.
- For short moves prefer `franka/axis_move.py`: it checks the goal and asks first.
- **Ctrl+C** stops the arm: the script then sends zero velocity. Do not close the terminal or kill the script while the arm moves, because then the zero is never sent. Keep the e-stop in reach.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).
