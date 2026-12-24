#!/usr/bin/env python3
"""
franka_then_heal_point.py - send the Franka to a pose, then send HEAL to the SAME physical point
through the Franka -> HEAL transform. If the transform is right, the HEAL tool tip ends up exactly
where the Franka fingertip was.

    python3 transform_check/franka_then_heal_point.py X Y Z QX QY QZ QW            # pose of --franka-tip in fr3_link0
    python3 transform_check/franka_then_heal_point.py 0.3443 -0.4287 0.3223  0.6951 0.7184 0.0232 0.0139
    options: --tf config/franka_to_heal.yml   --heal-hover 0.03   --speed 0.02
             --franka-tip fr3_hand_tcp (default fr3_link8, what /NS_1/end_effector_pose publishes)

Sequence (each step waits for Enter, Ctrl+C stops the robot that is moving):
  0. checks BEFORE anything moves: reach, joint limits and singularities of BOTH paths are simulated
     on the robots' URDF models (same control law), and the plan is printed
  1. FRANKA: straight line (min-jerk) from where it is to the given pose
     -> P = Franka fingertip (fr3_hand_tcp) in fr3_link0, measured from its encoders
  2. FRANKA goes back to where it started (same line), so the arms are never at P together;
     HEAL does not start unless the Franka fingertip is > 15 cm from P
  3. HEAL: straight line to P_heal = T_franka_to_heal @ P (+ --heal-hover up), keeping its current
     tool orientation (only the position is tested). With --match-orientation HEAL also takes the
     Franka gripper's orientation: same approach direction (+Z of both tool frames) and same finger
     line (Franka fingers move along its Y, Robotiq fingers lie along its X).
  4. compare: where HEAL ended up vs P. Look at the real arm: the HEAL tip should be where the Franka
     fingertip was (put a small object/mark under the Franka fingertip in step 1 to see it).
  5. optional: HEAL goes back to its start

Uses utils/dls_velocity_commander.py unchanged. HEAL settings (adaptive damping, singularity stop,
slew limit, joint limits) come from utils/heal_common.py.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from utils.arm_motion import Arm, check_target, read_joint_states  # noqa: E402
from utils.dls_velocity_commander import (  # noqa: E402
    normalize_quaternion, quaternion_log_error, quaternion_multiply)
from utils.kinematics import Kin, heal_quat_matching, load_tf, quat_to_rot  # noqa: E402
from utils.paths import FRANKA_TO_HEAL as DEFAULT_TF, FRANKA_URDF, HEAL_URDF  # noqa: E402
from utils.robots import FRANKA, HEAL  # noqa: E402

CLEARANCE = 0.15            # m  Franka fingertip must be this far from P before HEAL moves


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pose", nargs=7, type=float, metavar="V", help="X Y Z QX QY QZ QW of --franka-tip in fr3_link0")
    ap.add_argument("--franka-tip", default="fr3_link8", help="frame the given pose refers to (default fr3_link8)")
    ap.add_argument("--tf", default=DEFAULT_TF, help="yml with T_franka_to_heal, quaternion (w, x, y, z)")
    ap.add_argument("--heal-hover", type=float, default=0.0, help="send HEAL this far ABOVE the point (m)")
    ap.add_argument("--match-orientation", action="store_true",
                    help="HEAL also takes the Franka gripper's orientation (same approach direction and "
                         "finger line); default: HEAL keeps its own orientation, only position is tested")
    ap.add_argument("--speed", type=float, default=0.03, help="peak m/s for both arms (default 0.03)")
    ap.add_argument("--ang-speed", type=float, default=0.15, help="peak rad/s (default 0.15)")
    args = ap.parse_args()
    if not 0 < args.speed <= 0.08:
        sys.exit("--speed must be in (0, 0.08] m/s")

    T_fh = load_tf(args.tf)
    goal_p = np.array(args.pose[:3])
    goal_q = normalize_quaternion(np.array(args.pose[3:]))

    fk_f = Kin(FRANKA_URDF, FRANKA["base"], args.franka_tip)      # the commanded frame
    fk_f_tcp = Kin(FRANKA_URDF, FRANKA["base"], FRANKA["tip"])    # the physical fingertip
    tip_off = Kin(FRANKA_URDF, args.franka_tip, FRANKA["tip"])    # fixed: commanded frame -> fingertip
    off_p, off_q = tip_off.fk([]) if tip_off.n == 0 else (None, None)
    if off_p is None:
        sys.exit(f"--franka-tip {args.franka_tip} must be rigidly attached to {FRANKA['tip']}")
    fk_h = Kin(HEAL_URDF, HEAL["base"], HEAL["tip"])

    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        js = read_joint_states({"f": FRANKA["js"], "h": HEAL["js"]})
        qf0, qh0 = fk_f.q_from(js["f"]), fk_h.q_from(js["h"])
        pf_start, qf_start = fk_f.fk(qf0)
        ph_start, qh_start = fk_h.fk(qh0)

        # predicted point P (Franka fingertip at the goal) and the HEAL target
        P_pred = goal_p + quat_to_rot(goal_q) @ off_p
        P_heal = (T_fh @ np.append(P_pred, 1))[:3] + np.array([0, 0, args.heal_hover])

        print(f"\ntransform: {args.tf}")
        print(f"  Franka base in HEAL frame: {np.round(T_fh[:3, 3], 4)}")
        print(f"\nP (Franka fingertip at the goal), predicted: {np.round(P_pred, 4)} in fr3_link0"
              f"  ->  {np.round(P_heal, 4)} in HEAL base_link" + (f" (+{args.heal_hover * 100:.0f} cm hover)"
                                                                  if args.heal_hover else ""))
        print("\nchecks (on the URDF models, nothing moves):")
        rot = math.degrees(np.linalg.norm(quaternion_log_error(goal_q, qf_start)))
        print(f"  Franka orientation change: {rot:.1f} deg")
        qh_goal, label = qh_start, "go (keeps its orientation)"
        if args.match_orientation:
            q_tcp_pred = normalize_quaternion(quaternion_multiply(goal_q, off_q))
            qh_goal, turn = heal_quat_matching(T_fh, q_tcp_pred, qh_start)
            label = f"go (matching the Franka gripper: wrist turns {math.degrees(turn):.1f} deg)"
        for why in (check_target(FRANKA, fk_f, qf0, goal_p, goal_q, "go"),
                    check_target(HEAL, fk_h, qh0, P_heal, qh_goal, label)):
            if why:
                sys.exit(f"\nrefusing: {why}")
        if np.linalg.norm(ph_start - P_pred_in_heal(T_fh, P_pred)) < CLEARANCE:
            sys.exit(f"\nrefusing: the HEAL tip is within {CLEARANCE * 100:.0f} cm of P - move HEAL away first")

        print("\nplan: 1) Franka -> pose   2) Franka back to its start   3) HEAL -> P   4) compare")
        if input("Press Enter to move the FRANKA, anything else to cancel: ").strip():
            return

        # ---- 1. Franka to the pose
        franka = Arm(FRANKA, args.franka_tip, args.speed, args.ang_speed)
        try:
            p_start_live, q_start_live = franka.pose()
            if not franka.move(goal_p, goal_q, "to the pose"):
                return
            time.sleep(0.5)
            js = read_joint_states({"f": FRANKA["js"]})
            P, Q_tcp = fk_f_tcp.fk(fk_f_tcp.q_from(js["f"]))
            P_heal = (T_fh @ np.append(P, 1))[:3] + np.array([0, 0, args.heal_hover])
            print(f"\n  P = Franka fingertip now: {np.round(P, 4)} in fr3_link0 -> HEAL target {np.round(P_heal, 4)}")
            input("  Look at / mark where the Franka fingertip is. Press Enter to send the Franka back: ")
            # ---- 2. Franka back
            if not franka.move(p_start_live, q_start_live, "back to its start"):
                return
        finally:
            franka.close()

        js = read_joint_states({"f": FRANKA["js"], "h": HEAL["js"]})
        pf_tcp, _ = fk_f_tcp.fk(fk_f_tcp.q_from(js["f"]))
        if np.linalg.norm(pf_tcp - P) < CLEARANCE:
            sys.exit(f"Franka fingertip is only {np.linalg.norm(pf_tcp - P) * 100:.1f} cm from P - not moving HEAL")
        qh0 = fk_h.q_from(js["h"])
        _, qh_now = fk_h.fk(qh0)
        qh_goal = qh_now
        if args.match_orientation:
            qh_goal, turn = heal_quat_matching(T_fh, Q_tcp, qh_now)
            print(f"  HEAL target orientation (matches the Franka gripper): {np.round(qh_goal, 4)} xyzw, "
                  f"wrist turn {math.degrees(turn):.1f} deg")
        why = check_target(HEAL, fk_h, qh0, P_heal, qh_goal, "go")
        if why:
            sys.exit(f"refusing HEAL: {why}")
        if input("\nPress Enter to move HEAL to the point, anything else to stop: ").strip():
            return

        # ---- 3. HEAL to the point
        heal = Arm(HEAL, HEAL["tip"], args.speed, args.ang_speed)
        try:
            h_start, hq_start = heal.pose()
            heal.move(P_heal, qh_goal, "to the point")
            time.sleep(0.5)
            ph, qh_end = heal.pose()
            e = ph - (T_fh @ np.append(P, 1))[:3]
            print(f"\n== result ==\n  HEAL tip {np.round(ph, 4)}  vs  P through the transform "
                  f"{np.round((T_fh @ np.append(P, 1))[:3], 4)}  (HEAL frame)")
            print(f"  HEAL is {np.linalg.norm(e[:2]) * 1000:.1f} mm sideways and {e[2] * 1000:+.1f} mm in height from "
                  f"the predicted point ({args.heal_hover * 1000:+.0f} mm hover asked).")
            if args.match_orientation:
                R_err = quat_to_rot(heal_quat_matching(T_fh, Q_tcp, qh_end)[0]).T @ quat_to_rot(qh_end)
                print(f"  orientation vs the Franka gripper (through the transform): "
                      f"{math.degrees(math.acos(max(-1, min(1, (np.trace(R_err) - 1) / 2)))):.1f} deg")
            print("  -> THE REAL TEST: is the HEAL tip physically where the Franka fingertip was?\n"
                  "     The offset you SEE (ruler) is the transform's error at this point.")
            if not input("\nPress Enter to send HEAL back to its start, anything else to leave it: ").strip():
                heal.move(h_start, hq_start, "back to its start")
        finally:
            heal.close()
    finally:
        rclpy.try_shutdown()


def P_pred_in_heal(T_fh, P):
    return (T_fh @ np.append(P, 1))[:3]


if __name__ == "__main__":
    main()
