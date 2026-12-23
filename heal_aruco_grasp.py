#!/usr/bin/env python3
"""
heal_aruco_grasp.py - find an ArUco marker with cam2 and move the HEAL gripper (rq_tool_tip) to it.
HEAL version of franka_aruco_grasp.py (same steps, same options).

    python3 heal_aruco_grasp.py --id 10                       # hover 5 cm above, then descend
    python3 heal_aruco_grasp.py --id 10 --no-descend
    python3 heal_aruco_grasp.py --id 10 --grasp-offset 0.03   # stop 3 cm above the marker centre

Sequence (each motion waits for Enter; Ctrl+C stops the arm):
  1. detect: median marker pose over --frames camera frames (nothing moves)
     camera -> HEAL base_link with config/cam2_to_heal.yml
  2. grasp pose:
       --orient topdown (default): gripper Z straight down, only the marker's yaw is used
       --orient marker           : gripper Z into the marker face (follows marker tilt)
       --orient keep             : keep HEAL's current orientation (position only)
     The Robotiq fingers close along the marker's Y axis - the same line as in
     franka_aruco_grasp.py, so both arms grip the marker the same way.
     (Robotiq fingers lie along rq_tool_tip X, Franka fingers along fr3_hand_tcp Y.)
     The 180-deg variant closer to the current orientation is used. --yaw-offset DEG turns further.
  3. checks on the URDF model for both moves (reach, min z, joint limits, wrist singularity)
  4. Enter -> HEAL to HOVER. --approach auto (default): straight Cartesian line if its path check
     passes; otherwise a joint-space move (like prmth_heal_init.py) to an IK solution that is healthy
     (sigma_min >= 0.04) at hover and grasp and closest to the current joints. Use this when HEAL
     starts stretched out / near a singularity, or the gripper must turn a lot.
  5. Enter -> slow descent to GRASP (always a straight line)
  6. Enter -> back up to HOVER, then optionally back to where it started

The gripper fingers are NOT commanded. HEAL settings (adaptive damping, singularity stop, slew limit,
soft start, joint limits) come from heal_axis_move.py; utils/dls_velocity_commander.py is unchanged.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import franka_then_heal_point as M  # noqa: E402  Kin, simulate, Arm, read_joint_states, HEAL
from franka_aruco_grasp import (  # noqa: E402
    MAX_FRAME_JITTER, MAX_MEDIAN_ERR, MAX_SPREAD_DEG, closer_variant, detect_marker, hover_along_marker_axis,
    load_cam_to_robot, rot_z)
from utils.dls_velocity_commander import normalize_quaternion  # noqa: E402

CALIB = os.path.join(HERE, "config", "cam2_to_heal.yml")
INIT_DIR = os.path.join(os.path.dirname(HERE), "addverb_ws", "src", "iitgn_robotics_lab_wd")
MIN_SIGMA_JOINT = 0.04      # joint-space approach: hover and grasp must be at least this far from singular
IK_SEEDS = 150


# ------------------------------------------------------------------ joint-space approach
def solve_ik(kin, q_seed, p, q, iters=300):
    """DLS IK on the URDF model -> (q, converged)."""
    from utils.dls_velocity_commander import quaternion_log_error
    qq = np.array(q_seed, dtype=float)
    for _ in range(iters):
        pc, qc = kin.fk(qq)
        e = np.concatenate([p - pc, quaternion_log_error(q, qc)])
        if np.linalg.norm(e[:3]) < 1e-4 and np.linalg.norm(e[3:]) < 1e-3:
            return qq, True
        J = kin.jac(qq)
        dq = J.T @ np.linalg.solve(J @ J.T + 0.05 ** 2 * np.eye(6), e)
        m = float(np.max(np.abs(dq)))
        qq = qq + (dq * 0.2 / m if m > 0.2 else dq)
    return qq, False


def joint_path_problem(kin_list, q0, q1, min_z):
    """Straight line in joint space: every checked frame must stay above min_z."""
    for k in range(51):
        q = q0 + (q1 - q0) * k / 50
        for name, kk in kin_list:
            z = kk.fk(q[:kk.n])[0][2]
            if z < min_z:
                return f"{name} goes down to z = {z:.3f} m at {k * 2}% of the joint move"
    return None


def plan_joint_approach(kin, R_cfg, q0, p_hover, p_grasp, q_g, descend, min_z):
    """IK for the hover pose, healthy at hover and grasp, closest to q0. -> (q_hover, info) or (None, why)."""
    sig = lambda q: float(np.linalg.svd(kin.jac(q), compute_uv=False).min())
    rng = np.random.default_rng(1)
    L = R_cfg["limits"]
    seeds = [q0] + [np.array([rng.uniform(*L[n]) for n in kin.names]) for _ in range(IK_SEEDS)]
    best = None
    for sd in seeds:
        q, ok = solve_ik(kin, sd, p_hover, q_g)
        if not ok or M.limit_problem(kin.names, q, L) or sig(q) < MIN_SIGMA_JOINT:
            continue
        if descend:
            ok2, _, s2, q2 = M.simulate(kin, R_cfg, q, *kin.fk(q), p_grasp, q_g)
            if not ok2 or s2 < MIN_SIGMA_JOINT:
                continue
        cost = float(np.max(np.abs(q - q0)))
        if best is None or cost < best[1]:
            best = (q, cost)
    if best is None:
        return None, f"no IK solution with sigma_min >= {MIN_SIGMA_JOINT} at hover{' and grasp' if descend else ''}"
    return best[0], f"largest joint move {math.degrees(best[1]):.0f} deg, sigma_min at hover {sig(best[0]):.3f}"


def joint_move(q_target, names):
    """Velocity-limited joint-space move with prmth_heal_init.py's tested mover. -> True if reached."""
    if INIT_DIR not in sys.path:
        sys.path.insert(0, INIT_DIR)
    import prmth_heal_init as HI
    from std_msgs.msg import Float64MultiArray
    node = HI.HealInit()
    try:
        node.spin_for(0.5)
        others = node.get_publishers_info_by_topic(HI.CMD_TOPIC)
        if others:
            print(f"  {sorted({p.node_name for p in others})} already publish(es) to {HI.CMD_TOPIC} - not moving")
            return False
        node.pub = node.create_publisher(Float64MultiArray, HI.CMD_TOPIC, 10)
        while node.js is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        target = np.array([dict(zip(names, q_target))[j] for j in HI.JOINT_ORDER])
        print(f"  HEAL: joint-space move, largest joint {math.degrees(np.max(np.abs(target - node.q_now()))):.0f} deg "
              f"at <= {HI.MAX_JOINT_VEL} rad/s ... (Ctrl+C stops)")
        try:
            ok = HI.move(node, target)
        except KeyboardInterrupt:
            ok = False
            print("\n  Ctrl+C")
        node.zero()
        print(f"\n  HEAL: {'reached' if ok else 'STOPPED'}")
        return ok
    finally:
        node.zero()
        time.sleep(0.05)
        node.destroy_node()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--id", type=int, required=True, help="ArUco marker ID")
    ap.add_argument("--size", type=float, default=0.040, help="black square side, m (default 0.040)")
    ap.add_argument("--dict", default="DICT_4X4_50")
    ap.add_argument("--frames", type=int, default=60, help="frames to average (default 60)")
    ap.add_argument("--calib", default=CALIB, help="cam -> HEAL yml (default config/cam2_to_heal.yml)")
    ap.add_argument("--orient", choices=["topdown", "marker", "keep"], default="topdown")
    ap.add_argument("--yaw-offset", type=float, default=0.0, help="extra gripper turn about its Z, deg")
    ap.add_argument("--hover", type=float, default=0.05, help="hover distance above the grasp point, m")
    ap.add_argument("--hover-axis", choices=["approach", "x", "-x", "y", "-y", "z", "-z"], default="approach",
                    help="direction of --hover: approach (default) = back along the gripper axis; x/y/z = along "
                         "that MARKER axis (y = the green arrow), e.g. --hover-axis y --hover 0.04 = 4 cm along "
                         "marker +Y. Marker-axis hovers do not descend.")
    ap.add_argument("--grasp-offset", type=float, default=0.0,
                    help="grasp point along the approach axis from the marker centre, m "
                         "(+ = stop above the marker, - = go below it)")
    ap.add_argument("--no-descend", action="store_true", help="only go to the hover pose")
    ap.add_argument("--approach", choices=["auto", "line", "joint"], default="auto",
                    help="how to reach the hover pose: line = straight Cartesian line, joint = joint-space "
                         "move to an IK solution, auto (default) = line if its path check passes, else joint")
    ap.add_argument("--min-z", type=float, default=M.HEAL["min_z"],
                    help=f"refuse tool-tip targets lower than this, m (default {M.HEAL['min_z']})")
    ap.add_argument("--speed", type=float, default=0.03, help="peak m/s to the hover pose (default 0.03)")
    ap.add_argument("--descend-speed", type=float, default=0.015, help="peak m/s for the descent")
    ap.add_argument("--ang-speed", type=float, default=0.15, help="peak rad/s (default 0.15)")
    ap.add_argument("--image-topic", default="/camera/camera/color/image_raw")
    ap.add_argument("--info-topic", default="/camera/camera/color/camera_info")
    ap.add_argument("--no-window", action="store_true", help="do not show the camera image")
    args = ap.parse_args()
    if not 0 < args.speed <= 0.08 or not 0 < args.descend_speed <= 0.03:
        sys.exit("--speed must be in (0, 0.08], --descend-speed in (0, 0.03] m/s")

    R_cfg = dict(M.HEAL, min_z=args.min_z)
    tip = M.HEAL["tip"]                                    # rq_tool_tip
    kin = M.Kin(M.HEAL_URDF, M.HEAL["base"], tip)
    T_cr = load_cam_to_robot(args.calib)

    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C reaches the movers, they send zero
    try:
        # ---- 1. detect
        print(f"looking for marker {args.id} ({args.size * 1000:.0f} mm) on {args.image_topic} ...")
        p_cam, q_cam, std, spread, n, Rs_cam = detect_marker(args.id, args.size, args.frames, args.image_topic,
                                                       args.info_topic, args.dict, show=not args.no_window)
        R_m = T_cr[:3, :3] @ M.quat_to_rot(q_cam)
        p_m = T_cr[:3, :3] @ p_cam + T_cr[:3, 3]
        med_err = 1.25 * float(np.linalg.norm(std)) / math.sqrt(n)   # uncertainty of the median
        print(f"  seen in {n} frames, {np.linalg.norm(p_cam):.2f} m from the camera, orientation spread {spread:.1f} deg")
        print(f"  per-frame jitter (camera x, y, depth): {np.round(std * 1000, 1)} mm"
              f"  -> median of {n} frames good to ~{med_err * 1000:.1f} mm")
        print(f"  marker in HEAL base_link: {np.round(p_m, 4)}  normal {np.round(R_m[:, 2], 3)}")
        if R_m[2, 2] < 0.5 and args.orient != "keep":
            print("  !! the marker normal is far from vertical: the marker is standing up (facing sideways).\n"
                  "     topdown puts the gripper ABOVE its centre - a descent would hit whatever holds it.")
        if med_err > MAX_MEDIAN_ERR:
            sys.exit(f"refusing: median uncertain by {med_err * 1000:.1f} mm > {MAX_MEDIAN_ERR * 1000:.0f} mm "
                     f"(use more --frames, a bigger marker or a higher camera resolution)")
        if std.max() > MAX_FRAME_JITTER:
            sys.exit(f"refusing: per-frame jitter {std.max() * 1000:.0f} mm > {MAX_FRAME_JITTER * 1000:.0f} mm "
                     f"- detection is unstable (marker partly hidden / blurred?)")

        # ---- 2. grasp orientation
        js = M.read_joint_states({"h": M.HEAL["js"]})
        q0 = kin.q_from(js["h"])
        p_now, q_now = kin.fk(q0)
        if args.orient == "keep":
            R_g = M.quat_to_rot(q_now)
        else:
            if args.orient == "marker":
                if spread > MAX_SPREAD_DEG:
                    sys.exit(f"refusing --orient marker: orientation spread {spread:.1f} deg > "
                             f"{MAX_SPREAD_DEG} (use --orient topdown or keep)")
                R_g = R_m @ np.diag([1.0, -1.0, -1.0])     # gripper Z into the marker face, X = marker X
            else:                                           # topdown: only the marker yaw
                x = R_m[:, 0].copy()
                x[2] = 0.0
                if np.linalg.norm(x) < 0.3:
                    sys.exit("refusing --orient topdown: marker X is almost vertical, yaw undefined")
                x /= np.linalg.norm(x)
                z = np.array([0.0, 0.0, -1.0])
                R_g = np.column_stack([x, np.cross(z, x), z])
            # Robotiq fingers lie along tool X: turn 90 deg so they close along the marker's Y
            R_g = R_g @ rot_z(math.pi / 2)
        if args.yaw_offset:
            R_g = R_g @ rot_z(math.radians(args.yaw_offset))
        if args.orient != "keep":
            q_g, turn, R_g = closer_variant(R_g, q_now)
        else:
            q_g, turn = normalize_quaternion(q_now), 0.0
        approach = R_g[:, 2]                                 # gripper +Z
        p_grasp = p_m - approach * args.grasp_offset
        p_hover = p_grasp - approach * args.hover
        if args.hover_axis != "approach":
            p_hover = hover_along_marker_axis(args, T_cr[:3, :3], Rs_cam, p_m, "HEAL base_link")
            p_grasp = p_hover
            args.no_descend = True

        print(f"\nHEAL tool tip ({tip}) now: {np.round(p_now, 4)}")
        print(f"  HOVER  X Y Z QX QY QZ QW : {' '.join(f'{v:.4f}' for v in (*p_hover, *q_g))}")
        if not args.no_descend:
            print(f"  GRASP  X Y Z QX QY QZ QW : {' '.join(f'{v:.4f}' for v in (*p_grasp, *q_g))}")
        print(f"  orientation '{args.orient}': gripper turns {math.degrees(turn):.1f} deg, "
              f"approach axis {np.round(approach, 3)}")

        # ---- 3. checks
        print("\nchecks (URDF model, nothing moves):")
        descend = not args.no_descend
        for p, lbl in ((p_hover, "hover"), (p_grasp, "grasp")):
            if p[2] < args.min_z:
                sys.exit(f"\nrefusing: {lbl} z {p[2]:.3f} < {args.min_z} m  (use --grasp-offset / --no-descend)")
        line_why = None
        if args.approach in ("auto", "line"):
            line_why = M.check_target(R_cfg, kin, q0, p_hover, q_g, "straight line -> hover")
            if not line_why and descend:
                ok, line_why, _, q_h = M.simulate(kin, R_cfg, q0, p_now, q_now, p_hover, q_g)
                if ok:
                    line_why = M.check_target(R_cfg, kin, q_h, p_grasp, q_g, "hover -> grasp")
        use_joint = args.approach == "joint" or (args.approach == "auto" and line_why)
        if args.approach == "line" and line_why:
            sys.exit(f"\nrefusing: {line_why}  (try --approach joint)")
        q_hover = None
        if use_joint:
            if line_why:
                print(f"  straight line not possible ({line_why}) -> planning a joint-space approach")
            q_hover, info = plan_joint_approach(kin, R_cfg, q0, p_hover, p_grasp, q_g, descend, args.min_z)
            if q_hover is None:
                sys.exit(f"\nrefusing: {info}")
            print(f"  joint-space approach: {info}")
            print(f"    now   [deg]: {np.round(np.degrees(q0), 1)}")
            print(f"    hover [deg]: {np.round(np.degrees(q_hover), 1)}")
            frames = [("tool tip", kin), ("wrist (end-effector)", M.Kin(M.HEAL_URDF, M.HEAL["base"], "end-effector"))]
            why = joint_path_problem(frames, q0, q_hover, args.min_z)
            if why:
                sys.exit(f"\nrefusing the joint move: {why}")
            print(f"    joint path keeps the tool and wrist above z = {args.min_z} m: ok")
            if descend:
                print(f"  HEAL hover -> grasp: straight 5 cm line from the IK solution: ok")
            print("  !! in a joint-space move the tool does NOT go in a straight line: "
                  "watch that nothing is in the way")

        if input("\nPress Enter to move HEAL to the HOVER pose, anything else to cancel: ").strip():
            return

        # ---- 4. to hover
        if q_hover is not None and not joint_move(q_hover, kin.names):
            return
        arm = M.Arm(R_cfg, tip, args.speed, args.ang_speed)
        try:
            if q_hover is None:
                p_start, q_start = arm.pose()
                if not arm.move(p_hover, q_g, "to hover"):
                    return
            # ---- 5. descend and back up
            if descend:
                if input("\nPress Enter to DESCEND to the grasp pose, anything else to stay: ").strip():
                    return
                arm.ds.speed = args.descend_speed
                if not arm.move(p_grasp, q_g, "descend"):
                    return
                p_end, _ = arm.pose()
                print(f"  tool tip {np.round(p_end, 4)}  vs marker {np.round(p_m, 4)}  "
                      f"(miss {np.linalg.norm(p_end - p_grasp) * 1000:.1f} mm from the commanded point)")
                print("  -> check by eye: is the tool tip centred on the marker? (close the gripper yourself)")
                if input("\nPress Enter to go back UP to hover, anything else to stay: ").strip():
                    return
                if not arm.move(p_hover, q_g, "up to hover"):
                    return
            arm.ds.speed = args.speed
            back = input("\nPress Enter to return to the START pose, anything else to stay: ").strip() == ""
            if back and q_hover is None:
                arm.move(p_start, q_start, "back to start")
        finally:
            arm.close()
        # ---- 6. back to start (joint space, the way it came)
        if back and q_hover is not None:
            joint_move(q0, kin.names)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
