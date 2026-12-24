#!/usr/bin/env python3
"""
franka_aruco_grasp.py - find an ArUco marker with cam2 and move the Franka gripper (fr3_hand_tcp) to it.

    python3 grasp/franka_aruco_grasp.py --id 10                       # hover 5 cm above, then descend
    python3 grasp/franka_aruco_grasp.py --id 10 --hover 0.08 --no-descend
    python3 grasp/franka_aruco_grasp.py --id 10 --grasp-offset -0.01  # finish 1 cm below the marker centre

Sequence (each motion waits for Enter; Ctrl+C stops the arm):
  1. detect: median marker pose over --frames camera frames (nothing moves)
     camera -> Franka base with config/cam2_to_franka.yml
  2. grasp pose:
       --orient topdown (default): gripper Z straight down, gripper X along the marker's X
                                   projected onto the table (only the marker's yaw is used,
                                   so a noisy marker tilt does not tilt the gripper)
       --orient marker           : gripper Z into the marker face (follows marker tilt)
       --orient keep             : keep the Franka's current orientation (position only)
     A parallel gripper is the same after 180 deg about Z: the variant closer to the current
     orientation is used (smaller joint-7 turn). --yaw-offset DEG turns the fingers further.
  3. checks on the URDF model for both moves (reach, min z, joint limits, singularities)
  4. Enter -> Franka to HOVER (above the marker along the approach axis)
  5. Enter -> straight descent to the GRASP pose at --descend-speed
  6. Enter -> back up to HOVER, then optionally back to where it started

The gripper fingers are NOT commanded by this script. Uses utils/dls_velocity_commander.py unchanged.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from utils.arm_motion import Arm, check_target, read_joint_states  # noqa: E402
from utils.aruco import (  # noqa: E402
    DEPTH_TOPIC, MARKER_SIZE, MAX_FRAME_JITTER, MAX_MEDIAN_ERR, MAX_SPREAD_DEG, check_ambiguity, closer_variant,
    detect_marker, hover_along_marker_axis, load_cam_to_robot, marker_axis, plane_chooser, rot_z)
from utils.dls_velocity_commander import normalize_quaternion  # noqa: E402
from utils.kinematics import Kin, quat_to_rot, simulate  # noqa: E402
from utils.paths import CAM2_TO_FRANKA as CALIB, FRANKA_URDF  # noqa: E402
from utils.robots import FRANKA  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--id", type=int, required=True, help="ArUco marker ID")
    ap.add_argument("--size", type=float, default=MARKER_SIZE, help=f"black square side, m (default {MARKER_SIZE})")
    ap.add_argument("--dict", default="DICT_4X4_50")
    ap.add_argument("--frames", type=int, default=60, help="frames to average (default 60)")
    ap.add_argument("--calib", default=CALIB, help="cam -> Franka yml (default config/cam2_to_franka.yml)")
    ap.add_argument("--orient", choices=["topdown", "marker", "keep"], default="topdown")
    ap.add_argument("--yaw-offset", type=float, default=0.0, help="extra gripper turn about its Z, deg")
    ap.add_argument("--hover", type=float, default=0.05, help="hover distance above the grasp point, m")
    ap.add_argument("--position", choices=["depth", "aruco"], default="depth",
                    help="where the marker POSITION comes from: depth (default) = depth camera at the marker "
                         "centre (independent of the printed size); aruco = from the marker size (needs an exact "
                         "--size)")
    ap.add_argument("--depth-topic", default=DEPTH_TOPIC, help="depth aligned to the colour image")
    ap.add_argument("--marker-plane", choices=["auto", "vertical", "horizontal"], default="auto",
                    help="how the marker lies, to pick the right one of its two possible orientations: "
                         "vertical = standing up, horizontal = flat on the table (default auto: best corner fit, "
                         "refused when ambiguous)")
    ap.add_argument("--offset-x", type=float, default=0.0,
                    help="shift the target this far along the MARKER's +X axis (red arrow), m; negative = -X. "
                         "Applied to the marker centre first, so it combines with --hover/--hover-axis")
    ap.add_argument("--hover-axis", choices=["approach", "x", "-x", "y", "-y", "z", "-z"], default="approach",
                    help="direction of --hover: approach (default) = back along the gripper axis; x/y/z = along "
                         "that MARKER axis (y = the green arrow), e.g. --hover-axis y --hover 0.04 = 4 cm along "
                         "marker +Y. Marker-axis hovers do not descend.")
    ap.add_argument("--grasp-offset", type=float, default=0.0,
                    help="grasp point along the approach axis from the marker centre, m "
                         "(+ = stop above the marker, - = go below it)")
    ap.add_argument("--no-descend", action="store_true", help="only go to the hover pose")
    ap.add_argument("--min-z", type=float, default=FRANKA["min_z"],
                    help=f"refuse fingertip targets lower than this, m (default {FRANKA['min_z']})")
    ap.add_argument("--speed", type=float, default=0.03, help="peak m/s to the hover pose (default 0.03)")
    ap.add_argument("--descend-speed", type=float, default=0.015, help="peak m/s for the descent")
    ap.add_argument("--ang-speed", type=float, default=0.15, help="peak rad/s (default 0.15)")
    ap.add_argument("--image-topic", default="/camera/camera/color/image_raw")
    ap.add_argument("--info-topic", default="/camera/camera/color/camera_info")
    ap.add_argument("--no-window", action="store_true", help="do not show the camera image")
    args = ap.parse_args()
    if not 0 < args.speed <= 0.08 or not 0 < args.descend_speed <= 0.03:
        sys.exit("--speed must be in (0, 0.08], --descend-speed in (0, 0.03] m/s")

    R_cfg = dict(FRANKA, min_z=args.min_z)
    tip = FRANKA["tip"]                                  # fr3_hand_tcp
    kin = Kin(FRANKA_URDF, FRANKA["base"], tip)
    T_cr = load_cam_to_robot(args.calib)

    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        # ---- 1. detect
        print(f"looking for marker {args.id} ({args.size * 1000:.0f} mm) on {args.image_topic} ...")
        p_cam, q_cam, std, spread, n, Rs_cam, amb = detect_marker(args.id, args.size, args.frames, args.image_topic,
                                                       args.info_topic, args.dict, show=not args.no_window,
            choose=plane_chooser(T_cr[:3, :3], args.marker_plane),
            depth_topic=args.depth_topic if args.position == "depth" else None)
        check_ambiguity(args, amb)
        R_m = T_cr[:3, :3] @ quat_to_rot(q_cam)
        p_m = T_cr[:3, :3] @ p_cam + T_cr[:3, 3]
        med_err = 1.25 * float(np.linalg.norm(std)) / math.sqrt(n)   # uncertainty of the median
        print(f"  seen in {n} frames, {np.linalg.norm(p_cam):.2f} m from the camera, orientation spread {spread:.1f} deg")
        print(f"  per-frame jitter (camera x, y, depth): {np.round(std * 1000, 1)} mm"
              f"  -> median of {n} frames good to ~{med_err * 1000:.1f} mm")
        print(f"  marker in Franka base: {np.round(p_m, 4)}  normal {np.round(R_m[:, 2], 3)}")
        if args.offset_x:
            if args.marker_plane == "auto" and amb > 0.3:
                sys.exit("refusing --offset-x: the marker orientation is ambiguous - add --marker-plane vertical/horizontal")
            ax_x, unc_x, _ = marker_axis(T_cr[:3, :3], Rs_cam, "x")
            p_m = p_m + ax_x * args.offset_x
            print(f"  offset {args.offset_x * 100:+.1f} cm along marker X {np.round(ax_x, 3)} (uncertain by ~{unc_x:.1f} deg)"
                  f" -> target point {np.round(p_m, 4)}")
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
        js = read_joint_states({"f": FRANKA["js"]})
        q0 = kin.q_from(js["f"])
        p_now, q_now = kin.fk(q0)
        if args.orient == "keep":
            R_g = quat_to_rot(q_now)
        elif args.orient == "marker":
            if spread > MAX_SPREAD_DEG:
                sys.exit(f"refusing --orient marker: orientation spread {spread:.1f} deg > {MAX_SPREAD_DEG} "
                         f"(use --orient topdown or keep)")
            R_g = R_m @ np.diag([1.0, -1.0, -1.0])         # gripper Z into the marker face
        else:                                               # topdown: only the marker yaw
            x = R_m[:, 0].copy()
            x[2] = 0.0
            if np.linalg.norm(x) < 0.3:
                sys.exit("refusing --orient topdown: marker X is almost vertical, yaw undefined")
            x /= np.linalg.norm(x)
            z = np.array([0.0, 0.0, -1.0])
            R_g = np.column_stack([x, np.cross(z, x), z])
        if args.yaw_offset:
            R_g = R_g @ rot_z(math.radians(args.yaw_offset))
        if args.orient != "keep":
            q_g, turn, R_g = closer_variant(R_g, q_now)
        else:
            q_g, turn = normalize_quaternion(q_now), 0.0
        approach = R_g[:, 2]                                 # gripper +Z
        p_grasp = p_m - approach * args.grasp_offset        # + offset = stop short of the marker
        p_hover = p_grasp - approach * args.hover
        if args.hover_axis != "approach":
            p_hover = hover_along_marker_axis(args, T_cr[:3, :3], Rs_cam, p_m, "Franka base")
            p_grasp = p_hover
            args.no_descend = True

        print(f"\nFranka fingertip ({tip}) now: {np.round(p_now, 4)}")
        print(f"  HOVER  X Y Z QX QY QZ QW : {' '.join(f'{v:.4f}' for v in (*p_hover, *q_g))}")
        if not args.no_descend:
            print(f"  GRASP  X Y Z QX QY QZ QW : {' '.join(f'{v:.4f}' for v in (*p_grasp, *q_g))}")
        print(f"  orientation '{args.orient}': gripper turns {math.degrees(turn):.1f} deg, "
              f"approach axis {np.round(approach, 3)}")

        # ---- 3. checks
        print("\nchecks (URDF model, nothing moves):")
        why = check_target(R_cfg, kin, q0, p_hover, q_g, "-> hover")
        if why:
            sys.exit(f"\nrefusing: {why}")
        if not args.no_descend:
            ok, why2, _, q_h = simulate(kin, R_cfg, q0, p_now, q_now, p_hover, q_g)
            if not ok:
                sys.exit(f"\nrefusing: {why2}")
            why2 = check_target(R_cfg, kin, q_h, p_grasp, q_g, "hover -> grasp")
            if why2:
                sys.exit(f"\nrefusing the descent: {why2}  (use --no-descend or --grasp-offset)")

        if input("\nPress Enter to move the FRANKA to the HOVER pose, anything else to cancel: ").strip():
            return

        # ---- 4-6. move
        arm = Arm(R_cfg, tip, args.speed, args.ang_speed)
        try:
            p_start, q_start = arm.pose()
            if not arm.move(p_hover, q_g, "to hover"):
                return
            if not args.no_descend:
                if input("\nPress Enter to DESCEND to the grasp pose, anything else to stay: ").strip():
                    return
                arm.ds.speed = args.descend_speed
                if not arm.move(p_grasp, q_g, "descend"):
                    return
                p_end, _ = arm.pose()
                print(f"  fingertip {np.round(p_end, 4)}  vs marker {np.round(p_m, 4)}  "
                      f"(miss {np.linalg.norm((p_end - p_grasp)) * 1000:.1f} mm from the commanded point)")
                print("  -> check by eye: is the fingertip centred on the marker? (close the gripper yourself)")
                if input("\nPress Enter to go back UP to hover, anything else to stay: ").strip():
                    return
                if not arm.move(p_hover, q_g, "up to hover"):
                    return
            arm.ds.speed = args.speed
            if not input("\nPress Enter to return to the START pose, anything else to stay: ").strip():
                arm.move(p_start, q_start, "back to start")
        finally:
            arm.close()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
