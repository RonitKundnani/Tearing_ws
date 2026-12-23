#!/usr/bin/env python3
"""
franka_aruco_grasp.py - find an ArUco marker with cam2 and move the Franka gripper (fr3_hand_tcp) to it.

    python3 franka_aruco_grasp.py --id 10                       # hover 5 cm above, then descend
    python3 franka_aruco_grasp.py --id 10 --hover 0.08 --no-descend
    python3 franka_aruco_grasp.py --id 10 --grasp-offset -0.01  # finish 1 cm below the marker centre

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
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import franka_then_heal_point as M  # noqa: E402  Kin, simulate, Arm, read_joint_states, FRANKA
from utils.dls_velocity_commander import normalize_quaternion, quaternion_log_error  # noqa: E402

CALIB = os.path.join(HERE, "config", "cam2_to_franka.yml")
MAX_SPREAD_DEG = 5.0        # refuse marker-based orientation if it jumps more than this
MAX_MEDIAN_ERR = 0.004      # m  refuse if the median position is less certain than this
MAX_FRAME_JITTER = 0.030    # m  refuse if single frames jump more than this (unstable detection)


# ------------------------------------------------------------------ math
def load_cam_to_robot(path):
    with open(path) as f:
        d = yaml.safe_load(f)["T_cam_to_robot"]
    w, x, y, z = d["quaternion"]                                   # file order w x y z
    T = np.eye(4)
    T[:3, :3] = M.quat_to_rot(normalize_quaternion(np.array([x, y, z, w], float)))
    T[:3, 3] = d["position"]
    return T


def mean_quat(qs):
    ref = qs[0]
    q = np.mean([q if np.dot(q, ref) >= 0 else -q for q in qs], axis=0)
    return q / np.linalg.norm(q)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def closer_variant(R, q_now):
    """R or R turned 180 deg about its Z, whichever is closer to q_now (parallel-gripper symmetry)."""
    best = None
    for Rv in (R, R @ rot_z(math.pi)):
        q = M.rot_to_quat(Rv)
        a = float(np.linalg.norm(quaternion_log_error(q, q_now)))
        if best is None or a < best[1]:
            best = (q, a, Rv)
    return best


AXES = {"x": (0, 1.0), "-x": (0, -1.0), "y": (1, 1.0), "-y": (1, -1.0), "z": (2, 1.0), "-z": (2, -1.0)}
MAX_AXIS_UNCERTAINTY_DEG = 5.0   # refuse a marker-axis hover if the median axis is less certain than this


def _median_axis(vs):
    a = np.median(vs, axis=0)
    return a / np.linalg.norm(a)


def marker_axis(R_cr, Rs_cam, name):
    """One marker axis in the robot base, robust to the frames whose pose flips (a marker facing the
    camera head-on has two near-equal tilt solutions): componentwise median of the per-frame axes.
    -> (unit vector, uncertainty deg = angle between the medians of the even and odd frames,
        share of frames within 10 deg of the median)."""
    i, sgn = AXES[name]
    vs = np.array([sgn * (R_cr @ R[:, i]) for R in Rs_cam])
    a = _median_axis(vs)
    unc = math.degrees(math.acos(max(-1.0, min(1.0, float(_median_axis(vs[0::2]) @ _median_axis(vs[1::2]))))))
    near = float(np.mean(vs @ a > math.cos(math.radians(10))))
    return a, unc, near


def hover_along_marker_axis(args, R_cr, Rs_cam, p_m, frame):
    """--hover-axis x/y/z: hover point = marker centre + hover along that marker axis. -> p_hover."""
    a, unc, near = marker_axis(R_cr, Rs_cam, args.hover_axis)
    up = math.degrees(math.acos(max(-1.0, min(1.0, float(a[2])))))
    print(f"  marker {args.hover_axis} axis in {frame}: {np.round(a, 3)} ({up:.0f} deg from straight up), "
          f"uncertain by ~{unc:.1f} deg (= {args.hover * math.sin(math.radians(unc)) * 1000:.1f} mm at the hover "
          f"point); {near * 100:.0f}% of frames within 10 deg")
    if unc > MAX_AXIS_UNCERTAINTY_DEG:
        sys.exit(f"refusing: the marker {args.hover_axis} axis is uncertain by {unc:.1f} deg "
                 f"(> {MAX_AXIS_UNCERTAINTY_DEG:.0f}) - use more --frames or tilt the marker slightly "
                 f"away from facing the camera head-on")
    return p_m + a * args.hover


# ------------------------------------------------------------------ detection
def detect_marker(marker_id, size, frames, image_topic, info_topic, dict_name, timeout=15.0, show=True):
    """Median pose of one marker in the camera optical frame -> (p, q_xyzw, per-axis std_m, spread_deg, n,
    per-frame rotation matrices)."""
    node = rclpy.create_node("aruco_grasp_detector")
    bridge = CvBridge()
    st = {"K": None, "D": None, "imgs": 0, "p": [], "q": [], "R": []}
    h = size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name)), params)

    def info_cb(m):
        st["K"] = np.array(m.k, float).reshape(3, 3)
        st["D"] = np.array(m.d, float)

    def img_cb(m):
        if st["K"] is None:
            return
        frame = bridge.imgmsg_to_cv2(m, desired_encoding="bgr8")
        st["imgs"] += 1
        corners, ids, _ = det.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        if ids is not None:
            for i, c in zip(ids.flatten(), corners):
                if int(i) != marker_id:
                    continue
                ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2).astype(np.float32), st["K"], st["D"],
                                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok:
                    R, _ = cv2.Rodrigues(rvec)
                    q = M.rot_to_quat(R)
                    st["p"].append(tvec.flatten())
                    st["q"].append(q if q[3] >= 0 else -q)
                    st["R"].append(R)
                    if show:
                        cv2.drawFrameAxes(frame, st["K"], st["D"], rvec, tvec, size)
        if show:
            cv2.putText(frame, f"ID {marker_id}: {len(st['p'])}/{frames}", (20, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.imshow("aruco grasp", frame)
            cv2.waitKey(1)

    node.create_subscription(CameraInfo, info_topic, info_cb, qos_profile_sensor_data)
    node.create_subscription(Image, image_topic, img_cb, qos_profile_sensor_data)
    t0 = time.monotonic()
    while len(st["p"]) < frames and time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    if show:
        cv2.destroyAllWindows()
        cv2.waitKey(1)
    if st["K"] is None:
        sys.exit(f"no camera_info on {info_topic}")
    if st["imgs"] == 0:
        sys.exit(f"no images on {image_topic}")
    if len(st["p"]) < max(5, frames // 3):
        sys.exit(f"marker {marker_id} seen in only {len(st['p'])} of {st['imgs']} images - not moving")
    ps = np.array(st["p"])
    p = np.median(ps, axis=0)
    q = mean_quat(st["q"])
    spread = max(math.degrees(2 * math.acos(min(1.0, abs(float(np.dot(qq, q)))))) for qq in st["q"])
    return p, q, ps.std(axis=0), spread, len(ps), np.array(st["R"])


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--id", type=int, required=True, help="ArUco marker ID")
    ap.add_argument("--size", type=float, default=0.040, help="black square side, m (default 0.040)")
    ap.add_argument("--dict", default="DICT_4X4_50")
    ap.add_argument("--frames", type=int, default=60, help="frames to average (default 60)")
    ap.add_argument("--calib", default=CALIB, help="cam -> Franka yml (default config/cam2_to_franka.yml)")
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
    ap.add_argument("--min-z", type=float, default=M.FRANKA["min_z"],
                    help=f"refuse fingertip targets lower than this, m (default {M.FRANKA['min_z']})")
    ap.add_argument("--speed", type=float, default=0.03, help="peak m/s to the hover pose (default 0.03)")
    ap.add_argument("--descend-speed", type=float, default=0.015, help="peak m/s for the descent")
    ap.add_argument("--ang-speed", type=float, default=0.15, help="peak rad/s (default 0.15)")
    ap.add_argument("--image-topic", default="/camera/camera/color/image_raw")
    ap.add_argument("--info-topic", default="/camera/camera/color/camera_info")
    ap.add_argument("--no-window", action="store_true", help="do not show the camera image")
    args = ap.parse_args()
    if not 0 < args.speed <= 0.08 or not 0 < args.descend_speed <= 0.03:
        sys.exit("--speed must be in (0, 0.08], --descend-speed in (0, 0.03] m/s")

    R_cfg = dict(M.FRANKA, min_z=args.min_z)
    tip = M.FRANKA["tip"]                                  # fr3_hand_tcp
    kin = M.Kin(M.FRANKA_URDF, M.FRANKA["base"], tip)
    T_cr = load_cam_to_robot(args.calib)

    rclpy.init()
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
        print(f"  marker in Franka base: {np.round(p_m, 4)}  normal {np.round(R_m[:, 2], 3)}")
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
        js = M.read_joint_states({"f": M.FRANKA["js"]})
        q0 = kin.q_from(js["f"])
        p_now, q_now = kin.fk(q0)
        if args.orient == "keep":
            R_g = M.quat_to_rot(q_now)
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
        why = M.check_target(R_cfg, kin, q0, p_hover, q_g, "-> hover")
        if why:
            sys.exit(f"\nrefusing: {why}")
        if not args.no_descend:
            ok, why2, _, q_h = M.simulate(kin, R_cfg, q0, p_now, q_now, p_hover, q_g)
            if not ok:
                sys.exit(f"\nrefusing: {why2}")
            why2 = M.check_target(R_cfg, kin, q_h, p_grasp, q_g, "hover -> grasp")
            if why2:
                sys.exit(f"\nrefusing the descent: {why2}  (use --no-descend or --grasp-offset)")

        if input("\nPress Enter to move the FRANKA to the HOVER pose, anything else to cancel: ").strip():
            return

        # ---- 4-6. move
        arm = M.Arm(R_cfg, tip, args.speed, args.ang_speed)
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
