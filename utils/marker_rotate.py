"""Rotate one arm's tool about an axis of an ArUco marker, tip held in place.

Shared by franka/franka_rotate_marker.py and heal/heal_rotate_marker.py. The rotation itself (profile, checks,
safety stops, log) is the one of franka/franka_rotate.py and heal/heal_rotate.py, passed in as `rot`.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time
from datetime import datetime
from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

from utils import heal_common as H
from utils.aruco import (
    DEPTH_TOPIC, MARKER_SIZE, MAX_AXIS_UNCERTAINTY_DEG, check_ambiguity, detect_marker, load_cam_to_robot,
    marker_axis, plane_chooser)
from utils.dls_velocity_commander import DLSVelocityCommander, quaternion_log_error
from utils.paths import ROOT

IMAGE_TOPIC = "/camera/camera/color/image_raw"
INFO_TOPIC = "/camera/camera/color/camera_info"


def find_axis(args, calib):
    """The chosen marker axis as a unit vector in the robot base."""
    R_cr = load_cam_to_robot(calib)[:3, :3]
    print(f"\n  looking for marker {args.id} ...")
    _, _, _, _, _, Rs, amb = detect_marker(
        args.id, MARKER_SIZE, args.frames, IMAGE_TOPIC, INFO_TOPIC, "DICT_4X4_50", show=not args.no_window,
        choose=plane_chooser(R_cr, args.marker_plane), depth_topic=DEPTH_TOPIC)
    check_ambiguity(SimpleNamespace(orient="marker", hover_axis="z", marker_plane=args.marker_plane), amb)
    n, unc, _ = marker_axis(R_cr, Rs, args.axis)
    if unc > MAX_AXIS_UNCERTAINTY_DEG:
        sys.exit(f"refusing: the marker's {args.axis} axis is uncertain by {unc:.1f} deg")
    return n / np.linalg.norm(n), unc


def parse(rot, doc, tips):
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("axis", choices=["x", "-x", "y", "-y", "z", "-z"], metavar="axis",
                    help="axis of the marker: +x -x +y -y +z -z")
    ap.add_argument("angle", type=float, help="angle in degrees (> 0)")
    ap.add_argument("--id", type=int, default=10, help="marker id (default 10)")
    ap.add_argument("--marker-plane", choices=["vertical", "horizontal"], default="vertical",
                    help="how the marker stands (default vertical, as on the paper stand)")
    ap.add_argument("--frames", type=int, default=60, help="camera frames used (default 60)")
    ap.add_argument("--no-window", action="store_true", help="do not show the camera image")
    ap.add_argument("--tip", choices=tips, default=tips[0], help=f"point held in place (default {tips[0]})")
    ap.add_argument("--speed", type=float, default=rot.DEFAULT_SPEED, help=f"peak rad/s (default {rot.DEFAULT_SPEED})")
    ap.add_argument("--tol", type=float, default=0.5, help="final orientation tolerance in deg (default 0.5)")
    ap.add_argument("--check-only", action="store_true", help="find the axis and check the rotation; nothing moves")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    ap.add_argument("--no-log", action="store_true", help="do not write the CSV log")
    # argparse takes "-z" for an option, so the axis is read first
    argv, axis = [], None
    for a in sys.argv[1:]:
        if axis is None and a.lower() in ("+x", "-x", "+y", "-y", "+z", "-z", "x", "y", "z"):
            axis = a.lower().lstrip("+")
        else:
            argv.append(a)
    if axis is not None:
        argv = ["x"] + argv                 # placeholder for the axis, replaced below
    args = ap.parse_args(argv)
    args.axis = axis or args.axis
    if not 0.0 < args.angle <= rot.MAX_ANGLE_DEG:
        sys.exit(f"angle must be in (0, {rot.MAX_ANGLE_DEG:.0f}] deg - use the axis sign for direction")
    if not 0.0 < args.speed <= rot.MAX_SPEED:
        sys.exit(f"speed must be in (0, {rot.MAX_SPEED}] rad/s")
    return args


def refuse_if_commanded(R):
    node = rclpy.create_node("marker_rotate_check")
    end = time.monotonic() + 1.5
    while time.monotonic() < end:                           # let discovery finish
        rclpy.spin_once(node, timeout_sec=0.1)
    others = sorted({p.node_name for p in node.get_publishers_info_by_topic(R["cmd"])})
    node.destroy_node()
    if others:
        sys.exit(f"refusing: {others} already send(s) velocities to {R['name']} - close it first")


def run(R, rot, calib, doc, name, tips):
    """R: settings from utils/robots.py; rot: the module franka_rotate or heal_rotate; tips: frames that can be held."""
    args = parse(rot, doc, tips)
    angle = math.radians(args.angle)
    ds = rot.RotateDS(angle, args.speed, math.radians(args.tol))

    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        refuse_if_commanded(R)
        n, unc = find_axis(args, calib)
    except BaseException as e:
        rclpy.try_shutdown()
        if isinstance(e, KeyboardInterrupt):
            sys.exit("\ninterrupted - nothing moved")
        raise

    kw = dict(enable_output_slew=True, output_rel_step_limit=H.SLEW_STEP, softstart_sec=H.SOFTSTART_SEC,
              ee_pose_topic=None) if R["name"] == "HEAL" else {}
    node = DLSVelocityCommander(
        robot_id=name, base_link=R["base"], tip_link=args.tip, joint_names=R["joints"],
        target_pos=[0.0, 0.0, 0.0], target_quat=[0.0, 0.0, 0.0, 1.0],       # unused: custom_ds drives
        joint_state_topic=R["js"], velocity_command_topic=R["cmd"], robot_description_topic=R["desc"],
        custom_ds=ds, max_cartesian_vel=0.03, max_angular_vel=args.speed * 1.5 + 0.02, dt=0.01,
        damping=rot.LAMBDA_MAX, **kw)
    ds.node = node
    ds.joint_check = lambda: rot.joint_limit_problem(node)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    ok = False
    try:
        t_wait = time.monotonic()
        while ds.latest_pose is None:
            if time.monotonic() - t_wait > 15.0:
                sys.exit(f"no pose after 15 s - is the {R['name']} launch running?")
            time.sleep(0.05)
        time.sleep(0.2)

        p0, q0 = ds.latest_pose["position"].copy(), ds.latest_pose["orientation_xyzw"].copy()
        q_now = node._get_q_chain()
        sig0 = rot.sigma_min_of(rot.jacobian_np(node, q_now))
        sign = args.axis if args.axis.startswith("-") else "+" + args.axis
        print(f"  marker {sign} axis in {R['base']}: {np.round(n, 3)}  (good to ~{unc:.1f} deg)")
        print(f"  position {np.round(p0, 4)}  ({args.tip} in {R['base']}) - held fixed")
        print(f"  rotate   {args.angle:.1f} deg about the marker's {sign}, {ds.T:.1f} s, peak {args.speed:.2f} rad/s")
        print(f"  quat now {np.round(q0, 4)}")
        print(f"  quat end {np.round(rot.rot_about(n, angle, q0), 4)}")
        problem = rot.joint_limit_problem(node)
        if problem:
            sys.exit(f"refusing to start: {problem}")
        if sig0 < rot.SING_STOP:
            sys.exit(f"refusing to start: sigma_min {sig0:.3f} (singular configuration)")
        safe, reason, min_sig = rot.simulate_rotation(node, q_now, p0, q0, n, angle)
        if reason is not None:
            sys.exit(f"  rotation check: only {math.degrees(safe):.1f} of {args.angle:.1f} deg is safe - {reason}\n"
                     f"refusing. Use a smaller angle or the other direction.")
        print(f"  rotation check: ok (min sigma_min {min_sig:.3f})\n")
        if args.check_only:
            print("check only: nothing moved")
            ok = True
            return
        if not args.yes and input("Press Enter to rotate, anything else to cancel: ").strip():
            print("cancelled")
            ok = True
            return

        ds.start(p0, q0, n)
        while ds.phase in ("move", "settle"):
            time.sleep(0.02)
        p, q = ds.latest_pose["position"], ds.latest_pose["orientation_xyzw"]
        turned = math.degrees(np.dot(quaternion_log_error(q, q0), n))
        moved = np.linalg.norm(p - p0) * 1000
        ok = ds.phase == "done"
        if ok:
            print(f"done: rotated {turned:.2f} deg, tip moved {moved:.2f} mm (max {ds.max_pos_err * 1000:.2f} mm)")
        else:
            print(f"ABORTED: {ds.abort_reason} (rotated {turned:.2f} deg, tip moved {moved:.2f} mm)")
    except (KeyboardInterrupt, EOFError):
        print("\ninterrupted - stopping")
    finally:
        ds.phase = "done" if ds.phase == "done" else "abort"
        node.publish_zero_velocity()
        time.sleep(0.6)
        executor.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=2.0)
        zero = Float64MultiArray()
        zero.data = [0.0] * len(R["joints"])
        node.pub.publish(zero)
        time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()
        if ds.log_rows and not args.no_log:
            path = os.path.join(ROOT, "logs", f"{name}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
            ds.write_log(path)
            print(f"log: {path}")
    if not ok:
        sys.exit(1)
