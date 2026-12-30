"""Move one arm's tool in a straight line along an axis of an ArUco marker, orientation held.

Shared by franka/franka_axis_move_marker.py and heal/heal_axis_move_marker.py. The marker axis is found as in
marker_rotate.py; the motion and its checks are the ones of arm_motion.py, also used by tasks/tearing_task.py.
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from utils.arm_motion import Arm, check_target, read_joint_states
from utils.kinematics import Kin
from utils.marker_rotate import find_axis, refuse_if_commanded
from utils.paths import ROOT

MAX_DIST = 0.30          # m    refuse longer moves
MAX_SPEED = 0.10         # m/s
ANG_SPEED = 0.10         # rad/s, only used to hold the orientation
MAX_START_SHIFT = 0.003  # m    refuse if the arm moved between the check and the start


def parse(doc):
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("axis", choices=["x", "-x", "y", "-y", "z", "-z"], metavar="axis",
                    type=lambda s: s.lower().replace("neg_", "-").lstrip("+"), help="axis of the marker: +x -x +y -y +z -z")
    ap.add_argument("dist", type=float, help=f"distance in metres (0.05 = 5 cm, at most {MAX_DIST})")
    ap.add_argument("--speed", type=float, default=0.02, help="peak speed m/s (default 0.02)")
    ap.add_argument("--id", type=int, default=10, help="marker id (default 10)")
    ap.add_argument("--marker-plane", choices=["vertical", "horizontal"], default="vertical",
                    help="how the marker stands (default vertical, as on the paper stand)")
    ap.add_argument("--frames", type=int, default=60, help="camera frames used (default 60)")
    ap.add_argument("--no-window", action="store_true", help="do not show the camera image")
    ap.add_argument("--check-only", action="store_true", help="find the axis and check the move; nothing moves")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    ap.add_argument("--no-log", action="store_true", help="do not write the CSV log")
    # argparse takes "-x" for an option
    args = ap.parse_args(["neg_" + a[1] if a.lower() in ("-x", "-y", "-z") else a for a in sys.argv[1:]])
    if not 0.0 < args.dist <= MAX_DIST:
        sys.exit(f"distance must be in (0, {MAX_DIST}] m - use the axis sign for direction")
    if not 0.0 < args.speed <= MAX_SPEED:
        sys.exit(f"speed must be in (0, {MAX_SPEED}] m/s")
    return args


def write_log(name, joints, rows):
    path = os.path.join(ROOT, "logs", f"{name}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t", "phase", "x", "y", "z", "qx", "qy", "qz", "qw", *joints])
        wr.writerows(rows)
    print(f"log: {path}")


def run(R, urdf, calib, doc, name):
    """R: settings from utils/robots.py; urdf: model for the check; calib: cam2 to this robot."""
    args = parse(doc)
    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    arm, rows, ok = None, [], False
    try:
        refuse_if_commanded(R)
        u, unc = find_axis(args, calib)
        kin = Kin(urdf, R["base"], R["tip"])
        q = kin.q_from(read_joint_states({"arm": R["js"]})["arm"])
        p0, quat = kin.fk(q)
        p1 = p0 + args.dist * u
        sign = args.axis if args.axis.startswith("-") else "+" + args.axis
        print(f"  marker {sign} axis in {R['base']}: {np.round(u, 3)}  (good to ~{unc:.1f} deg)")
        print(f"  move {args.dist * 100:.1f} cm along it, peak {args.speed * 100:.1f} cm/s, orientation held")
        why = check_target(R, kin, q, p1, quat, R["tip"])
        if why:
            sys.exit(f"refusing: {why}\nUse a shorter distance or the other direction.")
        if args.check_only:
            print("check only: nothing moved")
            ok = True
            return
        if not args.yes and input("Press Enter to move, anything else to cancel: ").strip():
            print("cancelled")
            ok = True
            return

        arm = Arm(R, R["tip"], args.speed, ANG_SPEED)
        shift = float(np.linalg.norm(arm.pose()[0] - p0))
        if shift > MAX_START_SHIFT:
            sys.exit(f"refusing: the arm moved {shift * 1000:.1f} mm since the check - start again")
        arm.ds.start(p1, quat)
        print(f"  moving, {arm.ds.T:.1f} s ... (Ctrl+C stops)")
        while arm.ds.phase in ("move", "settle"):
            p, o = arm.pose()
            rows.append([round(time.monotonic() - arm.ds.t0, 3), arm.ds.phase, *p, *o, *arm.node._get_q_chain()])
            time.sleep(0.02)
        p = arm.pose()[0]
        along = float(np.dot(p - p0, u))
        aside = float(np.linalg.norm(p - p0 - along * u))
        ok = arm.ds.phase == "done"
        print(f"{'done' if ok else 'ABORTED: ' + arm.ds.reason}: moved {along * 100:.2f} cm along the marker's {sign}, "
              f"{aside * 1000:.1f} mm sideways (max tracking error {arm.ds.max_err * 1000:.1f} mm)")
    except (KeyboardInterrupt, EOFError):
        print("\ninterrupted - stopping" if arm else "\ninterrupted - nothing moved")
    except RuntimeError as e:
        print(f"refusing: {e}")
    finally:
        if arm:
            arm.close()
        rclpy.try_shutdown()
        if rows and not args.no_log:
            write_log(name, R["joints"], rows)
    if not ok:
        sys.exit(1)
