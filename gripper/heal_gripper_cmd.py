#!/usr/bin/env python3
"""
heal_gripper_cmd.py - open or close the HEAL gripper.

    python3 gripper/heal_gripper_cmd.py open                   # fully open
    python3 gripper/heal_gripper_cmd.py close                  # fully close
    python3 gripper/heal_gripper_cmd.py close --force 40       # gentler grasp
    python3 gripper/heal_gripper_cmd.py set 0.5                # half open (0 = closed, 1 = open)

Calls the Addverb gripper service:
    /gripper_controller/command   addverb_cobot_msgs/srv/Gripper   {position, grasp_force}
position 1.0 = open, 0.0 = closed. The HEAL robot launch (with its gripper controller) must be running.

Uses utils/gripper_commands/heal_dynamixel_gripper.py (GripperController).
"""
import argparse
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
sys.path.insert(0, ROOT)

from utils.gripper_commands.heal_dynamixel_gripper import GripperController, GripperDefaults  # noqa: E402


def service_available(setup_file, name):
    out = subprocess.run(f"source {setup_file} && timeout 8 ros2 service list", shell=True,
                         executable="/bin/bash", capture_output=True, text=True)
    return name in out.stdout.split()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["open", "close", "set"])
    ap.add_argument("position", type=float, nargs="?", help="for 'set': 0.0 (closed) .. 1.0 (open)")
    ap.add_argument("--force", type=float, default=None,
                    help=f"grasp force (default {GripperDefaults().default_force:.0f}, the driver's units)")
    ap.add_argument("--timeout", type=float, default=10.0, help="seconds to wait for the service reply")
    args = ap.parse_args()

    if args.action == "set":
        if args.position is None or not 0.0 <= args.position <= 1.0:
            sys.exit("'set' needs a position between 0.0 (closed) and 1.0 (open)")
    elif args.position is not None:
        sys.exit(f"'{args.action}' takes no position (use 'set POSITION')")
    if args.force is not None and args.force <= 0:
        sys.exit("--force must be > 0")

    g = GripperController()
    if not service_available(g.setup_file, g.service_name):
        sys.exit(f"service {g.service_name} not found - is the HEAL robot launch (gripper controller) running? "
                 f"(ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', 'unset')})")

    if args.action == "open":
        ok = g.open_gripper(force=args.force, timeout_s=args.timeout)
    elif args.action == "close":
        ok = g.close_gripper(force=args.force, timeout_s=args.timeout)
    else:
        ok = g.set(args.position, force=args.force, timeout_s=args.timeout)

    print("done" if ok else "FAILED (see the messages above)")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
