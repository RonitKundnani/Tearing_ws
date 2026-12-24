#!/usr/bin/env python3
"""
franka_gripper_cmd.py - open or close the Franka hand.

    python3 gripper/franka_gripper_cmd.py open                    # open fully (8 cm)
    python3 gripper/franka_gripper_cmd.py close                   # grasp: close until it holds something (or shuts)
    python3 gripper/franka_gripper_cmd.py close --force 30        # gentler grasp
    python3 gripper/franka_gripper_cmd.py open --width 0.05       # open to 5 cm
    python3 gripper/franka_gripper_cmd.py home                    # homing (calibrate the fingers)

open  -> /NS_1/franka_gripper/move   (franka_msgs/action/Move)
close -> /NS_1/franka_gripper/grasp  (franka_msgs/action/Grasp)
         The grasp succeeds when the fingers stop anywhere between 0 and --max-width: on an object
         or fully shut. --width / --epsilon ask for a specific object width instead.
home  -> /NS_1/franka_gripper/homing

Uses utils/gripper_commands/franka_gripper.py (FrankaGripperController). Payload compensation is NOT
changed unless --set-load KG is given (close) or --reset-load (open).
"""
import argparse
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
sys.path.insert(0, ROOT)

from utils.gripper_commands.franka_gripper import FrankaGripperController  # noqa: E402

MAX_WIDTH = 0.08            # m  Franka hand fully open


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["open", "close", "home"])
    ap.add_argument("--width", type=float, default=None,
                    help="open: target width, m (default 0.08 = fully open). "
                         "close: expected object width, m (default: anything up to --max-width)")
    ap.add_argument("--epsilon", type=float, default=0.005,
                    help="close with --width: accepted error around --width, m (default 0.005)")
    ap.add_argument("--max-width", type=float, default=MAX_WIDTH,
                    help="close without --width: grasp counts as done if the fingers stop below this, m")
    ap.add_argument("--force", type=float, default=40.0, help="close: grasp force, N (default 40, max 70)")
    ap.add_argument("--speed", type=float, default=0.05, help="finger speed, m/s (default 0.05, max 0.1)")
    ap.add_argument("--set-load", type=float, default=None, metavar="KG",
                    help="close: also set the payload mass for the arm's compensation (default: unchanged)")
    ap.add_argument("--reset-load", action="store_true", help="open: also reset the payload to 0 kg")
    ap.add_argument("--ns", default="/NS_1", help="Franka namespace (default /NS_1)")
    args = ap.parse_args()

    if not 0 < args.speed <= 0.1:
        sys.exit("--speed must be in (0, 0.1] m/s")
    if not 0 < args.force <= 70:
        sys.exit("--force must be in (0, 70] N")

    g = FrankaGripperController(namespace=args.ns, default_load_mass=None)

    if args.action == "home":
        ok = g.homing_gripper()
    elif args.action == "open":
        width = MAX_WIDTH if args.width is None else args.width
        if not 0 <= width <= MAX_WIDTH:
            sys.exit(f"--width must be in [0, {MAX_WIDTH}] m")
        ok = g.open_gripper(width=width, speed=args.speed, reset_load=args.reset_load)
    else:
        if args.width is None:          # "just close": accept any stop between 0 and max-width
            width, eps_in, eps_out = 0.0, 0.01, args.max_width
        else:
            width, eps_in, eps_out = args.width, args.epsilon, args.epsilon
        ok = g.close_gripper(width=width, speed=args.speed, force=args.force,
                             epsilon_inner=eps_in, epsilon_outer=eps_out,
                             apply_load=args.set_load is not None, load_mass=args.set_load)

    print("done" if ok else "FAILED (see the messages above)")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
