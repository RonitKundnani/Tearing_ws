#!/usr/bin/env python3
"""
reset_arms.py - after a run: open both grippers, then send Franka home, then HEAL.

    python3 tasks/reset_arms.py --dry-run     # only check and plan: nothing moves
    python3 tasks/reset_arms.py               # Enter before every step
    python3 tasks/reset_arms.py --auto        # one Enter, then everything

Steps:
  1 check    arms and grippers are up, nobody else commands the arms     (nothing moves)
  2 plan     both ways home are checked; refused as a whole if one fails (nothing moves)
  3 open     both grippers. Franka's is skipped if it is already open
  4 franka   straight up, away from the page, then home
  5 heal     the same
If a step fails or you stop it, the steps after it do not run.

Home of Franka: FRANKA_HOME below, the same pose as move_to_start_controller.
Home of HEAL:   HEAL_HOME below, all joints at zero. Not the saved pose of heal/heal_init.py.
"""
from __future__ import annotations

import argparse
import glob
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import rclpy
import yaml
from rclpy.signals import SignalHandlerOptions

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from tasks.tearing_task import UP, Stop, ask, make_grippers, stage_check  # noqa: E402
from utils.arm_motion import Arm, read_joint_states  # noqa: E402
from utils.heal_approach import joint_path_problem  # noqa: E402
from utils.joint_motion import arm_gaps, body_points, move_joints  # noqa: E402
from utils.kinematics import Kin, limit_problem, load_tf, simulate  # noqa: E402
from utils.paths import FRANKA_TO_HEAL, FRANKA_URDF, HEAL_URDF  # noqa: E402
from utils.robots import FRANKA, HEAL  # noqa: E402

FRANKA_HOME = [0.0, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2, math.pi / 4]
HEAL_HOME = [0.0] * 6
FRANKA_FINGERS = "/NS_1/franka_gripper/joint_states"
FRANKA_OPEN = 0.07      # m    wider than this counts as open (fully open reads about 0.076)

AT_HOME = 0.02          # rad  closer than this to home: nothing to do
CLEAR_Z = 0.45          # m    tool this high is already well above the page (grasped at about 0.30)
LIFT_SPEED = 0.03       # m/s  going up from the page
LIFT_ANG_SPEED = 0.15   # rad/s
MIN_GAP = 0.15          # m    between the centre lines of the two arms
NEAR = 0.15             # m    while the tool is this close (sideways) to where it left the page ...
ABOVE = 0.03            # m    ... it must stay this much above the height it has now
CLEAR_PAGE = 0.05       # m    tool this far in front of / behind the page: going home may dip, if it only moves away
HIGHER = (0.12, 0.16, 0.20)     # m    tried when going up by --lift is not enough


# ------------------------------------------------------------------ 2 plan
def last_page(T_fh):
    """Where the newest task run took the page: {arm: (grasp point, horizontal normal of the page)}, or {}."""
    logs = sorted(glob.glob(os.path.join(ROOT, "logs", "tearing_*.yml")))
    if not logs:
        return {}
    with open(logs[-1]) as fh:
        grasp = (yaml.safe_load(fh) or {}).get("grasp")
    if not grasp:
        return {}
    f, h = np.array(grasp["franka"][:3]), np.array(grasp["heal"][:3])
    along = (T_fh[:3, :3] @ f + T_fh[:3, 3] - h) * [1.0, 1.0, 0.0]          # along the page, in the HEAL base frame
    n = np.array([along[1], -along[0], 0.0]) / np.linalg.norm(along)
    return {"heal": (h, n), "franka": (f, T_fh[:3, :3].T @ n)}


def leaves_page(path, page):
    """True if the tool is already clear of the page, only moves further away, and stays above the grasp height."""
    if page is None or np.linalg.norm((path[0] - page[0])[:2]) > 0.30:       # not where that run left it
        return False
    d = (path - page[0]) @ page[1]
    d = d * np.sign(d[0])
    return bool(d[0] >= CLEAR_PAGE and d.min() >= d[0] - 0.005 and np.all(path[d < NEAR, 2] >= page[0][2] + ABOVE))


def way_home(R, kin, wrist, q0, home, up, lift, other_points, T, page=None):
    """Check: up from the page, then all joints to home. -> plan, or Stop."""
    name = R["name"]
    plan = SimpleNamespace(q_home=home, top=None, quat=None, at_home=False)
    if np.max(np.abs(home - q0)) < AT_HOME:
        plan.at_home = True
        print(f"  {name}: already home")
        return plan
    bad = limit_problem(kin.names, home, R["limits"])
    if bad:
        raise Stop(f"{name}: home is too close to a joint limit: {bad}")

    p0, quat = kin.fk(q0)
    if lift <= 0 or p0[2] >= CLEAR_Z:
        heights = [0.0]                                 # no need to go up first
    else:
        heights = [h for h in (lift, *HIGHER) if h >= lift]
    for h in heights:
        q_top, why = q0, None
        if h:
            plan.top, plan.quat = p0 + up * h, quat
            _, why, _, q_top = simulate(kin, R, q0, p0, quat, plan.top, quat)
        path = np.array([kin.fk(q_top + s * (home - q_top))[0] for s in np.linspace(0, 1, 51)])
        near = np.linalg.norm(path[:, :2] - path[0, :2], axis=1) < NEAR
        low = float(path[near, 2].min() - p0[2])
        if h and not why and low < ABOVE and not leaves_page(path, page):
            why = f"on the way home the tool would be only {low * 100:.0f} cm above where it is now, close to the stand"
        why = why or joint_path_problem([("tool tip", kin), ("wrist", wrist)], q_top, home, R["min_z"])
        if not why:
            break
    else:
        raise Stop(f"{name}: {why}. Move it away from the stand first with "
                   f"{'franka/axis_move.py' if R is FRANKA else 'heal/heal_axis_move.py'}, "
                   f"or use --lift 0 if it is already clear of the page and the stand")
    gaps = np.concatenate([arm_gaps(kin, q0, q_top, other_points, T, 10), arm_gaps(kin, q_top, home, other_points, T)])
    if gaps.min() < min(MIN_GAP, gaps[0] - 0.01):
        raise Stop(f"{name}: would pass {gaps.min() * 100:.0f} cm from the other arm (they are {gaps[0] * 100:.0f} cm "
                   f"apart now). Move one arm away first")
    rise = "no need to go up first" if plan.top is None else f"up {np.linalg.norm(plan.top - p0) * 100:.0f} cm"
    print(f"  {name}: {rise}, then home; largest joint move {math.degrees(np.max(np.abs(home - q_top))):.0f} deg; "
          f"tool at least {path[:, 2].min():.2f} m high; other arm at least {gaps.min() * 100:.0f} cm away")
    return plan


def make_plan(lift):
    js = read_joint_states({"franka": FRANKA["js"], "heal": HEAL["js"]})
    T_fh = load_tf(FRANKA_TO_HEAL)
    T_hf = np.linalg.inv(T_fh)
    page = last_page(T_fh)
    kf, kh = Kin(FRANKA_URDF, FRANKA["base"], FRANKA["tip"]), Kin(HEAL_URDF, HEAL["base"], HEAL["tip"])
    qf, qh = kf.q_from(js["franka"]), kh.q_from(js["heal"])
    home_f = np.array([dict(zip(FRANKA["joints"], FRANKA_HOME))[n] for n in kf.names])
    home_h = np.array([dict(zip(HEAL["joints"], HEAL_HOME))[n] for n in kh.names])

    heal_now = body_points(kh, qh) @ T_hf[:3, :3].T + T_hf[:3, 3]           # in the Franka base frame
    f = way_home(FRANKA, kf, Kin(FRANKA_URDF, FRANKA["base"], "fr3_link8"), qf, home_f, UP, lift, heal_now, None,
                 page.get("franka"))
    # HEAL moves when the Franka is already home
    h = way_home(HEAL, kh, Kin(HEAL_URDF, HEAL["base"], "end-effector"), qh, home_h, T_fh[:3, :3] @ UP, lift,
                 body_points(kf, home_f), T_hf, page.get("heal"))
    print("  !! the stand, the table and people are not known to this check: look before you press Enter")
    return f, h


# ------------------------------------------------------------------ 3 open
def franka_width():
    js = read_joint_states({"fingers": FRANKA_FINGERS})["fingers"]
    return float(sum(js.position[:2]))


def open_grippers():
    franka, heal = make_grippers()
    heal.verbose = True                     # shows the driver's answer
    width = franka_width()
    if width >= FRANKA_OPEN:
        print(f"  Franka: already open ({width * 100:.1f} cm)")
    else:
        print(f"  Franka: fingers at {width * 100:.1f} cm, opening")
        if not franka.open_gripper(speed=0.05, reset_load=False) or franka_width() < FRANKA_OPEN:
            raise Stop("the Franka gripper did not open: no arm was moved")
    # HEAL does not report its finger position, so it always gets the command; harmless if already open
    if not heal.open_gripper(timeout_s=10.0):
        raise Stop("the HEAL gripper did not open: no arm was moved")


# ------------------------------------------------------------------ 4, 5 home
def go_home(R, plan):
    if plan.at_home:
        print(f"  {R['name']}: already home")
        return
    if plan.top is not None:
        arm = Arm(R, R["tip"], LIFT_SPEED, LIFT_ANG_SPEED)
        try:
            ok = arm.move(plan.top, plan.quat, "up from the page")
        finally:
            arm.close()
        if not ok:
            raise Stop(f"{R['name']} did not go up; it was not sent home")
    if not move_joints(R, plan.q_home):
        raise Stop(f"{R['name']} did not reach home")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true", help="steps 1 and 2 only: nothing moves")
    ap.add_argument("--auto", action="store_true", help="ask once, then do everything")
    ap.add_argument("--lift", type=float, default=0.08, metavar="M",
                    help="go up at least this far first, m (default 0.08, 0 = off)")
    args = ap.parse_args()
    if not 0 <= args.lift <= 0.20:
        sys.exit("--lift must be between 0 and 0.20 m")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)      # Ctrl+C reaches the movers, they send zero
    code = 1
    try:
        print("\n== 1 check ==")
        stage_check(True, camera=False)
        print("\n== 2 plan ==")
        f, h = make_plan(args.lift)
        if args.dry_run:
            raise Stop("dry run: nothing was moved")

        def step(title, question):
            print(f"\n== {title} ==")
            if not args.auto:
                ask(question)

        if args.auto:
            ask("Open both grippers (the page will drop), then send Franka home, then HEAL?")
        step("3 open", "Open both grippers? The page will drop")
        open_grippers()
        step("4 franka", "Are both grippers open and is the way free? Send FRANKA home?")
        go_home(FRANKA, f)
        step("5 heal", "Send HEAL home?")
        go_home(HEAL, h)
        print("\nBoth grippers open, both arms home.")
        code = 0
    except Stop as e:
        print(f"\n{e}")
        code = 0 if str(e).startswith(("stopped by you", "dry run")) else 1
    except SystemExit as e:                                         # the shared checks refuse with sys.exit
        print(f"\n{e.code}")
    except (KeyboardInterrupt, EOFError):
        print("\ninterrupted - stopped")
    finally:
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
