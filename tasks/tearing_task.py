#!/usr/bin/env python3
"""
tearing_task.py - both arms take the page from the stand, lift it, twist it and tear it, stage by stage.

    python3 tasks/tearing_task.py --dry-run               # check, detect, plan: nothing moves
    python3 tasks/tearing_task.py --no-grippers           # rehearse the arm motion, fingers untouched
    python3 tasks/tearing_task.py --until descend         # stop after a stage
    python3 tasks/tearing_task.py                         # everything
    python3 tasks/tearing_task.py --set franka.up=0.13 --set lift.distance=0.05

Stages (every motion waits for Enter; Ctrl+C stops the arms):
  1 check    drivers, camera and grippers are up, nobody else commands the arms   (nothing moves)
  2 detect   marker pose from cam2, once, before an arm can block the view        (nothing moves)
  3 plan     all moves of both arms simulated; refused as a whole if one fails    (nothing moves)
  4 open     both grippers open
  5 approach HEAL, then Franka, to a point ABOVE the page. HEAL goes first because it may need a curved
             joint-space move, which is safer while the Franka is still away
  6 descend  Franka, then HEAL, straight down to the grasp point
  7 grip     Franka closes, then HEAL
  8 lift     both arms up AT THE SAME TIME, along the same physical direction; if one stops, or they
             drift relative to each other, both stop
  9 twist    both tools turn in place about the marker's X, in opposite directions, at the same time
 10 tear     both arms move along one marker axis, in opposite directions, at the same time
 11 hold     arms stand still holding the page; type r to release it

Numbers come from config/tearing.yml. Each run is recorded in logs/tearing_<time>.yml.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time
from datetime import datetime
from types import SimpleNamespace

import numpy as np
import rclpy
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from utils.arm_motion import Arm, check_target, read_joint_states  # noqa: E402
from utils.aruco import (  # noqa: E402
    DEPTH_TOPIC, MARKER_SIZE, MAX_AXIS_UNCERTAINTY_DEG, MAX_FRAME_JITTER, MAX_MEDIAN_ERR, check_ambiguity,
    closer_variant, detect_marker, load_cam_to_robot, marker_axis, plane_chooser, rot_z)
from utils.heal_approach import joint_move, joint_path_problem, plan_joint_approach  # noqa: E402
from utils.dls_velocity_commander import normalize_quaternion, quaternion_multiply  # noqa: E402
from utils.kinematics import Kin, load_tf, quat_from_rotvec, simulate  # noqa: E402
from utils.paths import CAM2_TO_FRANKA, CAM2_TO_HEAL, CONFIG_DIR, FRANKA_TO_HEAL, FRANKA_URDF, HEAL_URDF  # noqa: E402
from utils.robots import FRANKA, HEAL  # noqa: E402

STAGES = ["check", "detect", "plan", "open", "approach", "descend", "grip", "lift", "twist", "tear", "hold"]
IMAGE_TOPIC = "/camera/camera/color/image_raw"
INFO_TOPIC = "/camera/camera/color/camera_info"
FRANKA_GRASP_SRV = "/NS_1/franka_gripper/grasp/_action/send_goal"
HEAL_GRIP_SRV = "/gripper_controller/command"
CAMERA_LAUNCH = ("ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true "
                 "rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30")
UP = np.array([0.0, 0.0, 1.0])


class Stop(Exception):
    """The run ends here, for the reason given."""


def ask(text):
    if input(f"\n{text} [Enter = go, anything else = stop here]: ").strip():
        raise Stop("stopped by you")


# ------------------------------------------------------------------ 1 check
def stage_check(grippers, camera=True):
    node = rclpy.create_node("tearing_check")
    try:
        end = time.monotonic() + 3.0
        while time.monotonic() < end:                       # let discovery finish
            rclpy.spin_once(node, timeout_sec=0.1)
        bad = []
        for R in (FRANKA, HEAL):
            for topic in (R["js"], R["desc"]):
                if not node.count_publishers(topic):
                    bad.append(f"{R['name']}: nothing publishes {topic} - is its launch running?")
            if not node.count_subscribers(R["cmd"]):
                bad.append(f"{R['name']}: no velocity controller listens on {R['cmd']}")
            others = sorted({p.node_name for p in node.get_publishers_info_by_topic(R["cmd"])})
            if others:
                bad.append(f"{R['name']}: {others} already send(s) velocities - close it first")
        cam = [t for t in (IMAGE_TOPIC, INFO_TOPIC, DEPTH_TOPIC) if camera and not node.count_publishers(t)]
        if cam:
            bad.append(f"camera: nothing publishes {', '.join(cam)}. Start it with:\n      {CAMERA_LAUNCH}")
        if grippers:
            services = {n for n, _ in node.get_service_names_and_types()}
            bad += [f"gripper: {s} not found" for s in (FRANKA_GRASP_SRV, HEAL_GRIP_SRV) if s not in services]
    finally:
        node.destroy_node()
    if bad:
        raise Stop("not ready:\n    - " + "\n    - ".join(bad))
    print("  " + ", ".join(["arms"] + ["camera"] * camera + ["grippers"] * bool(grippers)) + ": ready")


# ------------------------------------------------------------------ 2 detect
def stage_detect(cfg, show):
    """-> {marker id: (p_cam, per-frame rotations)}"""
    T = load_cam_to_robot(CAM2_TO_FRANKA)
    plane, frames = cfg["marker"]["plane"], int(cfg["marker"]["frames"])
    found = {}
    for mid in sorted({int(cfg["franka"]["id"]), int(cfg["heal"]["id"])}):
        print(f"  looking for marker {mid} ...")
        p, _, std, _, n, Rs, amb = detect_marker(
            mid, MARKER_SIZE, frames, IMAGE_TOPIC, INFO_TOPIC, "DICT_4X4_50", show=show,
            choose=plane_chooser(T[:3, :3], plane), depth_topic=DEPTH_TOPIC)
        check_ambiguity(SimpleNamespace(orient="topdown", hover_axis="y", marker_plane=plane), amb)
        err = 1.25 * float(np.linalg.norm(std)) / math.sqrt(n)
        if err > MAX_MEDIAN_ERR or std.max() > MAX_FRAME_JITTER:
            raise Stop(f"marker {mid} is not steady (median good to {err * 1000:.1f} mm, "
                       f"jitter {std.max() * 1000:.0f} mm)")
        print(f"  marker {mid}: {np.linalg.norm(p):.2f} m from the camera, good to ~{err * 1000:.1f} mm")
        found[mid] = (p, Rs)
    return found


# ------------------------------------------------------------------ 3 plan
def marker_dir(arm_cfg, found, calib, name):
    """One axis of this arm's marker as a unit vector in this arm's base frame."""
    a, unc, _ = marker_axis(load_cam_to_robot(calib)[:3, :3], found[int(arm_cfg["id"])][1], name)
    if unc > MAX_AXIS_UNCERTAINTY_DEG:
        raise Stop(f"marker {name} axis is uncertain by {unc:.1f} deg")
    return a / np.linalg.norm(a)


def turned(rotvec, quat):
    return normalize_quaternion(quaternion_multiply(quat_from_rotvec(rotvec), quat))


def grasp_pose(arm_cfg, found, calib, finger_turn, q_now):
    """Grasp point and gripper orientation in this arm's base frame: pointing down, then turned by `turn` degrees
    about the marker's Z. The fingers close through the page."""
    T = load_cam_to_robot(calib)
    p_cam = found[int(arm_cfg["id"])][0]
    axes = {name: marker_dir(arm_cfg, found, calib, name) for name in ("x", "y")}
    p = T[:3, :3] @ p_cam + T[:3, 3] + axes["x"] * arm_cfg["offset_x"] + axes["y"] * arm_cfg["up"]
    x = axes["x"] * [1.0, 1.0, 0.0]
    if np.linalg.norm(x) < 0.3:
        raise Stop("marker X is almost vertical - is the marker turned sideways?")
    x /= np.linalg.norm(x)
    t = math.radians(arm_cfg.get("turn", 0.0))      # about the marker's Z, which is the gripper's Y here
    turn = np.array([[math.cos(t), 0.0, math.sin(t)], [0.0, 1.0, 0.0], [-math.sin(t), 0.0, math.cos(t)]])
    R = np.column_stack([x, np.cross(-UP, x), -UP]) @ turn @ rot_z(finger_turn)
    return p, closer_variant(R, q_now)[0]


def crosses(a, b, c, d):
    """Do the segments a-b and c-d cross, seen from above?"""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def stage_plan(cfg, found, tear=True):
    """Simulate every move of both arms (tear=False: only up to the lift). -> targets, or Stop."""
    T_fh = load_tf(FRANKA_TO_HEAL)
    T_hf = np.linalg.inv(T_fh)

    def to_franka(p):
        return T_hf[:3, :3] @ p + T_hf[:3, 3]

    clear, lift, min_tip = cfg["approach"]["clearance"], cfg["lift"]["distance"], cfg["safety"]["min_tip_distance"]
    js = read_joint_states({"franka": FRANKA["js"], "heal": HEAL["js"]})
    plan = {"T_fh": T_fh, "up": {"franka": UP, "heal": T_fh[:3, :3] @ UP}}
    for key, R, urdf, calib, turn in (("heal", HEAL, HEAL_URDF, CAM2_TO_HEAL, math.pi / 2),
                                      ("franka", FRANKA, FRANKA_URDF, CAM2_TO_FRANKA, 0.0)):
        kin = Kin(urdf, R["base"], R["tip"])
        q0 = kin.q_from(js[key])
        p0, o0 = kin.fk(q0)
        up = plan["up"][key]
        p_grasp, quat = grasp_pose(cfg[key], found, calib, turn, o0)
        p_above = p_grasp + up * clear
        if min(p_grasp[2], p_above[2]) < R["min_z"]:
            raise Stop(f"{R['name']}: grasp point z {p_grasp[2]:.3f} m is below {R['min_z']} m")
        why, q_joint = check_target(R, kin, q0, p_above, quat, "-> above the page"), None
        if not why:
            ok, why, _, q_above = simulate(kin, R, q0, p0, o0, p_above, quat)
            why = why or check_target(R, kin, q_above, p_grasp, quat, "above -> grasp")
        if why and key == "heal":
            print(f"  HEAL: no straight line ({why}) -> planning a joint-space move")
            q_joint, info = plan_joint_approach(kin, R, q0, p_above, p_grasp, quat, True, R["min_z"])
            if q_joint is None:
                raise Stop(f"HEAL: {info}")
            wrist = Kin(urdf, R["base"], "end-effector")
            why = joint_path_problem([("tool tip", kin), ("wrist", wrist)], q0, q_joint, R["min_z"])
            q_above = q_joint
            print(f"  HEAL: {info}. The tool will NOT move in a straight line")
        if why:
            raise Stop(f"{R['name']}: {why}")
        ok, why, _, q_grasp = simulate(kin, R, q_above, *kin.fk(q_above), p_grasp, quat)
        if not why:
            p_lift = p_grasp + up * lift
            why = check_target(R, kin, q_grasp, p_lift, quat, "lift")
        twist = marker_dir(cfg[key], found, calib, "x") * math.radians(cfg["twist"][key])
        pull = marker_dir(cfg[key], found, calib, cfg["tear"]["axis"]) * cfg["tear"][key]
        if not why and tear:
            q_lift = simulate(kin, R, q_grasp, *kin.fk(q_grasp), p_lift, quat)[3]
            ok, why, _, q_twist = simulate(kin, R, q_lift, *kin.fk(q_lift), p_lift, turned(twist, quat))
            why = f"twist of {cfg['twist'][key]:+.0f} deg: {why}" if why else None
            if not why:
                why = check_target(R, kin, q_twist, p_lift + pull, turned(twist, quat), "tear")
                why = f"tear move: {why}" if why else None
        if why:
            raise Stop(f"{R['name']}: {why}")
        steps = np.linspace(0, 1, 41)
        path = ([kin.fk(q0 + s * (q_joint - q0))[0] for s in steps] if q_joint is not None
                else [p0 + s * (p_above - p0) for s in steps])
        plan[key] = SimpleNamespace(start=p0, above=p_above, grasp=p_grasp, quat=quat, q_joint=q_joint,
                                    names=kin.names, path=path, lift=p_lift, twist=twist, pull=pull)

    f, h = plan["franka"], plan["heal"]
    # everything below in the Franka base frame
    gap = float(np.linalg.norm(f.grasp - to_franka(h.grasp)))
    near_heal = min(np.linalg.norm(to_franka(p) - f.start) for p in h.path)
    near_franka = min(np.linalg.norm(p - to_franka(h.above)) for p in f.path)
    print(f"  gripper tips: {gap * 100:.1f} cm apart on the page; closest while approaching "
          f"{min(near_heal, near_franka) * 100:.1f} cm")
    if min(gap, near_heal, near_franka) < min_tip:
        raise Stop(f"the gripper tips would come closer than {min_tip * 100:.0f} cm")
    if crosses(np.zeros(2), f.grasp[:2], T_hf[:2, 3], to_franka(h.grasp)[:2]):
        raise Stop("the arms would cross: swap the sides (signs of offset_x, or the marker ids)")
    if tear:
        gap = min(float(np.linalg.norm(f.lift + s * f.pull - to_franka(h.lift + s * h.pull))) for s in np.linspace(0, 1, 21))
        if gap < min_tip:
            raise Stop(f"the gripper tips would come {gap * 100:.1f} cm close while tearing")
        if crosses(np.zeros(2), (f.lift + f.pull)[:2], T_hf[:2, 3], to_franka(h.lift + h.pull)[:2]):
            raise Stop("the arms would cross while tearing: swap the signs under tear")
    print("  !! only the gripper tips are checked against each other, not elbows, the stand or the table")
    for key in ("franka", "heal"):
        print(f"  {key:6} grasp {np.round(plan[key].grasp, 4)}  above {np.round(plan[key].above, 4)}  (own base frame)")
    return plan


# ------------------------------------------------------------------ grippers
def make_grippers():
    from utils.gripper_commands.franka_gripper import FrankaGripperController
    from utils.gripper_commands.heal_dynamixel_gripper import GripperController
    return FrankaGripperController(default_load_mass=None), GripperController(verbose=False)


def stage_open(grips):
    ok_f = grips[0].open_gripper(speed=0.05, reset_load=False)
    ok_h = grips[1].open_gripper(timeout_s=10.0)
    if not (ok_f and ok_h):
        raise Stop("a gripper did not open")


def stage_grip(grips, cfg):
    # same call as franka_gripper_cmd.py close: done wherever the fingers stop, so it cannot tell if the page is held
    if not grips[0].close_gripper(width=0.0, speed=0.05, force=cfg["franka_force"], epsilon_inner=0.01,
                                  epsilon_outer=0.08, apply_load=False):
        raise Stop("the Franka gripper did not close")
    if not grips[1].close_gripper(force=cfg["heal_force"], timeout_s=10.0):
        raise Stop("the HEAL gripper did not close - the Franka is holding the page")


# ------------------------------------------------------------------ 8 lift, 9 twist, 10 tear
def move_together(af, ah, step_f, step_h, T_fh, max_mismatch, what="lift", rot_f=np.zeros(3), rot_h=np.zeros(3)):
    """Start both arms at the same moment: step = straight move, rot = turn in place (rotation vector). Stops both if
    one stops or, unless max_mismatch is None, if their relative position changes. -> mismatch"""
    pf, qf = af.pose()
    ph, qh = ah.pose()

    def between():
        return T_fh[:3, :3] @ af.pose()[0] - ah.pose()[0]

    d0, worst, why = between(), 0.0, None
    af.ds.start(pf + step_f, turned(rot_f, qf))
    ah.ds.start(ph + step_h, turned(rot_h, qh))
    print(f"  both arms: {what}, {max(af.ds.T, ah.ds.T):.1f} s ... (Ctrl+C stops both)")
    try:
        while not why and any(a.ds.phase in ("move", "settle") for a in (af, ah)):
            for a in (af, ah):
                if a.ds.phase == "abort":
                    why = f"{a.R['name']} stopped: {a.ds.reason}"
            miss = float(np.linalg.norm(between() - d0))
            worst = max(worst, miss)
            if max_mismatch is not None and miss > max_mismatch:
                why = why or f"the arms moved {miss * 1000:.0f} mm relative to each other"
            time.sleep(0.005)
    except KeyboardInterrupt:
        why = "Ctrl+C"
    if not why and any(a.ds.phase != "done" for a in (af, ah)):
        why = af.ds.reason or ah.ds.reason
    if why:
        for a in (af, ah):
            a.ds.phase, a.ds.reason = "abort", why
        raise Stop(f"both arms stopped during the {what}: {why}")
    print(f"  {what} done" + (f"; largest mismatch between the arms {worst * 1000:.1f} mm" if max_mismatch else ""))
    return worst


# ------------------------------------------------------------------ main
def load_config(path, overrides):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    for item in overrides:
        try:
            key, value = item.split("=", 1)
            section, name = key.split(".")
            old = cfg[section][name]
            cfg[section][name] = type(old)(value)
        except (ValueError, KeyError):
            sys.exit(f"--set {item}: use section.name=value with a name from {path}")
    a, l_ = cfg["approach"], cfg["lift"]
    if not (0 < a["speed"] <= 0.08 and 0 < a["descend_speed"] <= 0.03 and 0 < l_["speed"] <= 0.03):
        sys.exit("speeds must be: approach.speed <= 0.08, approach.descend_speed <= 0.03, lift.speed <= 0.03 m/s")
    if not (0.02 <= a["clearance"] <= 0.30 and 0 < l_["distance"] <= 0.30):
        sys.exit("approach.clearance must be 0.02-0.30 m and lift.distance at most 0.30 m")
    w, t = cfg["twist"], cfg["tear"]
    if not (0 < w["ang_speed"] <= 0.15 and max(abs(w["franka"]), abs(w["heal"])) <= 90):
        sys.exit("twist.ang_speed must be at most 0.15 rad/s and the twist angles at most 90 deg")
    if not (t["axis"] in ("x", "y", "z") and 0 < t["speed"] <= 0.05 and max(abs(t["franka"]), abs(t["heal"])) <= 0.30):
        sys.exit("tear.axis must be x, y or z, tear.speed at most 0.05 m/s and the tear distances at most 0.30 m")
    return cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(CONFIG_DIR, "tearing.yml"))
    ap.add_argument("--set", action="append", default=[], metavar="SECTION.NAME=VALUE", help="change one value for this run")
    ap.add_argument("--dry-run", action="store_true", help="stages 1-3 only: nothing moves")
    ap.add_argument("--until", choices=STAGES, default="hold", help="stop after this stage")
    ap.add_argument("--no-grippers", action="store_true", help="do not open or close the grippers")
    ap.add_argument("--no-window", action="store_true", help="do not show the camera image")
    args = ap.parse_args()
    cfg = load_config(args.config, args.set)
    last = STAGES.index("plan" if args.dry_run else args.until)
    use_grips = not args.no_grippers and last >= STAGES.index("open")
    record = {"config": cfg, "grippers": use_grips, "finished_stage": None, "result": "ok"}

    def begin(name):
        i = STAGES.index(name)
        if i > last:
            raise Stop(f"stopped after '{STAGES[last]}' as asked")
        print(f"\n== {i + 1} {name} ==")

    def done(name):
        record["finished_stage"] = name

    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # Ctrl+C reaches the movers, they send zero
    arms, gripping = {}, False
    try:
        begin("check")
        stage_check(use_grips)
        done("check")

        begin("detect")
        found = stage_detect(cfg, not args.no_window)
        record["marker_in_camera"] = {k: np.round(v[0], 4).tolist() for k, v in found.items()}
        done("detect")

        begin("plan")
        plan = stage_plan(cfg, found, tear=args.dry_run or last >= STAGES.index("twist"))
        f, h = plan["franka"], plan["heal"]
        record["grasp"] = {k: np.round([*plan[k].grasp, *plan[k].quat], 4).tolist() for k in ("franka", "heal")}
        done("plan")

        begin("open")
        if use_grips:
            ask("Open both grippers?")
            grips = make_grippers()
            stage_open(grips)
        else:
            print("  skipped (--no-grippers)")
        done("open")

        begin("approach")
        a = cfg["approach"]
        fastest = max(a["speed"], cfg["tear"]["speed"]), max(a["ang_speed"], cfg["twist"]["ang_speed"])

        def make_arm(R):
            arm = Arm(R, R["tip"], *fastest)                       # sets the velocity limits of the whole run
            arm.ds.speed, arm.ds.ang_speed = a["speed"], a["ang_speed"]
            return arm

        ask("Move HEAL above the page?")
        if h.q_joint is not None and not joint_move(h.q_joint, h.names):
            raise Stop("HEAL did not reach the point above the page")
        arms["heal"] = make_arm(HEAL)
        if h.q_joint is None and not arms["heal"].move(h.above, h.quat, "above the page"):
            raise Stop("HEAL did not reach the point above the page")
        ask("Move the FRANKA above the page?")
        arms["franka"] = make_arm(FRANKA)
        if not arms["franka"].move(f.above, f.quat, "above the page"):
            raise Stop("the Franka did not reach the point above the page")
        done("approach")

        begin("descend")
        record["miss_mm"] = {}
        for key, target in (("franka", f), ("heal", h)):
            ask(f"Lower {key.upper()} to the page?")
            arms[key].ds.speed = a["descend_speed"]
            if not arms[key].move(target.grasp, target.quat, "down to the page"):
                raise Stop(f"{key} did not reach the grasp point")
            record["miss_mm"][key] = round(float(np.linalg.norm(arms[key].pose()[0] - target.grasp)) * 1000, 1)
        done("descend")

        begin("grip")
        if use_grips:
            ask("Is the page between the fingers of BOTH grippers? Close them?")
            gripping = True
            stage_grip(grips, cfg["grip"])
        else:
            print("  skipped (--no-grippers)")
        done("grip")

        begin("lift")
        ask("Do both grippers hold the page? Lift?" if use_grips else "Lift both arms?")
        for arm in arms.values():
            arm.ds.speed = cfg["lift"]["speed"]
        d = cfg["lift"]["distance"]
        record["lift_mismatch_mm"] = round(1000 * move_together(
            arms["franka"], arms["heal"], plan["up"]["franka"] * d, plan["up"]["heal"] * d,
            plan["T_fh"], cfg["lift"]["max_mismatch"]), 1)
        done("lift")

        begin("twist")
        w = cfg["twist"]
        ask(f"Twist: Franka {w['franka']:+.0f} deg and HEAL {w['heal']:+.0f} deg about the marker's X?")
        for arm in arms.values():
            arm.ds.ang_speed = w["ang_speed"]
        still = np.zeros(3)
        record["twist_mismatch_mm"] = round(1000 * move_together(
            arms["franka"], arms["heal"], still, still, plan["T_fh"], cfg["lift"]["max_mismatch"], "twist",
            f.twist, h.twist), 1)
        done("twist")

        begin("tear")
        t = cfg["tear"]
        ask(f"Tear: Franka {t['franka'] * 100:+.1f} cm and HEAL {t['heal'] * 100:+.1f} cm along the marker's "
            f"{t['axis'].upper()}?")
        for arm in arms.values():
            arm.ds.speed = t["speed"]
        move_together(arms["franka"], arms["heal"], f.pull, h.pull, plan["T_fh"], None, "tear")
        done("tear")

        begin("hold")
        if use_grips and input("\n  Holding the page. Type r + Enter to open both grippers, "
                               "or Enter to leave them closed: ").strip().lower() == "r":
            stage_open(grips)
            gripping = False
        done("hold")
    except Stop as e:
        record["result"] = str(e)
        print(f"\n{e}")
    except SystemExit as e:                                         # the shared checks refuse with sys.exit
        record["result"] = str(e.code)
        print(f"\n{e.code}")
    except (KeyboardInterrupt, EOFError):
        record["result"] = "interrupted"
        print("\ninterrupted - stopping")
    finally:
        for arm in arms.values():
            arm.close()
        if gripping:
            print("The grippers were told to close and stay closed. To open them:\n"
                  "  python3 gripper/franka_gripper_cmd.py open\n  python3 gripper/heal_gripper_cmd.py open")
        elif arms:
            print("The arms stay where they are. Move them up with franka/axis_move.py and heal/heal_axis_move.py")
        path = os.path.join(ROOT, "logs", f"tearing_{datetime.now().strftime('%Y%m%d_%H%M%S')}.yml")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as fh:
            yaml.safe_dump(record, fh, sort_keys=False)
        print(f"record: {path}")
        rclpy.try_shutdown()
    ok = record["result"] == "ok" or record["result"].startswith("stopped ")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
