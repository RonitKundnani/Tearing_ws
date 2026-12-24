#!/usr/bin/env python3
"""
heal_ik.py - move the Heal end-effector to a Cartesian pose (IK -> joint-space move)

  * ik(): damped-least-squares IK on the KDL chain base_link -> end-effector
    (same chain as fk() in heal_init.py), seeded from the current joints,
    clipped to the URDF joint limits, with random restarts if the seed fails.
  * Solves FIRST, prints the joint solution + FK check, asks for Enter, then
    moves with heal_init.move() (speed-limited, all joints arrive together,
    zero velocity on finish / error / timeout / lost /joint_states / Ctrl+C).
  * Refuses to move if another node publishes to the velocity topic.

Note: the motion is a straight line in JOINT space, so the tool path between
start and goal is curved, not a straight Cartesian line.

Run (heal_init.py must be in the same folder; robot launch up, teleop closed):
    python3 heal/heal_ik.py                                  # default pose below
    python3 heal/heal_ik.py x y z qx qy qz qw                # any pose (base_link frame)
"""

import math
import sys
import time

import numpy as np
import rclpy
import PyKDL as kdl
from urdf_parser_py.urdf import URDF
from kdl_parser_py.urdf import treeFromUrdfModel
from std_msgs.msg import Float64MultiArray

from heal_init import (HealInit, move, fk, fmt_pose, CMD_TOPIC, JOINT_STATES_TOPIC,
                       BASE_LINK, TIP_LINK, JOINT_ORDER, MAX_JOINT_VEL, TOL_RAD)

#   position:
#     x: -0.22186268091580913
#     y: 0.3829744678173513
#     z: 0.5909385191032435
#   orientation:
#     x: 0.05958093409752418
#     y: 0.7338459796650822
#     z: 0.06376618469969313
#     w: 0.6736869184645837




# For Tearing position 
# TARGET_POS = (-0.22186268091580913, 0.3829744678173513, 0.5909385191032435)
# TARGET_QUAT = [0.05958093409752418, 0.7338459796650822, 0.06376618469969313, 0.6736869184645837]  # x,y,z,w

#   position:
#     x: -0.33723785103974285
#     y: 0.3743886288534497
#     z: 0.5464036575422133
#   orientation:
#     x: -0.014381373042281468
#     y: 0.028927312299536843
#     z: 0.08995034699562764
#     w: 0.9954221826882852

#FOR vertical position
TARGET_POS = (-0.33723785103974285, 0.3743886288534497, 0.5464036575422133)
TARGET_QUAT = [-0.014381373042281468, 0.028927312299536843, 0.08995034699562764, 0.9954221826882852]  # x,y,z,w


IK_POS_TOL = 1e-4       # m
IK_ROT_TOL = 1e-3       # rad
IK_MAX_ITER = 500
IK_DAMPING = 0.05
IK_MAX_STEP = 0.2       # rad per iteration (keeps the solver from jumping branches)
IK_RESTARTS = 20


def ik(urdf_xml, pos, quat_xyzw, q_seed, base=BASE_LINK, tip=TIP_LINK, rng_seed=0):
    """Joint angles {joint: rad} that put `tip` at pos/quat (in `base`).

    q_seed: {joint: rad}, usually the current joints (gives the closest solution).
    Returns (joints_dict, ok, pos_err_m, rot_err_rad).
    """
    robot = URDF.from_xml_string(urdf_xml)
    ok, tree = treeFromUrdfModel(robot)
    if not ok:
        raise RuntimeError("could not build KDL tree from URDF")
    chain = tree.getChain(base, tip)
    names = [chain.getSegment(i).getJoint().getName() for i in range(chain.getNrOfSegments())
             if chain.getSegment(i).getJoint().getTypeName() not in ("None", "Fixed")]
    n = len(names)
    if n == 0:
        raise RuntimeError(f"chain {base} -> {tip} has no joints")

    lo = np.full(n, -np.inf)
    hi = np.full(n, np.inf)
    for i, name in enumerate(names):
        j = robot.joint_map.get(name)
        if j is not None and j.type != "continuous" and j.limit is not None:
            if j.limit.lower is not None:
                lo[i] = j.limit.lower
            if j.limit.upper is not None:
                hi[i] = j.limit.upper

    q_norm = np.linalg.norm(quat_xyzw)
    qx, qy, qz, qw = (np.asarray(quat_xyzw, float) / q_norm)
    target = kdl.Frame(kdl.Rotation.Quaternion(qx, qy, qz, qw), kdl.Vector(*pos))

    fk_s = kdl.ChainFkSolverPos_recursive(chain)
    jac_s = kdl.ChainJntToJacSolver(chain)
    q_kdl = kdl.JntArray(n)
    jac = kdl.Jacobian(n)
    f = kdl.Frame()
    lam2 = IK_DAMPING ** 2

    def solve_from(q):
        q = np.clip(q, lo, hi)
        ep = er = float("inf")
        for _ in range(IK_MAX_ITER):
            for i in range(n):
                q_kdl[i] = q[i]
            fk_s.JntToCart(q_kdl, f)
            tw = kdl.diff(f, target)               # error twist in base frame (vel = dp, rot = rotation vector)
            e = np.array([tw.vel[0], tw.vel[1], tw.vel[2], tw.rot[0], tw.rot[1], tw.rot[2]])
            ep, er = np.linalg.norm(e[:3]), np.linalg.norm(e[3:])
            if ep < IK_POS_TOL and er < IK_ROT_TOL:
                return q, True, ep, er
            jac_s.JntToJac(q_kdl, jac)
            J = np.array([[jac[r, c] for c in range(n)] for r in range(6)])
            dq = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(6), e)
            m = np.max(np.abs(dq))
            if m > IK_MAX_STEP:
                dq *= IK_MAX_STEP / m
            q = np.clip(q + dq, lo, hi)
        return q, False, ep, er

    seed = np.array([float(q_seed[nm]) for nm in names])
    best = solve_from(seed)
    rng = np.random.default_rng(rng_seed)
    for _ in range(IK_RESTARTS):
        if best[1]:
            break
        a = np.where(np.isfinite(lo), lo, -math.pi)
        b = np.where(np.isfinite(hi), hi, math.pi)
        cand = solve_from(rng.uniform(a, b))
        if cand[1] or cand[2] + cand[3] < best[2] + best[3]:
            best = cand

    q, ok, ep, er = best
    return dict(zip(names, q.tolist())), ok, ep, er


def parse_target():
    a = sys.argv[1:]
    if len(a) == 0:
        return TARGET_POS, TARGET_QUAT
    if len(a) != 7:
        sys.exit("usage: heal_ik.py [x y z qx qy qz qw]")
    v = [float(x) for x in a]
    return v[:3], v[3:]


def main():
    pos, quat = parse_target()
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = HealInit()
    try:
        node.spin_for(0.5)
        others = node.get_publishers_info_by_topic(CMD_TOPIC)
        if others:
            print(f"ERROR: {sorted({p.node_name for p in others})} already publish(es) to {CMD_TOPIC}. Not moving.")
            return
        node.pub = node.create_publisher(Float64MultiArray, CMD_TOPIC, 10)

        t0 = time.monotonic()
        while (node.js is None or node.urdf is None) and time.monotonic() - t0 < 10.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.js is None:
            print(f"ERROR: no full arm message on {JOINT_STATES_TOPIC}.")
            return
        if node.urdf is None:
            print("ERROR: no URDF on /robot_description - IK needs it.")
            return

        q_now = dict(zip(JOINT_ORDER, node.q_now()))
        print("Target      :", fmt_pose(pos, quat))
        print("FK now      :", fmt_pose(*fk(node.urdf, q_now)))

        sol, ok, ep, er = ik(node.urdf, pos, quat, q_now)
        print(f"\nIK {'converged' if ok else 'DID NOT converge'}: "
              f"pos err {ep * 1000:.2f} mm, rot err {math.degrees(er):.3f} deg")
        if not ok:
            print("Pose is probably unreachable (or outside joint limits). Not moving.")
            return

        target = np.array([sol[j] for j in JOINT_ORDER])
        q = node.q_now()
        print("\n joint     now [deg]   IK [deg]   move [deg]")
        for j, a, b in zip(JOINT_ORDER, q, target):
            print(f" {j:7s} {math.degrees(a):10.2f} {math.degrees(b):10.2f} {math.degrees(b - a):+11.2f}")
        print("FK of IK    :", fmt_pose(*fk(node.urdf, sol)))

        biggest = float(np.max(np.abs(target - q)))
        if biggest < TOL_RAD:
            print("\nAlready there.")
            return
        print(f"\nLargest joint move {math.degrees(biggest):.1f} deg, about "
              f"{biggest / MAX_JOINT_VEL + 1:.0f} s. Keep the e-stop in reach.")
        input("Press Enter to move (Ctrl+C to cancel) ")

        node.spin_for(0.05)
        moved = move(node, target)
        node.spin_for(0.2)
        p_n, qt_n = fk(node.urdf, dict(zip(JOINT_ORDER, node.q_now())))
        print(f"\n\n{'Target reached.' if moved else 'Target NOT reached.'}")
        print("FK now      :", fmt_pose(p_n, qt_n))
        print(f"position error {math.dist(pos, p_n) * 1000:.1f} mm")
    except (KeyboardInterrupt, EOFError):
        print("\nCancelled.")
    finally:
        node.zero()
        time.sleep(0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
