"""HEAL joint-space approach: IK, path checks and the joint move, for when a straight line is not possible."""
from __future__ import annotations

import math
import time

import numpy as np
import rclpy

from utils.dls_velocity_commander import quaternion_log_error
from utils.kinematics import limit_problem, rot_to_quat, simulate

MIN_SIGMA_JOINT = 0.04      # joint-space approach: hover and grasp must be at least this far from singular
IK_SEEDS = 150


# ------------------------------------------------------------------ joint-space approach
def solve_ik(kin, q_seed, p, q, iters=300):
    """DLS IK on the URDF model -> (q, converged)."""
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
        if not ok or limit_problem(kin.names, q, L) or sig(q) < MIN_SIGMA_JOINT:
            continue
        if descend:
            ok2, _, s2, q2 = simulate(kin, R_cfg, q, *kin.fk(q), p_grasp, q_g)
            if not ok2 or s2 < MIN_SIGMA_JOINT:
                continue
        cost = float(np.max(np.abs(q - q0)))
        if best is None or cost < best[1]:
            best = (q, cost)
    if best is None:
        return None, f"no IK solution with sigma_min >= {MIN_SIGMA_JOINT} at hover{' and grasp' if descend else ''}"
    return best[0], f"largest joint move {math.degrees(best[1]):.0f} deg, sigma_min at hover {sig(best[0]):.3f}"


def find_tilt(kin, R_cfg, q0, p_now, q_now, p_hover, p_grasp, R_g, max_tilt, descend):
    """Smallest gripper tilt (5-deg steps, 12 lean directions) for which the straight line to the hover
    (and the descent) passes the model checks. -> (q_xyzw, R, tilt_deg, min_sigma) or None."""
    for tilt in np.arange(5.0, max_tilt + 1e-6, 5.0):
        best = None
        for az in range(0, 360, 30):
            axis = np.array([math.cos(math.radians(az)), math.sin(math.radians(az)), 0.0])
            K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            a = math.radians(tilt)
            Rt = (np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K) @ R_g
            qt = rot_to_quat(Rt)
            ok, _, sig, q_h = simulate(kin, R_cfg, q0, p_now, q_now, p_hover, qt)
            if ok and descend:
                ok, _, sig2, _ = simulate(kin, R_cfg, q_h, *kin.fk(q_h), p_grasp, qt)
                sig = min(sig, sig2)
            if ok and (best is None or sig > best[3]):
                best = (qt, Rt, float(tilt), sig)
        if best:
            return best
    return None


def joint_move(q_target, names):
    """Velocity-limited joint-space move with heal/heal_init.py's tested mover. -> True if reached."""
    from heal import heal_init as HI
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
