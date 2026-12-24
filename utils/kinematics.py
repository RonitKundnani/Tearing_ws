"""Rotation math, transforms, and URDF kinematics used to check a move before the robot moves."""
from __future__ import annotations

import contextlib
import io
import math

import numpy as np
import PyKDL as kdl
import yaml
from kdl_parser_py.urdf import treeFromString

from utils import heal_common as H   # adaptive damping
from utils.dls_velocity_commander import normalize_quaternion, quaternion_log_error, quaternion_multiply

JOINT_MARGIN = 0.05


# ------------------------------------------------------------------ small math
def quat_from_rotvec(r):
    a = float(np.linalg.norm(r))
    if a < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    s = math.sin(a / 2) / a
    return np.array([r[0] * s, r[1] * s, r[2] * s, math.cos(a / 2)])


def quat_to_rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R):
    """Rotation matrix -> quaternion xyzw (Shepperd: also correct near 180 deg, where w ~ 0)."""
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = 2.0 * math.sqrt(t + 1.0)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + R[i, i] - R[j, j] - R[k, k]))
        q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
    q = normalize_quaternion(np.array(q))
    return q if q[3] >= 0 else -q


def heal_quat_matching(T_fh, q_franka_tcp, q_heal_now):
    """
    HEAL rq_tool_tip orientation that physically matches the Franka gripper (fr3_hand_tcp):
      same approach direction (both +Z out of the gripper) and the same finger-closing line
      (Franka fingers move along its Y, Robotiq fingers sit along its X -> HEAL X = Franka Y).
    A parallel gripper is the same after 180 deg about Z, so the variant closer to HEAL's current
    orientation is returned (smaller wrist turn).
    """
    R = T_fh[:3, :3] @ quat_to_rot(q_franka_tcp)
    best = None
    for sgn in (1.0, -1.0):
        Rz = np.array([[0.0, -sgn, 0.0], [sgn, 0.0, 0.0], [0.0, 0.0, 1.0]])   # +-90 deg about Z
        q = rot_to_quat(R @ Rz)
        ang = float(np.linalg.norm(quaternion_log_error(q, q_heal_now)))
        if best is None or ang < best[1]:
            best = (q, ang)
    return best


def load_tf(path):
    """T_franka_to_heal (4x4) from a yml with position + quaternion (w, x, y, z)."""
    with open(path) as f:
        d = yaml.safe_load(f)
    blk = d["T_franka_to_heal"]
    if "matrix" in blk:
        return np.array(blk["matrix"], dtype=float)
    w, x, y, z = blk["quaternion"]
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(normalize_quaternion(np.array([x, y, z, w], dtype=float)))
    T[:3, 3] = blk["position"]
    return T


# ------------------------------------------------------------------ URDF kinematics (for checks)
class Kin:
    def __init__(self, urdf, base, tip):
        with open(urdf) as f:
            text = f.read()
        with contextlib.redirect_stderr(io.StringIO()), contextlib.redirect_stdout(io.StringIO()):
            ok, self.tree = treeFromString(text)
        self.chain = self.tree.getChain(base, tip)
        self.names = [self.chain.getSegment(i).getJoint().getName() for i in range(self.chain.getNrOfSegments())
                      if self.chain.getSegment(i).getJoint().getType() != kdl.Joint.Fixed]
        self.n = len(self.names)
        self.fks = kdl.ChainFkSolverPos_recursive(self.chain)
        self.jacs = kdl.ChainJntToJacSolver(self.chain)

    def q_from(self, js):
        d = dict(zip(js.name, js.position))
        return np.array([d[n] for n in self.names])

    def _j(self, q):
        a = kdl.JntArray(self.n)
        for i, v in enumerate(q):
            a[i] = float(v)
        return a

    def fk(self, q):
        f = kdl.Frame()
        self.fks.JntToCart(self._j(q), f)
        qq = np.array(f.M.GetQuaternion())
        return np.array([f.p.x(), f.p.y(), f.p.z()]), qq / np.linalg.norm(qq)

    def jac(self, q):
        J = kdl.Jacobian(self.n)
        self.jacs.JntToJac(self._j(q), J)
        return np.array([[J[i, j] for j in range(self.n)] for i in range(6)])


def limit_problem(names, q, limits):
    for n, v in zip(names, q):
        lo, hi = limits.get(n, (-math.inf, math.inf))
        if v < lo + JOINT_MARGIN or v > hi - JOINT_MARGIN:
            return f"{n} = {v:.3f} rad, limit [{lo:.2f}, {hi:.2f}]"
    return None


def simulate(kin, R, q0, p0, quat0, p1, quat1):
    """Follow the straight line on the model with the same DLS law. -> (ok, reason, min_sigma, q_end)."""
    q = np.array(q0, dtype=float)
    rv = quaternion_log_error(quat1, quat0)
    n = max(1, int(math.ceil(max(np.linalg.norm(p1 - p0) / 0.002, np.linalg.norm(rv) / math.radians(0.5)))))
    min_sig = math.inf
    for k in range(1, n + 1):
        s = k / n
        pt, qt = p0 + s * (p1 - p0), normalize_quaternion(quaternion_multiply(quat_from_rotvec(s * rv), quat0))
        for _ in range(40):
            p, qc = kin.fk(q)
            e = np.concatenate([pt - p, quaternion_log_error(qt, qc)])
            if np.linalg.norm(e[:3]) < 2e-4 and np.linalg.norm(e[3:]) < 2e-3:
                break
            J = kin.jac(q)
            sig = float(np.linalg.svd(J, compute_uv=False).min())
            lam = H.adaptive_lambda(sig) if R["adaptive"] else R["damping"]
            dq = J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(6), e)
            m = float(np.max(np.abs(dq)))
            q = q + (dq * 0.1 / m if m > 0.1 else dq)
        sig = float(np.linalg.svd(kin.jac(q), compute_uv=False).min())
        min_sig = min(min_sig, sig)
        where = f"at {s * 100:.0f}% of the path"
        if sig < R["sing_stop"]:
            return False, f"singular (sigma_min {sig:.3f}) {where}", min_sig, q
        bad = limit_problem(kin.names, q, R["limits"])
        if bad:
            return False, f"joint limit: {bad} {where}", min_sig, q
        p, qc = kin.fk(q)
        if np.linalg.norm(pt - p) > 3e-3 or np.linalg.norm(quaternion_log_error(qt, qc)) > 0.03:
            return False, f"cannot follow the line {where} (out of reach)", min_sig, q
    return True, None, min_sig, q
