"""HEAL settings and helpers shared by the heal_* scripts and the two-arm code.

Topics, joint limits, speed/lag limits, adaptive DLS damping, singularity and joint-limit checks.
Changing a number here changes it for every script that uses it.
"""
from __future__ import annotations

import argparse
import math

import numpy as np
import PyKDL as kdl

from utils.dls_velocity_commander import DLSVelocityCommander

# ------------------------------------------------------------------ robot config (same as heal_dls_ik.py)
JOINT_STATE_TOPIC = "/joint_states"
CMD_TOPIC = "/velocity_controller/commands"
DESC_TOPIC = "/robot_description"
BASE_LINK, TIP_LINK = "base_link", "rq_tool_tip"
JOINT_NAMES = [f"joint{i}" for i in range(1, 7)]

# joint limits from heal.urdf (rad)
JOINT_LIMITS = {
    "joint1": (-math.pi, math.pi),
    "joint2": (-0.75, 2.05),
    "joint3": (-1.0, 1.0),
    "joint4": (-math.pi, math.pi),
    "joint5": (-math.pi, math.pi),
    "joint6": (-math.pi, math.pi),
}

# output safety in the commander (same as lab_heal_franka.py)
SLEW_STEP = 0.02         # rad/s max change of each joint velocity per tick (dt = 0.01 s)
SOFTSTART_SEC = 0.5      # s

# ------------------------------------------------------------------ limits / gains
MAX_DIST = 0.30          # m     refuse longer moves
MIN_Z = 0.05             # m     refuse goals below this height (base frame)
SHOULDER = np.array([0.0, 0.0, 0.346])   # joint2 axis in base_link (heal.urdf)
MAX_REACH = 0.80         # m     refuse goals farther than this from the shoulder
                         #       (full stretch of rq_tool_tip is 0.885 m; near it the arm is singular)
JOINT_MARGIN = 0.05      # rad   stop if any joint gets this close to its limit
KP_POS = 2.0             # 1/s   position feedback
KR_ORI = 1.0             # 1/s   orientation feedback
# HEAL follows velocity commands with noticeable lag (aborted at 10 mm / ~3 cm/s with the Franka
# values), so it gets a looser limit than axis_move.py. Override with --max-lag.
MAX_TRACK_ERR = 0.03     # m     abort if the arm lags the reference by more than this ...
TRACK_LAG_S = 0.6        # s     ... or by more than speed * this (lag grows with speed)
SETTLE_HOLD = 0.3        # s     must stay within tol this long
SETTLE_TIMEOUT = 5.0     # s     after T
ANGULAR_SPEED = 0.10     # rad/s
# Adaptive DLS damping. A fixed 0.1 (heal_dls_ik.py) made the tool move at only 44-64% of the commanded
# speed (DLS scales each direction by s^2 / (s^2 + lambda^2) and HEAL's sigma_min is 0.05-0.13 on these
# paths); a fixed 0.03 drove straight into the wrist singularity. So: tiny damping when well-conditioned,
# rising to LAMBDA_MAX as sigma_min -> 0.
SING_EPS = 0.10          # sigma_min below which damping starts to rise
LAMBDA_MIN = 0.005       # damping far from singularities (numerical safety only)
LAMBDA_MAX = 0.10        # damping at the singularity
SING_STOP = 0.02         # abort the move / refuse the path if sigma_min drops below this
CHECK_STEP = 0.002       # m     path-check resolution

AXES = {"x": 0, "y": 1, "z": 2}


def parse_axis(s: str) -> np.ndarray:
    s = s.strip().lower()
    if s.startswith("neg_"):
        s = "-" + s[4:]
    sign = -1.0 if s.startswith("-") else 1.0
    name = s.lstrip("+-")
    if name not in AXES:
        raise argparse.ArgumentTypeError(f"axis must be one of +x -x +y -y +z -z, got '{s}'")
    u = np.zeros(3)
    u[AXES[name]] = sign
    return u


def quat_to_rot(q_xyzw: np.ndarray) -> np.ndarray:
    x, y, z, w = q_xyzw
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def joint_limit_problem(node: DLSVelocityCommander) -> str | None:
    """Return a message if any joint is within JOINT_MARGIN of its limit, else None."""
    q = node._get_q_chain()
    if q is None:
        return "no joint state"
    for name, val in zip(node.chain_joint_names, q):
        lo, hi = JOINT_LIMITS.get(name, (-math.inf, math.inf))
        if val < lo + JOINT_MARGIN or val > hi - JOINT_MARGIN:
            return f"{name} = {val:.3f} rad is within {JOINT_MARGIN} rad of its limit [{lo:.2f}, {hi:.2f}]"
    return None


def adaptive_lambda(sigma_min: float, lambda_max: float = LAMBDA_MAX) -> float:
    lam2 = LAMBDA_MIN ** 2
    if sigma_min < SING_EPS:
        lam2 += lambda_max ** 2 * (1.0 - (sigma_min / SING_EPS) ** 2)
    return math.sqrt(lam2)


def _jnt(q) -> kdl.JntArray:
    a = kdl.JntArray(len(q))
    for i, v in enumerate(q):
        a[i] = float(v)
    return a


def jacobian_np(node: DLSVelocityCommander, q) -> np.ndarray:
    jac = kdl.Jacobian(node.n_joints)
    node.jac_solver.JntToJac(_jnt(q), jac)
    return np.array([[jac[i, j] for j in range(node.n_joints)] for i in range(6)], dtype=float)


def fk_np(node: DLSVelocityCommander, q):
    f = kdl.Frame()
    node.fk_solver.JntToCart(_jnt(q), f)
    p = np.array([f.p.x(), f.p.y(), f.p.z()], dtype=float)
    quat = np.array(f.M.GetQuaternion(), dtype=float)
    return p, quat / np.linalg.norm(quat)


def sigma_min_of(J: np.ndarray) -> float:
    return float(np.linalg.svd(J, compute_uv=False).min())


def singularity_hint(node: DLSVelocityCommander, q) -> str:
    names = list(node.chain_joint_names)
    if "joint5" in names:
        q5 = float(q[names.index("joint5")])
        if abs(abs(q5) - math.pi / 2) < 0.25:
            return (f"wrist singularity: joint5 = {q5:.3f} rad is near +-pi/2. "
                    f"Move joint5 away from +-pi/2 in joint space (joint teleop) first.")
    return "near a singular configuration (arm stretched or axes aligned)"


def joint_limit_violation(node: DLSVelocityCommander, q) -> str | None:
    for name, val in zip(node.chain_joint_names, q):
        lo, hi = JOINT_LIMITS.get(name, (-math.inf, math.inf))
        if val < lo + JOINT_MARGIN or val > hi - JOINT_MARGIN:
            return f"{name} would reach {val:.3f} rad (limit [{lo:.2f}, {hi:.2f}])"
    return None
