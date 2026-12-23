#!/usr/bin/env python3
"""
franka_then_heal_point.py - send the Franka to a pose, then send HEAL to the SAME physical point
through the Franka -> HEAL transform. If the transform is right, the HEAL tool tip ends up exactly
where the Franka fingertip was.

    python3 franka_then_heal_point.py X Y Z QX QY QZ QW            # pose of --franka-tip in fr3_link0
    python3 franka_then_heal_point.py 0.3443 -0.4287 0.3223  0.6951 0.7184 0.0232 0.0139
    options: --tf config/heal_franka_transform_touch.yml   --heal-hover 0.03   --speed 0.02
             --franka-tip fr3_hand_tcp (default fr3_link8, what /NS_1/end_effector_pose publishes)

Sequence (each step waits for Enter, Ctrl+C stops the robot that is moving):
  0. checks BEFORE anything moves: reach, joint limits and singularities of BOTH paths are simulated
     on the robots' URDF models (same control law), and the plan is printed
  1. FRANKA: straight line (min-jerk) from where it is to the given pose
     -> P = Franka fingertip (fr3_hand_tcp) in fr3_link0, measured from its encoders
  2. FRANKA goes back to where it started (same line), so the arms are never at P together;
     HEAL does not start unless the Franka fingertip is > 15 cm from P
  3. HEAL: straight line to P_heal = T_franka_to_heal @ P (+ --heal-hover up), keeping its current
     tool orientation (only the position is tested). With --match-orientation HEAL also takes the
     Franka gripper's orientation: same approach direction (+Z of both tool frames) and same finger
     line (Franka fingers move along its Y, Robotiq fingers lie along its X).
  4. compare: where HEAL ended up vs P. Look at the real arm: the HEAL tip should be where the Franka
     fingertip was (put a small object/mark under the Franka fingertip in step 1 to see it).
  5. optional: HEAL goes back to its start

Uses utils/dls_velocity_commander.py unchanged. HEAL settings (adaptive damping, singularity stop,
slew limit, joint limits) come from heal_axis_move.py.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import math
import os
import sys
import threading
import time

import numpy as np
import PyKDL as kdl
import rclpy
import yaml
from kdl_parser_py.urdf import treeFromString
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from utils.dls_velocity_commander import (  # noqa: E402
    DLSVelocityCommander, normalize_quaternion, quaternion_log_error, quaternion_multiply)
import heal_axis_move as H  # noqa: E402   HEAL config + adaptive damping

DEFAULT_TF = os.path.join(HERE, "config", "franka_to_heal.yml")
FRANKA_URDF = os.path.join(HERE, "urdf", "fr3.urdf")
HEAL_URDF = os.path.join(WS, "addverb_ws", "src", "iitgn_robotics_lab_wd", "heal.urdf")

FRANKA = dict(
    name="Franka", base="fr3_link0", tip="fr3_hand_tcp",
    js="/NS_1/franka/joint_states", cmd="/NS_1/joint_velocity_controller/commands",
    desc="/NS_1/robot_description", joints=[f"fr3_joint{i}" for i in range(1, 8)],
    limits={"fr3_joint1": (-2.9007, 2.9007), "fr3_joint2": (-1.8361, 1.8361), "fr3_joint3": (-2.9007, 2.9007),
            "fr3_joint4": (-3.0770, -0.1169), "fr3_joint5": (-2.8763, 2.8763), "fr3_joint6": (0.4398, 4.6216),
            "fr3_joint7": (-3.0508, 3.0508)},
    shoulder=np.array([0.0, 0.0, 0.333]), max_reach=0.78, min_z=0.05,
    track_min=0.01, track_lag_s=0.25, sing_stop=0.01, adaptive=False, damping=0.05,
)
HEAL = dict(
    name="HEAL", base=H.BASE_LINK, tip=H.TIP_LINK, js=H.JOINT_STATE_TOPIC, cmd=H.CMD_TOPIC,
    desc=H.DESC_TOPIC, joints=H.JOINT_NAMES, limits=H.JOINT_LIMITS,
    shoulder=H.SHOULDER, max_reach=H.MAX_REACH, min_z=H.MIN_Z,
    track_min=H.MAX_TRACK_ERR, track_lag_s=H.TRACK_LAG_S, sing_stop=H.SING_STOP, adaptive=True, damping=H.LAMBDA_MAX,
)
JOINT_MARGIN = 0.05
KP_POS, KR_ORI = 2.0, 1.0
MAX_ORI_LAG = 0.10          # rad
SETTLE_HOLD, SETTLE_TIMEOUT = 0.3, 6.0
POS_TOL, ORI_TOL = 0.002, math.radians(1.0)
CLEARANCE = 0.15            # m  Franka fingertip must be this far from P before HEAL moves
MAX_MOVE = 0.60             # m  refuse longer moves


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


# ------------------------------------------------------------------ motion (custom_ds)
class LineMoveDS:
    """Straight line + orientation slerp, min-jerk timing, feedforward + feedback. Zero until start()."""

    def __init__(self, R, speed, ang_speed):
        self.R, self.speed, self.ang_speed = R, speed, ang_speed
        self.node = None
        self.latest_pose = None
        self.phase, self.reason = "idle", ""
        self.max_err = 0.0

    def start(self, p1, q1):
        self.p0 = self.latest_pose["position"].copy()
        self.q0 = self.latest_pose["orientation_xyzw"].copy()
        self.p1, self.q1 = np.array(p1, float), normalize_quaternion(np.array(q1, float))
        self.rv = quaternion_log_error(self.q1, self.q0)
        d, a = np.linalg.norm(self.p1 - self.p0), np.linalg.norm(self.rv)
        self.T = max(1.875 * d / self.speed, 1.875 * a / self.ang_speed, 1.0)
        self.track = max(self.R["track_min"], self.speed * self.R["track_lag_s"])
        self.t0, self._within, self.max_err = time.monotonic(), None, 0.0
        self.phase = "move"

    def __call__(self, pose):
        self.latest_pose = pose
        node, R = self.node, self.R
        q_now = node._get_q_chain() if node is not None else None
        sig = math.inf
        if q_now is not None and node.jac_solver is not None:
            J = H.jacobian_np(node, q_now)
            sig = H.sigma_min_of(J)
            if R["adaptive"]:
                node.damping = H.adaptive_lambda(sig)
        if self.phase not in ("move", "settle"):
            return np.zeros(6)
        if self.phase == "move" and sig < R["sing_stop"]:
            return self._abort(f"singularity (sigma_min {sig:.3f})")
        if q_now is not None:
            bad = limit_problem(node.chain_joint_names, q_now, R["limits"])
            if bad:
                return self._abort(f"joint limit: {bad}")

        p, q = pose["position"], pose["orientation_xyzw"]
        t = time.monotonic() - self.t0
        tau = min(max(t / self.T, 0.0), 1.0)
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / self.T
        p_d = self.p0 + s * (self.p1 - self.p0)
        q_d = normalize_quaternion(quaternion_multiply(quat_from_rotvec(s * self.rv), self.q0))
        e_p, e_o = p_d - p, quaternion_log_error(q_d, q)
        self.max_err = max(self.max_err, float(np.linalg.norm(e_p)))
        if self.phase == "move" and np.linalg.norm(e_p) > self.track:
            return self._abort(f"tracking error {np.linalg.norm(e_p) * 1000:.1f} mm")
        if self.phase == "move" and np.linalg.norm(e_o) > MAX_ORI_LAG:
            return self._abort(f"orientation lag {math.degrees(np.linalg.norm(e_o)):.1f} deg")

        if self.phase == "move" and t >= self.T:
            self.phase = "settle"
        if self.phase == "settle":
            if (np.linalg.norm(self.p1 - p) < POS_TOL
                    and np.linalg.norm(quaternion_log_error(self.q1, q)) < ORI_TOL):
                self._within = self._within or time.monotonic()
                if time.monotonic() - self._within >= SETTLE_HOLD:
                    self.phase = "done"
                    return np.zeros(6)
            else:
                self._within = None
            if t > self.T + SETTLE_TIMEOUT:
                return self._abort("did not settle at the goal")
        v = ds * (self.p1 - self.p0) + KP_POS * e_p
        w = ds * self.rv + KR_ORI * e_o
        return np.concatenate([v, w])

    def _abort(self, why):
        self.phase, self.reason = "abort", why
        return np.zeros(6)


class Arm:
    """One DLSVelocityCommander + executor thread, created only while that arm moves."""

    def __init__(self, R, tip, speed, ang_speed):
        self.R = R
        self.ds = LineMoveDS(R, speed, ang_speed)
        kw = dict(enable_output_slew=True, output_rel_step_limit=H.SLEW_STEP, softstart_sec=H.SOFTSTART_SEC,
                  ee_pose_topic=None) if R["name"] == "HEAL" else {}
        self.node = DLSVelocityCommander(
            robot_id=f"point_check_{R['name'].lower()}", base_link=R["base"], tip_link=tip,
            joint_names=R["joints"], target_pos=[0.0, 0.0, 0.0], target_quat=[0.0, 0.0, 0.0, 1.0],
            joint_state_topic=R["js"], velocity_command_topic=R["cmd"], robot_description_topic=R["desc"],
            custom_ds=self.ds, max_cartesian_vel=speed * 1.5 + 0.01, max_angular_vel=ang_speed * 1.5 + 0.02,
            dt=0.01, damping=R["damping"], **kw)
        self.ds.node = self.node
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()
        t0 = time.monotonic()
        while self.ds.latest_pose is None:
            if time.monotonic() - t0 > 15:
                raise RuntimeError(f"{R['name']}: no pose after 15 s (robot_description / joint_states?)")
            time.sleep(0.05)
        time.sleep(0.2)

    def pose(self):
        return self.ds.latest_pose["position"].copy(), self.ds.latest_pose["orientation_xyzw"].copy()

    def move(self, p1, q1, label):
        self.ds.start(p1, q1)
        print(f"  {self.R['name']}: {label} - {np.linalg.norm(self.ds.p1 - self.ds.p0) * 100:.1f} cm, "
              f"{math.degrees(np.linalg.norm(self.ds.rv)):.1f} deg, {self.ds.T:.1f} s ... (Ctrl+C stops)")
        try:
            while self.ds.phase in ("move", "settle"):
                time.sleep(0.02)
        except KeyboardInterrupt:
            self.ds.phase, self.ds.reason = "abort", "Ctrl+C"
        p, _ = self.pose()
        if self.ds.phase == "done":
            print(f"  {self.R['name']}: arrived, error {np.linalg.norm(self.ds.p1 - p) * 1000:.1f} mm "
                  f"(max tracking {self.ds.max_err * 1000:.1f} mm)")
            return True
        print(f"  {self.R['name']}: STOPPED - {self.ds.reason}")
        return False

    def close(self):
        self.ds.phase = "abort" if self.ds.phase != "done" else "done"
        self.node.publish_zero_velocity()
        time.sleep(0.6)
        self.ex.shutdown(timeout_sec=1.0)
        self.th.join(timeout=2.0)
        zero = Float64MultiArray()
        zero.data = [0.0] * len(self.R["joints"])
        self.node.pub.publish(zero)
        time.sleep(0.05)
        self.node.destroy_node()


def read_joint_states(topics, timeout=10.0):
    node = rclpy.create_node("point_check_reader")
    got = {}
    for k, t in topics.items():
        node.create_subscription(JointState, t, lambda m, k=k: got.__setitem__(k, m), 10)
    t0 = time.monotonic()
    while len(got) < len(topics) and time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    missing = [topics[k] for k in topics if k not in got]
    if missing:
        sys.exit(f"no joint states on {missing} (ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', 'unset')})")
    return got


def check_target(R, kin, q, p1, quat1, label):
    p0, quat0 = kin.fk(q)
    d = float(np.linalg.norm(p1 - p0))
    reach = float(np.linalg.norm(p1 - R["shoulder"]))
    print(f"  {R['name']} {label}: {np.round(p0, 4)} -> {np.round(p1, 4)}  ({d * 100:.1f} cm, "
          f"{reach:.3f} m from shoulder)")
    if p1[2] < R["min_z"]:
        return f"target z {p1[2]:.3f} < {R['min_z']} m"
    if reach > R["max_reach"]:
        return f"target {reach:.3f} m from the shoulder > {R['max_reach']} m"
    if d > MAX_MOVE:
        return f"move of {d:.2f} m is longer than {MAX_MOVE} m - bring the arm closer first"
    ok, why, sig, _ = simulate(kin, R, q, p0, quat0, p1, quat1)
    print(f"      path check: {'ok' if ok else 'FAIL - ' + why} (min sigma_min {sig:.3f})")
    return None if ok else why


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pose", nargs=7, type=float, metavar="V", help="X Y Z QX QY QZ QW of --franka-tip in fr3_link0")
    ap.add_argument("--franka-tip", default="fr3_link8", help="frame the given pose refers to (default fr3_link8)")
    ap.add_argument("--tf", default=DEFAULT_TF, help="yml with T_franka_to_heal, quaternion (w, x, y, z)")
    ap.add_argument("--heal-hover", type=float, default=0.0, help="send HEAL this far ABOVE the point (m)")
    ap.add_argument("--match-orientation", action="store_true",
                    help="HEAL also takes the Franka gripper's orientation (same approach direction and "
                         "finger line); default: HEAL keeps its own orientation, only position is tested")
    ap.add_argument("--speed", type=float, default=0.03, help="peak m/s for both arms (default 0.03)")
    ap.add_argument("--ang-speed", type=float, default=0.15, help="peak rad/s (default 0.15)")
    args = ap.parse_args()
    if not 0 < args.speed <= 0.08:
        sys.exit("--speed must be in (0, 0.08] m/s")

    T_fh = load_tf(args.tf)
    goal_p = np.array(args.pose[:3])
    goal_q = normalize_quaternion(np.array(args.pose[3:]))

    fk_f = Kin(FRANKA_URDF, FRANKA["base"], args.franka_tip)      # the commanded frame
    fk_f_tcp = Kin(FRANKA_URDF, FRANKA["base"], FRANKA["tip"])    # the physical fingertip
    tip_off = Kin(FRANKA_URDF, args.franka_tip, FRANKA["tip"])    # fixed: commanded frame -> fingertip
    off_p, off_q = tip_off.fk([]) if tip_off.n == 0 else (None, None)
    if off_p is None:
        sys.exit(f"--franka-tip {args.franka_tip} must be rigidly attached to {FRANKA['tip']}")
    fk_h = Kin(HEAL_URDF, HEAL["base"], HEAL["tip"])

    rclpy.init()
    try:
        js = read_joint_states({"f": FRANKA["js"], "h": HEAL["js"]})
        qf0, qh0 = fk_f.q_from(js["f"]), fk_h.q_from(js["h"])
        pf_start, qf_start = fk_f.fk(qf0)
        ph_start, qh_start = fk_h.fk(qh0)

        # predicted point P (Franka fingertip at the goal) and the HEAL target
        P_pred = goal_p + quat_to_rot(goal_q) @ off_p
        P_heal = (T_fh @ np.append(P_pred, 1))[:3] + np.array([0, 0, args.heal_hover])

        print(f"\ntransform: {args.tf}")
        print(f"  Franka base in HEAL frame: {np.round(T_fh[:3, 3], 4)}")
        print(f"\nP (Franka fingertip at the goal), predicted: {np.round(P_pred, 4)} in fr3_link0"
              f"  ->  {np.round(P_heal, 4)} in HEAL base_link" + (f" (+{args.heal_hover * 100:.0f} cm hover)"
                                                                  if args.heal_hover else ""))
        print("\nchecks (on the URDF models, nothing moves):")
        rot = math.degrees(np.linalg.norm(quaternion_log_error(goal_q, qf_start)))
        print(f"  Franka orientation change: {rot:.1f} deg")
        qh_goal, label = qh_start, "go (keeps its orientation)"
        if args.match_orientation:
            q_tcp_pred = normalize_quaternion(quaternion_multiply(goal_q, off_q))
            qh_goal, turn = heal_quat_matching(T_fh, q_tcp_pred, qh_start)
            label = f"go (matching the Franka gripper: wrist turns {math.degrees(turn):.1f} deg)"
        for why in (check_target(FRANKA, fk_f, qf0, goal_p, goal_q, "go"),
                    check_target(HEAL, fk_h, qh0, P_heal, qh_goal, label)):
            if why:
                sys.exit(f"\nrefusing: {why}")
        if np.linalg.norm(ph_start - P_pred_in_heal(T_fh, P_pred)) < CLEARANCE:
            sys.exit(f"\nrefusing: the HEAL tip is within {CLEARANCE * 100:.0f} cm of P - move HEAL away first")

        print("\nplan: 1) Franka -> pose   2) Franka back to its start   3) HEAL -> P   4) compare")
        if input("Press Enter to move the FRANKA, anything else to cancel: ").strip():
            return

        # ---- 1. Franka to the pose
        franka = Arm(FRANKA, args.franka_tip, args.speed, args.ang_speed)
        try:
            p_start_live, q_start_live = franka.pose()
            if not franka.move(goal_p, goal_q, "to the pose"):
                return
            time.sleep(0.5)
            js = read_joint_states({"f": FRANKA["js"]})
            P, Q_tcp = fk_f_tcp.fk(fk_f_tcp.q_from(js["f"]))
            P_heal = (T_fh @ np.append(P, 1))[:3] + np.array([0, 0, args.heal_hover])
            print(f"\n  P = Franka fingertip now: {np.round(P, 4)} in fr3_link0 -> HEAL target {np.round(P_heal, 4)}")
            input("  Look at / mark where the Franka fingertip is. Press Enter to send the Franka back: ")
            # ---- 2. Franka back
            if not franka.move(p_start_live, q_start_live, "back to its start"):
                return
        finally:
            franka.close()

        js = read_joint_states({"f": FRANKA["js"], "h": HEAL["js"]})
        pf_tcp, _ = fk_f_tcp.fk(fk_f_tcp.q_from(js["f"]))
        if np.linalg.norm(pf_tcp - P) < CLEARANCE:
            sys.exit(f"Franka fingertip is only {np.linalg.norm(pf_tcp - P) * 100:.1f} cm from P - not moving HEAL")
        qh0 = fk_h.q_from(js["h"])
        _, qh_now = fk_h.fk(qh0)
        qh_goal = qh_now
        if args.match_orientation:
            qh_goal, turn = heal_quat_matching(T_fh, Q_tcp, qh_now)
            print(f"  HEAL target orientation (matches the Franka gripper): {np.round(qh_goal, 4)} xyzw, "
                  f"wrist turn {math.degrees(turn):.1f} deg")
        why = check_target(HEAL, fk_h, qh0, P_heal, qh_goal, "go")
        if why:
            sys.exit(f"refusing HEAL: {why}")
        if input("\nPress Enter to move HEAL to the point, anything else to stop: ").strip():
            return

        # ---- 3. HEAL to the point
        heal = Arm(HEAL, HEAL["tip"], args.speed, args.ang_speed)
        try:
            h_start, hq_start = heal.pose()
            heal.move(P_heal, qh_goal, "to the point")
            time.sleep(0.5)
            ph, qh_end = heal.pose()
            e = ph - (T_fh @ np.append(P, 1))[:3]
            print(f"\n== result ==\n  HEAL tip {np.round(ph, 4)}  vs  P through the transform "
                  f"{np.round((T_fh @ np.append(P, 1))[:3], 4)}  (HEAL frame)")
            print(f"  HEAL is {np.linalg.norm(e[:2]) * 1000:.1f} mm sideways and {e[2] * 1000:+.1f} mm in height from "
                  f"the predicted point ({args.heal_hover * 1000:+.0f} mm hover asked).")
            if args.match_orientation:
                R_err = quat_to_rot(heal_quat_matching(T_fh, Q_tcp, qh_end)[0]).T @ quat_to_rot(qh_end)
                print(f"  orientation vs the Franka gripper (through the transform): "
                      f"{math.degrees(math.acos(max(-1, min(1, (np.trace(R_err) - 1) / 2)))):.1f} deg")
            print("  -> THE REAL TEST: is the HEAL tip physically where the Franka fingertip was?\n"
                  "     The offset you SEE (ruler) is the transform's error at this point.")
            if not input("\nPress Enter to send HEAL back to its start, anything else to leave it: ").strip():
                heal.move(h_start, hq_start, "back to its start")
        finally:
            heal.close()
    finally:
        rclpy.try_shutdown()


def P_pred_in_heal(T_fh, P):
    return (T_fh @ np.append(P, 1))[:3]


if __name__ == "__main__":
    main()
