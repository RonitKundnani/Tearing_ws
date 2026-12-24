#!/usr/bin/env python3
"""
franka_rotate.py - rotate the Franka FR3 tool about one axis WITHOUT moving its position.

    python3 franka/franka_rotate.py +x 20                 # +20 deg about fr3_link0 X, TCP stays where it is
    python3 franka/franka_rotate.py -x 10 --frame tool    # -10 deg about the tool's own X axis
    python3 franka/franka_rotate.py +z 45 --speed 0.15    # peak 0.15 rad/s
    python3 franka/franka_rotate.py +x 10 --tip fr3_link8 # hold the flange instead of the TCP

Franka counterpart of heal_rotate.py. Axis: +x -x +y -y +z -z. Angle in degrees (> 0); the sign of
the axis sets the direction (right-hand rule).

  --frame base  (default) the axis of fr3_link0, i.e. of the room / table
  --frame tool  the tool's own axis at the start. Rotating about the tool's own axis keeps that axis
                fixed in space, so both cases are a rotation about one fixed world axis n.
  --tip         frame that is held in place and rotated: fr3_hand_tcp (default, between the
                fingertips, 0.1034 m below the flange) or fr3_link8 (flange).

  start   p0, q0  = FK of the tip in fr3_link0 when you press Enter
  goal    q1      = Rot(n, angle) * q0,   position held at p0
  profile theta(t) = angle * s(tau),  s = 10 tau^3 - 15 tau^4 + 6 tau^5,  T = 1.875 angle / speed
  twist   w = n * dtheta/dt + Kr log(q_d(t) q^-1),   v = Kp (p0 - p)

Safety: adaptive DLS damping, stop if sigma_min gets too small, joint-limit guard (FR3 limits from
the URDF), the whole rotation simulated on the KDL model before moving (refused with the safe
angle if it fails; --skip-check to skip), abort if the TCP drifts or the orientation lags too far.
CSV log in logs/.

Uses utils/dls_velocity_commander.py unchanged.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import threading
import time
from datetime import datetime

import numpy as np
import PyKDL as kdl
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from utils.dls_velocity_commander import (  # noqa: E402
    DLSVelocityCommander, quaternion_log_error, quaternion_multiply, normalize_quaternion)

# ------------------------------------------------------------------ robot config (same as axis_move.py)
ROBOT_NS = "/NS_1"
JOINT_STATE_TOPIC = ROBOT_NS + "/franka/joint_states"
CMD_TOPIC = ROBOT_NS + "/joint_velocity_controller/commands"
DESC_TOPIC = ROBOT_NS + "/robot_description"
BASE_LINK = "fr3_link0"
DEFAULT_TIP = "fr3_hand_tcp"
JOINT_NAMES = [f"fr3_joint{i}" for i in range(1, 8)]

# FR3 joint limits (rad), from the franka_description URDF (urdf/fr3.urdf)
JOINT_LIMITS = {
    "fr3_joint1": (-2.9007, 2.9007),
    "fr3_joint2": (-1.8361, 1.8361),
    "fr3_joint3": (-2.9007, 2.9007),
    "fr3_joint4": (-3.0770, -0.1169),
    "fr3_joint5": (-2.8763, 2.8763),
    "fr3_joint6": (0.4398, 4.6216),
    "fr3_joint7": (-3.0508, 3.0508),
}

# ------------------------------------------------------------------ limits / gains
MAX_ANGLE_DEG = 90.0     # refuse bigger rotations in one go
DEFAULT_SPEED = 0.10     # rad/s peak angular speed (~5.7 deg/s)
MAX_SPEED = 0.30         # rad/s
JOINT_MARGIN = 0.05      # rad   stop if a joint gets this close to its limit
KP_POS = 2.0             # 1/s   holds the tip at p0
KR_ORI = 1.0             # 1/s   orientation feedback
MAX_POS_DRIFT = 0.010    # m     abort if the tip drifts more than this from p0
MAX_ORI_LAG = 0.05       # rad   abort if orientation lags the reference by more than this ...
ORI_LAG_S = 0.3          # s     ... or by more than speed * this
POS_TOL = 0.002          # m     settle: tip within this of p0
SETTLE_HOLD = 0.3        # s
SETTLE_TIMEOUT = 5.0     # s     after T
# adaptive DLS damping (7-DOF arm: singular configurations are rarer than on HEAL, same law)
SING_EPS = 0.05          # sigma_min below which damping starts to rise
LAMBDA_MIN = 0.01
LAMBDA_MAX = 0.08
SING_STOP = 0.01         # abort / refuse if sigma_min drops below this
CHECK_STEP = math.radians(0.5)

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


def quat_to_rot(q_xyzw):
    x, y, z, w = q_xyzw
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quat_to_rpy(q) -> np.ndarray:
    R = quat_to_rot(q)
    return np.array([math.atan2(R[2, 1], R[2, 2]),
                     math.asin(max(-1.0, min(1.0, -R[2, 0]))),
                     math.atan2(R[1, 0], R[0, 0])])


def quat_from_axis_angle(n, ang):
    s = math.sin(ang / 2.0)
    return np.array([n[0] * s, n[1] * s, n[2] * s, math.cos(ang / 2.0)], dtype=float)


def rot_about(n, ang, q0):
    """Rotate orientation q0 by ang about the world axis n."""
    return normalize_quaternion(quaternion_multiply(quat_from_axis_angle(n, ang), q0))


def adaptive_lambda(sigma_min, lambda_max=LAMBDA_MAX):
    lam2 = LAMBDA_MIN ** 2
    if sigma_min < SING_EPS:
        lam2 += lambda_max ** 2 * (1.0 - (sigma_min / SING_EPS) ** 2)
    return math.sqrt(lam2)


def _jnt(q):
    a = kdl.JntArray(len(q))
    for i, v in enumerate(q):
        a[i] = float(v)
    return a


def jacobian_np(node, q):
    jac = kdl.Jacobian(node.n_joints)
    node.jac_solver.JntToJac(_jnt(q), jac)
    return np.array([[jac[i, j] for j in range(node.n_joints)] for i in range(6)], dtype=float)


def fk_np(node, q):
    f = kdl.Frame()
    node.fk_solver.JntToCart(_jnt(q), f)
    quat = np.array(f.M.GetQuaternion(), dtype=float)
    return np.array([f.p.x(), f.p.y(), f.p.z()], dtype=float), quat / np.linalg.norm(quat)


def sigma_min_of(J):
    return float(np.linalg.svd(J, compute_uv=False).min())


def joint_limit_violation(node, q):
    for name, val in zip(node.chain_joint_names, q):
        lo, hi = JOINT_LIMITS.get(name, (-math.inf, math.inf))
        if val < lo + JOINT_MARGIN or val > hi - JOINT_MARGIN:
            return f"{name} = {val:.3f} rad, limit [{lo:.2f}, {hi:.2f}]"
    return None


def joint_limit_problem(node):
    q = node._get_q_chain()
    return "no joint state" if q is None else joint_limit_violation(node, q)


def simulate_rotation(node, q_start, p0, quat0, n, angle, lambda_max=LAMBDA_MAX):
    """Follow the rotation on the KDL model. Returns (safe_angle, reason or None, min_sigma)."""
    q = np.array(q_start, dtype=float)
    steps = max(1, int(math.ceil(angle / CHECK_STEP)))
    min_sigma, safe = math.inf, 0.0
    for k in range(1, steps + 1):
        a = min(k * CHECK_STEP, angle)
        q_t = rot_about(n, a, quat0)
        for _ in range(40):
            p, quat = fk_np(node, q)
            e = np.concatenate([p0 - p, quaternion_log_error(q_t, quat)])
            if np.linalg.norm(e[:3]) < 2e-4 and np.linalg.norm(e[3:]) < 2e-3:
                break
            J = jacobian_np(node, q)
            lam = adaptive_lambda(sigma_min_of(J), lambda_max)
            dq = J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(6), e)
            m = float(np.max(np.abs(dq)))
            if m > 0.1:
                dq *= 0.1 / m
            q = q + dq
        sig = sigma_min_of(jacobian_np(node, q))
        min_sigma = min(min_sigma, sig)
        deg = math.degrees(a)
        if sig < SING_STOP:
            return safe, f"sigma_min {sig:.3f} at {deg:.1f} deg (singular configuration)", min_sigma
        bad = joint_limit_violation(node, q)
        if bad:
            return safe, f"{bad} at {deg:.1f} deg", min_sigma
        p, quat = fk_np(node, q)
        if np.linalg.norm(p0 - p) > 2e-3 or np.linalg.norm(quaternion_log_error(q_t, quat)) > 0.02:
            return safe, f"cannot hold the tip in place at {deg:.1f} deg (out of reach / singular)", min_sigma
        safe = a
    return safe, None, min_sigma


class RotateDS:
    """custom_ds for DLSVelocityCommander. Zero twist until start()."""

    LOG_HEADER = (["t", "phase", "theta_d_deg", "ori_err_deg", "pos_err_mm"]
                  + [f"p_{a}" for a in "xyz"] + [f"wcmd_{a}" for a in "xyz"] + [f"vcmd_{a}" for a in "xyz"]
                  + [f"q{i}" for i in range(1, 8)] + [f"qdot_cmd{i}" for i in range(1, 8)]
                  + [f"qdot_meas{i}" for i in range(1, 8)] + ["sigma_min", "lambda"])

    def __init__(self, angle, speed, tol, lambda_max=LAMBDA_MAX):
        self.angle, self.speed, self.tol = angle, speed, tol
        self.T = 1.875 * angle / speed
        self.lag_limit = max(MAX_ORI_LAG, speed * ORI_LAG_S)
        self.lambda_max = lambda_max
        self.node = None
        self.joint_check = None
        self.latest_pose = None
        self.phase, self.abort_reason = "idle", ""
        self.p0 = self.q0 = self.q1 = self.n = self.t0 = None
        self.sigma_min = self.lam = float("nan")
        self.max_ori_lag = self.max_pos_err = 0.0
        self._within_since = None
        self.log_rows = []

    def start(self, p0, q0, n):
        self.p0, self.q0, self.n = p0.copy(), q0.copy(), n.copy()
        self.q1 = rot_about(n, self.angle, q0)
        self.t0 = time.monotonic()
        self.phase = "move"

    def reference(self, t):
        tau = min(max(t / self.T, 0.0), 1.0)
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / self.T
        return self.angle * s, self.angle * ds

    def __call__(self, pose):
        self.latest_pose = pose
        node = self.node
        q_now = node._get_q_chain() if node is not None else None
        if q_now is not None and node.jac_solver is not None:
            self.sigma_min = sigma_min_of(jacobian_np(node, q_now))
            self.lam = adaptive_lambda(self.sigma_min, self.lambda_max)
            node.damping = self.lam            # commander reads it right after this call

        if self.phase not in ("move", "settle"):
            return np.zeros(6)
        if self.phase == "move" and self.sigma_min < SING_STOP:
            self.phase, self.abort_reason = "abort", f"singularity: sigma_min {self.sigma_min:.3f}"
            return np.zeros(6)
        if self.joint_check is not None:
            reason = self.joint_check()
            if reason:
                self.phase, self.abort_reason = "abort", f"joint limit: {reason}"
                return np.zeros(6)

        p, q = pose["position"], pose["orientation_xyzw"]
        t = time.monotonic() - self.t0
        th, dth = self.reference(t)
        q_d = rot_about(self.n, th, self.q0)
        e_ori = quaternion_log_error(q_d, q)
        lag = float(np.linalg.norm(e_ori))
        pos_err = float(np.linalg.norm(self.p0 - p))
        self.max_ori_lag = max(self.max_ori_lag, lag)
        self.max_pos_err = max(self.max_pos_err, pos_err)

        if self.phase == "move" and lag > self.lag_limit:
            self.phase, self.abort_reason = "abort", f"orientation lagging by {math.degrees(lag):.1f} deg"
            return np.zeros(6)
        if pos_err > MAX_POS_DRIFT:
            self.phase, self.abort_reason = "abort", f"tip drifted {pos_err * 1000:.1f} mm from its start"
            return np.zeros(6)

        w = self.n * dth + KR_ORI * e_ori
        v = KP_POS * (self.p0 - p)
        self._log(t, th, lag, pos_err, p, w, v, q_now)

        if self.phase == "move" and t >= self.T:
            self.phase = "settle"
        if self.phase == "settle":
            goal_err = float(np.linalg.norm(quaternion_log_error(self.q1, q)))
            if goal_err < self.tol and pos_err < POS_TOL:
                self._within_since = self._within_since or time.monotonic()
                if time.monotonic() - self._within_since >= SETTLE_HOLD:
                    self.phase = "done"
                    return np.zeros(6)
            else:
                self._within_since = None
            if t > self.T + SETTLE_TIMEOUT:
                self.phase, self.abort_reason = "abort", "did not settle at the goal orientation"
                return np.zeros(6)
        return np.concatenate([v, w])

    def _log(self, t, th, lag, pos_err, p, w, v, q_now):
        node = self.node
        nan7 = [float("nan")] * 7
        cmd = getattr(node, "_last_cmd", None) if node is not None else None
        meas = node._get_measured_qdot_cmd() if node is not None else None
        self.log_rows.append(
            [round(t, 4), self.phase, math.degrees(th), math.degrees(lag), pos_err * 1000]
            + list(p) + list(w) + list(v)
            + (list(q_now) if q_now is not None else nan7)
            + (list(cmd) if cmd is not None else nan7)
            + (list(meas) if meas is not None else nan7)
            + [self.sigma_min, self.lam])

    def write_log(self, path):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(self.LOG_HEADER)
            wr.writerows(self.log_rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("axis", type=parse_axis, help="+x -x +y -y +z -z")
    ap.add_argument("angle", type=float, help="angle in degrees (> 0)")
    ap.add_argument("--frame", choices=["base", "tool"], default="base",
                    help="rotate about a fr3_link0 axis (default) or the tool's own axis")
    ap.add_argument("--tip", default=DEFAULT_TIP, help=f"frame held in place (default {DEFAULT_TIP}; or fr3_link8)")
    ap.add_argument("--speed", type=float, default=DEFAULT_SPEED, help=f"peak rad/s (default {DEFAULT_SPEED})")
    ap.add_argument("--tol", type=float, default=0.5, help="final orientation tolerance in deg (default 0.5)")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    ap.add_argument("--joint-topic", default=JOINT_STATE_TOPIC)
    ap.add_argument("--lambda-max", type=float, default=LAMBDA_MAX)
    ap.add_argument("--skip-check", action="store_true", help="do not simulate the rotation first")
    ap.add_argument("--log", default=None, help="CSV log path (default logs/franka_rotate_<time>.csv)")
    ap.add_argument("--no-log", action="store_true")
    argv = [("neg_" + a[1]) if a.lower() in ("-x", "-y", "-z") else a for a in sys.argv[1:]]
    args = ap.parse_args(argv)

    if not (0.0 < args.angle <= MAX_ANGLE_DEG):
        sys.exit(f"angle must be in (0, {MAX_ANGLE_DEG}] deg - use the axis sign for direction")
    if not (0.0 < args.speed <= MAX_SPEED):
        sys.exit(f"speed must be in (0, {MAX_SPEED}] rad/s")
    angle = math.radians(args.angle)

    ds = RotateDS(angle, args.speed, math.radians(args.tol), args.lambda_max)
    log_path = None if args.no_log else (
        args.log or os.path.join(PROJECT_ROOT, "logs", f"franka_rotate_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"))

    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DLSVelocityCommander(
        robot_id="franka_rotate",
        base_link=BASE_LINK, tip_link=args.tip, joint_names=JOINT_NAMES,
        target_pos=[0.0, 0.0, 0.0], target_quat=[0.0, 0.0, 0.0, 1.0],   # unused: custom_ds drives
        joint_state_topic=args.joint_topic, velocity_command_topic=CMD_TOPIC,
        robot_description_topic=DESC_TOPIC,
        custom_ds=ds,
        max_cartesian_vel=0.03,                       # only the hold-position feedback
        max_angular_vel=args.speed * 1.5 + 0.02,
        dt=0.01, damping=LAMBDA_MAX,                  # overwritten every tick (adaptive)
    )
    ds.node = node
    ds.joint_check = lambda: joint_limit_problem(node)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        t_wait = time.monotonic()
        while ds.latest_pose is None:
            if time.monotonic() - t_wait > 15.0:
                sys.exit(f"no pose after 15 s - check {DESC_TOPIC}, {args.joint_topic} and that "
                         f"'{args.tip}' is in the robot description")
            time.sleep(0.05)
        time.sleep(0.2)

        p0 = ds.latest_pose["position"].copy()
        q0 = ds.latest_pose["orientation_xyzw"].copy()
        n = args.axis if args.frame == "base" else quat_to_rot(q0) @ args.axis
        n = n / np.linalg.norm(n)
        q1 = rot_about(n, angle, q0)
        q_now = node._get_q_chain()
        sig0 = sigma_min_of(jacobian_np(node, q_now))

        print(f"\n  joints   {np.round(q_now, 3)}")
        print(f"  position {np.round(p0, 4)}  ({args.tip} in {BASE_LINK}) - held fixed")
        print(f"  quat now {np.round(q0, 4)}  rpy {np.round(np.degrees(quat_to_rpy(q0)), 1)} deg")
        print(f"  quat end {np.round(q1, 4)}  rpy {np.round(np.degrees(quat_to_rpy(q1)), 1)} deg")
        print(f"  rotate   {args.angle:.1f} deg about {np.round(n, 3)} in {BASE_LINK} "
              f"({args.frame} axis), {ds.T:.1f} s, peak {args.speed:.2f} rad/s")
        print(f"  sigma_min now {sig0:.3f} (damping rises below {SING_EPS}, stop below {SING_STOP})")

        problem = joint_limit_problem(node)
        if problem:
            sys.exit(f"refusing to start: {problem} (too close to the limit)")
        if sig0 < SING_STOP:
            sys.exit(f"refusing to start: sigma_min {sig0:.3f} (singular configuration)")

        if args.skip_check:
            print("  rotation check: SKIPPED\n")
        else:
            safe, reason, min_sig = simulate_rotation(node, q_now, p0, q0, n, angle, args.lambda_max)
            if reason is not None:
                sys.exit(f"  rotation check: only {math.degrees(safe):.1f} of {args.angle:.1f} deg is safe - {reason}\n"
                         f"refusing. Use an angle <= {max(math.degrees(safe) - 2.0, 0):.1f} deg, "
                         f"the other direction, or --skip-check.")
            print(f"  rotation check: ok (min sigma_min {min_sig:.3f})\n")

        if not args.yes and input("Press Enter to rotate, anything else to cancel: ").strip():
            print("cancelled")
            return

        ds.start(p0, q0, n)
        while ds.phase in ("move", "settle"):
            time.sleep(0.02)

        p, q = ds.latest_pose["position"], ds.latest_pose["orientation_xyzw"]
        turned = math.degrees(np.dot(quaternion_log_error(q, q0), n))
        if ds.phase == "done":
            print(f"done: rotated {turned:.2f} deg, orientation error "
                  f"{math.degrees(np.linalg.norm(quaternion_log_error(q1, q))):.2f} deg, "
                  f"tip moved {np.linalg.norm(p - p0) * 1000:.2f} mm "
                  f"(max {ds.max_pos_err * 1000:.2f} mm, max lag {math.degrees(ds.max_ori_lag):.1f} deg)")
        else:
            print(f"ABORTED: {ds.abort_reason} (rotated {turned:.2f} deg, tip moved "
                  f"{np.linalg.norm(p - p0) * 1000:.2f} mm)")
        print(f"  final quat {np.round(q, 4)}")
    except KeyboardInterrupt:
        ds.phase = "abort"
        print("\ninterrupted - stopping")
    finally:
        ds.phase = "done" if ds.phase == "done" else "abort"
        if log_path and ds.log_rows:
            try:
                ds.write_log(log_path)
                print(f"log: {log_path} ({len(ds.log_rows)} rows)")
            except OSError as e:
                print(f"could not write log {log_path}: {e}")
        node.publish_zero_velocity()
        time.sleep(0.3)
        # stop the spin thread BEFORE destroying the node (else rclpy aborts: "terminate called ...")
        executor.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=2.0)
        zero = Float64MultiArray()
        zero.data = [0.0] * len(JOINT_NAMES)
        node.pub.publish(zero)
        time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
