#!/usr/bin/env python3
"""
heal_rotate.py - rotate the HEAL tool (rq_tool_tip) about one axis WITHOUT moving its position.

    python3 heal/heal_rotate.py +x 20                 # +20 deg about base_link X, tip stays where it is
    python3 heal/heal_rotate.py -x 10 --frame tool    # -10 deg about the tool's own X axis
    python3 heal/heal_rotate.py +z 45 --speed 0.05    # peak 0.05 rad/s

Axis: +x -x +y -y +z -z.  Angle in degrees (> 0); the sign of the axis sets the direction
(right-hand rule: thumb along the axis, fingers curl in the positive direction).

  --frame base  (default) the axis of base_link, i.e. of the room / table
  --frame tool  the tool's own axis at the start (the red/green/blue arrows of rq_tool_tip in
                RViz or heal_frames_viz). Rotating about the tool's own axis keeps that axis
                fixed in space, so both cases are a rotation about one fixed world axis n:

  start   p0, q0  = FK of rq_tool_tip in base_link when you press Enter
  goal    q1      = Rot(n, angle) * q0,   position held at p0
  profile theta(t) = angle * s(tau),  s = 10 tau^3 - 15 tau^4 + 6 tau^5,  T = 1.875 angle / speed
  twist   w = n * dtheta/dt + Kr log(q_d(t) q^-1),   v = Kp (p0 - p)

Safety (same as heal_axis_move.py): adaptive DLS damping, stop near the wrist singularity
(joint5 = +-pi/2), joint-limit guard, the whole rotation simulated on the KDL model before moving
(refused with the safe angle if it fails; --skip-check to skip), output slew limit + soft start,
abort if the tip drifts or the orientation lags too far behind. CSV log in logs/.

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
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from utils.dls_velocity_commander import (  # noqa: E402
    DLSVelocityCommander, quaternion_log_error, quaternion_multiply, normalize_quaternion)
from utils.heal_common import (  # noqa: E402  (shared HEAL config + helpers)
    JOINT_STATE_TOPIC, CMD_TOPIC, DESC_TOPIC, BASE_LINK, TIP_LINK, JOINT_NAMES,
    SLEW_STEP, SOFTSTART_SEC, LAMBDA_MAX, SING_EPS, SING_STOP,
    parse_axis, quat_to_rot, joint_limit_problem, adaptive_lambda, jacobian_np, fk_np,
    sigma_min_of, singularity_hint, joint_limit_violation)

# ------------------------------------------------------------------ limits / gains
MAX_ANGLE_DEG = 90.0     # refuse bigger rotations in one go
DEFAULT_SPEED = 0.10     # rad/s peak angular speed (~5.7 deg/s)
MAX_SPEED = 0.30         # rad/s
KP_POS = 2.0             # 1/s   holds the tip at p0
KR_ORI = 1.0             # 1/s   orientation feedback
MAX_POS_DRIFT = 0.015    # m     abort if the tip drifts more than this from p0
MAX_ORI_LAG = 0.08       # rad   abort if orientation lags the reference by more than this ...
ORI_LAG_S = 0.6          # s     ... or by more than speed * this
POS_TOL = 0.002          # m     settle: tip within this of p0
SETTLE_HOLD = 0.3        # s
SETTLE_TIMEOUT = 5.0     # s     after T
CHECK_STEP = math.radians(0.5)   # path-check resolution


def quat_from_axis_angle(n: np.ndarray, ang: float) -> np.ndarray:
    s = math.sin(ang / 2.0)
    return np.array([n[0] * s, n[1] * s, n[2] * s, math.cos(ang / 2.0)], dtype=float)


def rot_about(n, ang, q0):
    """Rotate orientation q0 by ang about the world axis n."""
    return normalize_quaternion(quaternion_multiply(quat_from_axis_angle(n, ang), q0))


def quat_to_rpy(q) -> np.ndarray:
    R = quat_to_rot(q)
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])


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
            return safe, f"sigma_min {sig:.3f} at {deg:.1f} deg - {singularity_hint(node, q)}", min_sigma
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
                  + [f"q{i}" for i in range(1, 7)] + [f"qdot_cmd{i}" for i in range(1, 7)]
                  + [f"qdot_meas{i}" for i in range(1, 7)] + ["sigma_min", "lambda"])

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
            self.phase = "abort"
            self.abort_reason = f"singularity: sigma_min {self.sigma_min:.3f} - {singularity_hint(node, q_now)}"
            return np.zeros(6)
        if self.joint_check is not None:
            reason = self.joint_check()
            if reason:
                self.phase, self.abort_reason = "abort", reason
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
        nan6 = [float("nan")] * 6
        cmd = node._last_cmd if node is not None else None
        meas = node._get_measured_qdot_cmd() if node is not None else None
        self.log_rows.append(
            [round(t, 4), self.phase, math.degrees(th), math.degrees(lag), pos_err * 1000]
            + list(p) + list(w) + list(v)
            + (list(q_now) if q_now is not None else nan6)
            + (list(cmd) if cmd is not None else nan6)
            + (list(meas) if meas is not None else nan6)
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
                    help="rotate about a base_link axis (default) or the tool's own axis")
    ap.add_argument("--speed", type=float, default=DEFAULT_SPEED, help=f"peak rad/s (default {DEFAULT_SPEED})")
    ap.add_argument("--tol", type=float, default=0.5, help="final orientation tolerance in deg (default 0.5)")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    ap.add_argument("--joint-topic", default=JOINT_STATE_TOPIC)
    ap.add_argument("--lambda-max", type=float, default=LAMBDA_MAX)
    ap.add_argument("--skip-check", action="store_true", help="do not simulate the rotation first")
    ap.add_argument("--log", default=None, help="CSV log path (default logs/heal_rotate_<time>.csv)")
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
        args.log or os.path.join(PROJECT_ROOT, "logs", f"heal_rotate_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"))

    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DLSVelocityCommander(
        robot_id="heal_rotate",
        base_link=BASE_LINK, tip_link=TIP_LINK, joint_names=JOINT_NAMES,
        target_pos=[0.0, 0.0, 0.0], target_quat=[0.0, 0.0, 0.0, 1.0],   # unused: custom_ds drives
        joint_state_topic=args.joint_topic, velocity_command_topic=CMD_TOPIC,
        robot_description_topic=DESC_TOPIC, ee_pose_topic=None,
        custom_ds=ds,
        max_cartesian_vel=0.03,                       # only the hold-position feedback
        max_angular_vel=args.speed * 1.5 + 0.02,
        dt=0.01, damping=LAMBDA_MAX,
        enable_output_slew=True, output_rel_step_limit=SLEW_STEP, softstart_sec=SOFTSTART_SEC,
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
                sys.exit("no pose after 15 s - check /robot_description and /joint_states")
            time.sleep(0.05)
        time.sleep(0.2)

        p0 = ds.latest_pose["position"].copy()
        q0 = ds.latest_pose["orientation_xyzw"].copy()
        n = args.axis if args.frame == "base" else quat_to_rot(q0) @ args.axis
        n = n / np.linalg.norm(n)
        q1 = rot_about(n, angle, q0)
        q_now = node._get_q_chain()
        sig0 = sigma_min_of(jacobian_np(node, q_now))

        print(f"\n  joints   {np.round(q_now, 3)}  ({', '.join(node.chain_joint_names)})")
        print(f"  position {np.round(p0, 4)}  ({TIP_LINK} in {BASE_LINK}) - held fixed")
        print(f"  quat now {np.round(q0, 4)}  rpy {np.round(np.degrees(quat_to_rpy(q0)), 1)} deg")
        print(f"  quat end {np.round(q1, 4)}  rpy {np.round(np.degrees(quat_to_rpy(q1)), 1)} deg")
        print(f"  rotate   {args.angle:.1f} deg about {np.round(n, 3)} in {BASE_LINK} "
              f"({args.frame} axis), {ds.T:.1f} s, peak {args.speed:.2f} rad/s")
        print(f"  sigma_min now {sig0:.3f} (damping rises below {SING_EPS}, stop below {SING_STOP})")

        problem = joint_limit_problem(node)
        if problem:
            sys.exit(f"refusing to start: {problem}")
        if sig0 < SING_STOP:
            sys.exit(f"refusing to start: sigma_min {sig0:.3f} - {singularity_hint(node, q_now)}")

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
        time.sleep(0.6)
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
