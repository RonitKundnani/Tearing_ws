#!/usr/bin/env python3
"""
heal_axis_moveorientation.py - move the HEAL (Addverb, 6-DOF) tool tip a fixed distance along one Cartesian axis.

    python3 heal/heal_axis_moveorientation.py +z 0.10                # 10 cm up (base frame)
    python3 heal/heal_axis_moveorientation.py -z 0.02 --speed 0.01
    python3 heal/heal_axis_moveorientation.py +x 0.02 --frame tool   # along the tool's own x

NOTE: --roll/--pitch/--yaw are accepted but NOT used yet: the orientation is held, exactly as in
heal_axis_move.py. To rotate the tool use heal/heal_rotate.py.

HEAL counterpart of axis_move.py (Franka). Same trajectory:

  start pose p0, q0 = FK of rq_tool_tip in base_link at the moment you press Enter
  goal        p1   = p0 + d * u        (u = unit axis, base or tool frame)
  orientation held at q0 the whole time

  minimum-jerk profile   s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5,  T = 1.875 d / speed
  twist                  v = v_d(t) + Kp (p_d(t) - p),   w = Kr log(q0 q^-1)

HEAL-specific:
  - robot config from heal_dls_ik.py / lab_heal_franka.py (base_link -> rq_tool_tip, joint1..6)
  - output slew limiting + soft start in the commander (same values as lab_heal_franka.py)
  - joint-limit guard: HEAL joint2 (-0.75..2.05) and joint3 (-1..1 rad) have narrow ranges and the
    DLS solver does not know about them, so the move is refused / stopped near a limit

Singularities (HEAL's wrist is singular at joint5 = +-pi/2):
  - adaptive DLS damping every tick (Nakamura & Hanafusa / Chiaverini):
        lambda^2 = LAMBDA_MIN^2                                   if sigma_min >= SING_EPS
        lambda^2 = LAMBDA_MIN^2 + LAMBDA_MAX^2 (1 - (sigma_min/SING_EPS)^2)   otherwise
    full speed away from singularities, strong damping only close to them
  - stop with a clear message if sigma_min drops below SING_STOP during the move
  - path check before moving: the move is simulated on the robot's own KDL model (same control law,
    same damping) and refused if it would pass a singularity / joint limit; it reports how far
    is safe instead. Skip with --skip-check.

Logging: every control tick of the move is written to a CSV (default logs/heal_axis_move_<time>.csv):
  reference vs actual tool position, commanded twist, joint positions, commanded and measured joint
  velocities, joint_state age. At the end the script estimates how the arm follows the commands:
  speed ratio (actual / commanded) and delay, to tell a slow arm from a delayed one.

Uses utils/dls_velocity_commander.py unchanged. (addverb_ws/.../heal_dls_ik.py cannot be used:
its control loop ignores custom_ds and always drives to a fixed target.)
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

from utils.dls_velocity_commander import DLSVelocityCommander, quaternion_log_error  # noqa: E402
from utils.heal_common import (  # noqa: E402  (shared HEAL config + helpers)
    JOINT_STATE_TOPIC, CMD_TOPIC, DESC_TOPIC, BASE_LINK, TIP_LINK, JOINT_NAMES, SLEW_STEP, SOFTSTART_SEC,
    MAX_DIST, MIN_Z, SHOULDER, MAX_REACH, KP_POS, KR_ORI, MAX_TRACK_ERR, TRACK_LAG_S, SETTLE_HOLD,
    SETTLE_TIMEOUT, ANGULAR_SPEED, SING_EPS, LAMBDA_MAX, SING_STOP, CHECK_STEP, parse_axis, quat_to_rot,
    joint_limit_problem, adaptive_lambda, jacobian_np, fk_np, sigma_min_of, singularity_hint,
    joint_limit_violation)


def simulate_move(node: DLSVelocityCommander, q_start, quat0, p0, u, dist, lambda_max=LAMBDA_MAX):
    """
    Follow the straight path p0 -> p0 + dist*u (orientation held) on the KDL model with the same
    DLS law and adaptive damping. Returns (safe_distance, reason, min_sigma). reason is None if the
    whole distance is fine.
    """
    q = np.array(q_start, dtype=float)
    n_steps = max(1, int(math.ceil(dist / CHECK_STEP)))
    min_sigma = math.inf
    safe = 0.0
    for k in range(1, n_steps + 1):
        d = min(k * CHECK_STEP, dist)
        p_t = p0 + d * u
        for _ in range(40):
            p, quat = fk_np(node, q)
            e = np.concatenate([p_t - p, quaternion_log_error(quat0, quat)])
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
        if sig < SING_STOP:
            return safe, f"sigma_min {sig:.3f} at {d * 100:.1f} cm - {singularity_hint(node, q)}", min_sigma
        bad = joint_limit_violation(node, q)
        if bad:
            return safe, f"{bad} at {d * 100:.1f} cm", min_sigma
        p, quat = fk_np(node, q)
        if np.linalg.norm(p_t - p) > 2e-3 or np.linalg.norm(quaternion_log_error(quat0, quat)) > 0.02:
            return safe, f"cannot hold the path at {d * 100:.1f} cm (out of reach / singular)", min_sigma
        safe = d
    return safe, None, min_sigma


class AxisMoveDS:
    """custom_ds for DLSVelocityCommander. Outputs zero twist until start() is called."""

    def __init__(self, dist: float, speed: float, tol: float, max_lag: float | None = None):
        self.dist = dist
        self.speed = speed
        self.tol = tol
        self.T = 1.875 * dist / speed            # peak speed of min-jerk = 1.875 d / T
        self.track_limit = max_lag if max_lag is not None else max(MAX_TRACK_ERR, speed * TRACK_LAG_S)
        self.node = None                         # set after the commander exists (for joint data)
        self.log_rows: list[list] = []
        self.lambda_max = LAMBDA_MAX
        self.sigma_min = float("nan")
        self.lam = float("nan")

        self.phase = "idle"                      # idle -> move -> settle -> done | abort
        self.abort_reason = ""
        self.latest_pose = None                  # last pose the commander gave us
        self.joint_check = None                  # fn() -> None or reason string
        self.p0 = self.q0 = self.p1 = self.u = None
        self.t0 = None
        self._within_since = None
        self.max_track_err = 0.0

    # called from main thread
    def start(self, p0, q0, u_base):
        self.p0, self.q0, self.u = p0.copy(), q0.copy(), u_base.copy()
        self.p1 = self.p0 + self.dist * self.u
        self.t0 = time.monotonic()
        self.phase = "move"

    def reference(self, t: float):
        tau = min(max(t / self.T, 0.0), 1.0)
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / self.T
        return self.p0 + self.dist * s * self.u, self.dist * ds * self.u

    # called by the commander every dt
    def __call__(self, pose: dict) -> np.ndarray:
        self.latest_pose = pose

        # adaptive damping: the commander reads node.damping right after this call
        node = self.node
        q_now = node._get_q_chain() if node is not None else None
        if q_now is not None and node.jac_solver is not None:
            self.sigma_min = sigma_min_of(jacobian_np(node, q_now))
            self.lam = adaptive_lambda(self.sigma_min, self.lambda_max)
            node.damping = self.lam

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

        p = pose["position"]
        q = pose["orientation_xyzw"]
        t = time.monotonic() - self.t0
        p_d, v_d = self.reference(t)

        track_err = float(np.linalg.norm(p_d - p))
        self.max_track_err = max(self.max_track_err, track_err)
        if self.phase == "move" and track_err > self.track_limit:
            self.phase, self.abort_reason = "abort", f"tracking error {track_err * 1000:.1f} mm"
            return np.zeros(6)

        v = v_d + KP_POS * (p_d - p)
        w = KR_ORI * quaternion_log_error(self.q0, q)
        self._log(t, p_d, p, v_d, v, w, track_err)

        if self.phase == "move" and t >= self.T:
            self.phase = "settle"
        if self.phase == "settle":
            if float(np.linalg.norm(self.p1 - p)) < self.tol:
                self._within_since = self._within_since or time.monotonic()
                if time.monotonic() - self._within_since >= SETTLE_HOLD:
                    self.phase = "done"
                    return np.zeros(6)
            else:
                self._within_since = None
            if t > self.T + SETTLE_TIMEOUT:
                self.phase, self.abort_reason = "abort", "did not settle at goal"
                return np.zeros(6)

        return np.concatenate([v, w])

    # ---------- logging ----------

    LOG_HEADER = (
        ["t", "phase", "wall_time"]
        + [f"pd_{a}" for a in "xyz"] + [f"p_{a}" for a in "xyz"]
        + [f"vd_{a}" for a in "xyz"] + [f"vcmd_{a}" for a in "xyz"] + [f"wcmd_{a}" for a in "xyz"]
        + ["track_err", "js_age_s"]
        + [f"q{i}" for i in range(1, 7)]
        + [f"qdot_cmd{i}" for i in range(1, 7)]      # last command published (after slew limiter)
        + [f"qdot_meas{i}" for i in range(1, 7)]     # JointState.velocity
        + ["sigma_min", "lambda"]
    )

    def _log(self, t, p_d, p, v_d, v, w, track_err):
        node = self.node
        q = qdot_cmd = qdot_meas = None
        js_age = float("nan")
        if node is not None:
            q = node._get_q_chain()
            qdot_cmd = node._last_cmd
            qdot_meas = node._get_measured_qdot_cmd()
            msg = node._last_joint_state_msg
            if msg is not None and (msg.header.stamp.sec or msg.header.stamp.nanosec):
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                js_age = node.get_clock().now().nanoseconds * 1e-9 - stamp
        nan6 = [float("nan")] * 6
        self.log_rows.append(
            [round(t, 4), self.phase, f"{time.time():.4f}"]
            + list(p_d) + list(p) + list(v_d) + list(v) + list(w)
            + [track_err, js_age]
            + (list(q) if q is not None else nan6)
            + (list(qdot_cmd) if qdot_cmd is not None else nan6)
            + (list(qdot_meas) if qdot_meas is not None else nan6)
            + [self.sigma_min, self.lam]
        )

    def write_log(self, path: str):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(self.LOG_HEADER)
            wr.writerows(self.log_rows)

    def follow_report(self) -> str:
        """Estimate how the arm follows the commanded velocity along the move axis."""
        if len(self.log_rows) < 30:
            return "too few samples to estimate"
        a = np.array([[r[0]] + r[3:15] for r in self.log_rows], dtype=float)
        t, p, vcmd = a[:, 0], a[:, 4:7], a[:, 10:13]
        s_act = p @ self.u                         # position along the axis
        s_cmd = vcmd @ self.u                      # commanded speed along the axis
        dt = np.diff(t)
        if np.any(dt <= 0):
            return "irregular timestamps, cannot estimate"
        v_act = np.diff(s_act) / dt
        v_c = s_cmd[:-1]
        tt = t[:-1]
        # best delay: shift actual speed back in time, fit actual = ratio * commanded
        best = None
        for d in np.arange(0.0, 0.81, 0.02):
            vc_shift = np.interp(tt - d, tt, v_c, left=0.0)
            m = vc_shift > 0.3 * max(float(np.max(v_c)), 1e-9)
            if m.sum() < 10:
                continue
            ratio = float(np.dot(v_act[m], vc_shift[m]) / np.dot(vc_shift[m], vc_shift[m]))
            res = float(np.mean((v_act[m] - ratio * vc_shift[m]) ** 2))
            if best is None or res < best[2]:
                best = (d, ratio, res)
        if best is None:
            return "not enough motion to estimate"
        d, ratio, _ = best
        js_age = np.array([r[self.LOG_HEADER.index("js_age_s")] for r in self.log_rows], dtype=float)
        age = f"{np.nanmedian(js_age) * 1000:.0f} ms" if np.isfinite(js_age).any() else "n/a (no stamps)"
        return (f"arm moved at ~{ratio * 100:.0f}% of the commanded speed, ~{d * 1000:.0f} ms behind it; "
                f"median joint_state age {age}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("axis", type=parse_axis, help="+x -x +y -y +z -z")
    ap.add_argument("dist", type=float, help="distance in metres (0.10 = 10 cm)")
    ap.add_argument("--speed", type=float, default=0.02, help="peak speed m/s (default 0.02)")

     # Orientation arguments
    ap.add_argument("--roll", type=float, default=0.0)
    ap.add_argument("--pitch", type=float, default=0.0)
    ap.add_argument("--yaw", type=float, default=0.0)
    
    ap.add_argument("--frame", choices=["base", "tool"], default="base",
                    help="axis in base frame (base_link) or in the tool frame (rq_tool_tip) at the start")
    ap.add_argument("--tol", type=float, default=0.001, help="final position tolerance m (default 1 mm)")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    ap.add_argument("--joint-topic", default=JOINT_STATE_TOPIC)
    ap.add_argument("--lambda-max", type=float, default=LAMBDA_MAX,
                    help=f"adaptive DLS damping at the singularity (default {LAMBDA_MAX})")
    ap.add_argument("--skip-check", action="store_true",
                    help="do not simulate the path before moving (not recommended)")
    ap.add_argument("--max-lag", type=float, default=None,
                    help=f"abort if the arm lags the path by more than this (m); "
                         f"default max({MAX_TRACK_ERR}, speed*{TRACK_LAG_S})")
    ap.add_argument("--log", default=None, help="CSV log path (default logs/heal_axis_move_<time>.csv)")
    ap.add_argument("--no-log", action="store_true", help="do not write a CSV log")
    # argparse reads "-x"/"-y"/"-z" as option flags; turn them into "neg_x" etc. first
    argv = [("neg_" + a[1]) if a.lower() in ("-x", "-y", "-z") else a for a in sys.argv[1:]]
    args = ap.parse_args(argv)

    if not (0.0 < args.dist <= MAX_DIST):
        sys.exit(f"dist must be in (0, {MAX_DIST}] m")
    if not (0.0 < args.speed <= 0.1):
        sys.exit("speed must be in (0, 0.1] m/s")

    ds = AxisMoveDS(args.dist, args.speed, args.tol, args.max_lag)
    ds.lambda_max = args.lambda_max
    log_path = None if args.no_log else (
        args.log or os.path.join(PROJECT_ROOT, "logs",
                                 f"heal_axis_move_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"))

    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DLSVelocityCommander(
        robot_id="heal_axis_move",
        base_link=BASE_LINK,
        tip_link=TIP_LINK,
        joint_names=JOINT_NAMES,
        target_pos=[0.0, 0.0, 0.0],          # unused: custom_ds drives the arm
        target_quat=[0.0, 0.0, 0.0, 1.0],
        joint_state_topic=args.joint_topic,
        velocity_command_topic=CMD_TOPIC,
        robot_description_topic=DESC_TOPIC,
        ee_pose_topic=None,
        custom_ds=ds,
        # leave room above the feedforward speed for the feedback term
        max_cartesian_vel=args.speed * 1.5 + 0.005,
        max_angular_vel=ANGULAR_SPEED,
        dt=0.01,
        damping=LAMBDA_MAX,                  # overwritten every tick by the adaptive damping
        enable_output_slew=True,
        output_rel_step_limit=SLEW_STEP,
        softstart_sec=SOFTSTART_SEC,
    )
    ds.joint_check = lambda: joint_limit_problem(node)
    ds.node = node

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        # wait for KDL + joint states (the DS is called once both are in)
        t_wait = time.monotonic()
        while ds.latest_pose is None:
            if time.monotonic() - t_wait > 15.0:
                sys.exit("no pose after 15 s - check /robot_description and /joint_states")
            time.sleep(0.05)
        time.sleep(0.2)

        p0 = ds.latest_pose["position"].copy()
        q0 = ds.latest_pose["orientation_xyzw"].copy()
        u = args.axis if args.frame == "base" else quat_to_rot(q0) @ args.axis
        p1 = p0 + args.dist * u

        q_now = node._get_q_chain()
        reach0 = float(np.linalg.norm(p0 - SHOULDER))
        reach1 = float(np.linalg.norm(p1 - SHOULDER))
        print(f"\n  joints {np.round(q_now, 3)}  ({', '.join(node.chain_joint_names)})")
        print(f"  start  {np.round(p0, 4)}  ({TIP_LINK}, {BASE_LINK} frame), {reach0:.3f} m from shoulder")
        print(f"  goal   {np.round(p1, 4)}  {reach1:.3f} m from shoulder (limit {MAX_REACH})")
        print(f"  dir    {np.round(u, 3)}  ({args.frame} frame), {args.dist * 100:.1f} cm")
        print(f"  time   {ds.T:.2f} s, peak {args.speed * 100:.1f} cm/s, orientation held")
        sig0 = sigma_min_of(jacobian_np(node, q_now))
        print(f"  abort if lagging the path by > {ds.track_limit * 1000:.0f} mm")
        print(f"  sigma_min now {sig0:.3f} (damping rises below {SING_EPS}, stop below {SING_STOP}), "
              f"damping now {adaptive_lambda(sig0, args.lambda_max):.3f}")

        if p1[2] < MIN_Z:
            sys.exit(f"goal z {p1[2]:.3f} m is below MIN_Z {MIN_Z} m - refusing")
        if reach1 > MAX_REACH and reach1 > reach0:
            sys.exit(f"goal is {reach1:.3f} m from the shoulder (> {MAX_REACH}) and farther out than "
                     f"the start - refusing (arm close to full stretch / singular)")
        problem = joint_limit_problem(node)
        if problem:
            sys.exit(f"refusing to start: {problem}")
        if sig0 < SING_STOP:
            sys.exit(f"refusing to start: sigma_min {sig0:.3f} - {singularity_hint(node, q_now)}")

        if args.skip_check:
            print("  path check: SKIPPED\n")
        else:
            safe, reason, min_sig = simulate_move(node, q_now, q0, p0, u, args.dist, args.lambda_max)
            if reason is not None:
                sys.exit(f"  path check: only {safe * 100:.1f} cm of {args.dist * 100:.1f} cm is safe - {reason}\n"
                         f"refusing. Use a distance <= {max(safe - 0.01, 0) * 100:.1f} cm, another direction, "
                         f"or --skip-check.")
            print(f"  path check: ok (min sigma_min along the path {min_sig:.3f})\n")
        if not args.yes and input("Press Enter to move, anything else to cancel: ").strip():
            print("cancelled")
            return

        ds.start(p0, q0, u)
        while ds.phase in ("move", "settle"):
            time.sleep(0.02)

        final = ds.latest_pose["position"]
        err = np.linalg.norm(p1 - final)
        moved = np.dot(final - p0, u)
        if ds.phase == "done":
            print(f"done: moved {moved * 100:.2f} cm, final error {err * 1000:.2f} mm, "
                  f"max tracking error {ds.max_track_err * 1000:.2f} mm")
        else:
            print(f"ABORTED: {ds.abort_reason} (moved {moved * 100:.2f} cm)")
        print(f"following: {ds.follow_report()}")
    except KeyboardInterrupt:
        ds.phase = "abort"
        print("\ninterrupted - stopping")
    finally:
        ds.phase = "done" if ds.phase == "done" else "abort"   # DS now returns zero twist
        if log_path and ds.log_rows:
            try:
                ds.write_log(log_path)
                print(f"log: {log_path} ({len(ds.log_rows)} rows)")
            except OSError as e:
                print(f"could not write log {log_path}: {e}")
        # with slew limiting on, this arms a ramp-down that _on_timer() carries out
        node.publish_zero_velocity()
        time.sleep(0.6)
        # stop the spin thread BEFORE destroying the node (else rclpy aborts: "terminate called ...")
        executor.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=2.0)
        # final hard zero: the velocity controller keeps the last command it received
        zero = Float64MultiArray()
        zero.data = [0.0] * len(JOINT_NAMES)
        node.pub.publish(zero)
        time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
