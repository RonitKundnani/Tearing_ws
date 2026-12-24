"""Move one arm (Franka or HEAL) along a checked straight line: Arm, check_target, read_joint_states."""
from __future__ import annotations

import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from utils import heal_common as H   # adaptive damping, slew limit, soft start
from utils.dls_velocity_commander import (
    DLSVelocityCommander, normalize_quaternion, quaternion_log_error, quaternion_multiply)
from utils.kinematics import limit_problem, quat_from_rotvec, simulate

KP_POS, KR_ORI = 2.0, 1.0
MAX_ORI_LAG = 0.10          # rad
SETTLE_HOLD, SETTLE_TIMEOUT = 0.3, 6.0
POS_TOL, ORI_TOL = 0.002, math.radians(1.0)
MAX_MOVE = 0.60             # m  refuse longer moves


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
