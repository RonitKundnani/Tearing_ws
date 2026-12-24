#!/usr/bin/env python3
"""
heal_axis_move.py - move the HEAL (Addverb, 6-DOF) tool tip a fixed distance along one Cartesian axis.

    python3 archive/heal_axis_move_old.py +z 0.10                # 10 cm up (base frame)
    python3 archive/heal_axis_move_old.py -z 0.02 --speed 0.01
    python3 archive/heal_axis_move_old.py +x 0.02 --frame tool   # along the tool's own x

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

Uses utils/dls_velocity_commander.py unchanged. (addverb_ws/.../heal_dls_ik.py cannot be used:
its control loop ignores custom_ds and always drives to a fixed target.)
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from utils.dls_velocity_commander import DLSVelocityCommander, quaternion_log_error  # noqa: E402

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
MAX_TRACK_ERR = 0.01     # m     abort if the arm lags the reference by more than this
SETTLE_HOLD = 0.3        # s     must stay within tol this long
SETTLE_TIMEOUT = 5.0     # s     after T
ANGULAR_SPEED = 0.10     # rad/s
DLS_DAMPING = 0.1        # same as heal_dls_ik.py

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


class AxisMoveDS:
    """custom_ds for DLSVelocityCommander. Outputs zero twist until start() is called."""

    def __init__(self, dist: float, speed: float, tol: float):
        self.dist = dist
        self.speed = speed
        self.tol = tol
        self.T = 1.875 * dist / speed            # peak speed of min-jerk = 1.875 d / T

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
        if self.phase not in ("move", "settle"):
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
        if self.phase == "move" and track_err > MAX_TRACK_ERR:
            self.phase, self.abort_reason = "abort", f"tracking error {track_err * 1000:.1f} mm"
            return np.zeros(6)

        v = v_d + KP_POS * (p_d - p)
        w = KR_ORI * quaternion_log_error(self.q0, q)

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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("axis", type=parse_axis, help="+x -x +y -y +z -z")
    ap.add_argument("dist", type=float, help="distance in metres (0.10 = 10 cm)")
    ap.add_argument("--speed", type=float, default=0.02, help="peak speed m/s (default 0.02)")
    ap.add_argument("--frame", choices=["base", "tool"], default="base",
                    help="axis in base frame (base_link) or in the tool frame (rq_tool_tip) at the start")
    ap.add_argument("--tol", type=float, default=0.001, help="final position tolerance m (default 1 mm)")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    ap.add_argument("--joint-topic", default=JOINT_STATE_TOPIC)
    # argparse reads "-x"/"-y"/"-z" as option flags; turn them into "neg_x" etc. first
    argv = [("neg_" + a[1]) if a.lower() in ("-x", "-y", "-z") else a for a in sys.argv[1:]]
    args = ap.parse_args(argv)

    if not (0.0 < args.dist <= MAX_DIST):
        sys.exit(f"dist must be in (0, {MAX_DIST}] m")
    if not (0.0 < args.speed <= 0.1):
        sys.exit("speed must be in (0, 0.1] m/s")

    ds = AxisMoveDS(args.dist, args.speed, args.tol)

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
        damping=DLS_DAMPING,
        enable_output_slew=True,
        output_rel_step_limit=SLEW_STEP,
        softstart_sec=SOFTSTART_SEC,
    )
    ds.joint_check = lambda: joint_limit_problem(node)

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
        print(f"  time   {ds.T:.2f} s, peak {args.speed * 100:.1f} cm/s, orientation held\n")

        if p1[2] < MIN_Z:
            sys.exit(f"goal z {p1[2]:.3f} m is below MIN_Z {MIN_Z} m - refusing")
        if reach1 > MAX_REACH and reach1 > reach0:
            sys.exit(f"goal is {reach1:.3f} m from the shoulder (> {MAX_REACH}) and farther out than "
                     f"the start - refusing (arm close to full stretch / singular)")
        problem = joint_limit_problem(node)
        if problem:
            sys.exit(f"refusing to start: {problem}")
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
    except KeyboardInterrupt:
        ds.phase = "abort"
        print("\ninterrupted - stopping")
    finally:
        ds.phase = "done" if ds.phase == "done" else "abort"   # DS now returns zero twist
        # with slew limiting on, this arms a ramp-down that _on_timer() carries out
        node.publish_zero_velocity()
        time.sleep(0.6)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
