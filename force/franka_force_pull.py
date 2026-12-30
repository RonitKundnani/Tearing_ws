#!/usr/bin/env python3
"""
franka_force_pull.py - the Franka pulls with a chosen FORCE along an axis of the ArUco marker.

    python3 force/franka_force_pull.py -z 5 --check-only      # find the marker and check, nothing moves
    python3 force/franka_force_pull.py -z 5                   # pull with 5 N along the marker's -Z
    python3 force/franka_force_pull.py -z 15 --after-break continue --travel 0.15

Force controller on top of the joint velocity controller that is already running, 100 times a second:

    1 slack   move at 3 mm/s (or --speed, if slower) until the paper is tight (2 N)
    2 pull    speed = gain * (wanted force - measured force); the wanted force rises at --rate up to FORCE
              the script feels how stiff the paper is, and lowers the gain by itself when it is stiff
    3 finish  only with --after-break continue: speed = --speed * (1 - measured force / FORCE)
    the other directions and the orientation are held in place; the speed is never above --speed

Too little force: the arm moves on and pulls harder. Force reached: it stands still. Too much: it gives way.
The force at which the paper let go is printed and can be read from the log.

It stops when: the paper lets go, the force was held for --hold seconds, --travel is reached, or something is wrong
(force too high, wrong sign, shaking, no force or joint messages, joint limit, singularity). HEAL is not commanded.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from force.record_force import WRENCH_TOPIC, Recorder, measure_zero, save_plot  # noqa: E402
from utils import heal_common as H  # noqa: E402
from utils.arm_motion import Arm, check_target, read_joint_states  # noqa: E402
from utils.dls_velocity_commander import quaternion_log_error  # noqa: E402
from utils.kinematics import Kin, limit_problem  # noqa: E402
from utils.marker_rotate import find_axis, refuse_if_commanded  # noqa: E402
from utils.paths import CAM2_TO_FRANKA, FRANKA_URDF  # noqa: E402
from utils.robots import FRANKA  # noqa: E402

MAX_TARGET = 25.0        # N    Franka's own safety stop is at about 40 N
MAX_SPEED = 0.03         # m/s
MAX_TRAVEL = 0.30        # m
OVER = 6.0               # N    stop if the total force is this much above the wanted one
WRONG_SIGN = 3.0         # N    stop if the force points this much the wrong way
MAX_ACC = 0.05           # m/s2 the speed command changes at most this fast
FILTER = 0.02            # s    smoothing of the force
STALE = 0.10             # s    stop if force or joint messages are older than this
BREAK_MIN = 3.0          # N    a drop only counts as "let go" after at least this much force
BREAK_DROP = 0.5         #      ... and when the force falls below this share of its maximum
BREAK_TIME = 0.05        # s    ... for this long
HELD_TOL = 0.5           # N    or 10 % of the target: this close counts as reached
MAX_DRIFT = 0.010        # m    sideways
MAX_TILT = 0.10          # rad
KP_SIDE, KR_ORI = 2.0, 1.0
SLACK_SPEED = 0.003      # m/s  until the paper is tight. Not faster: the arm reacts about 0.1 s late
CLOSE_RATE = 2.5         # 1/s  gain x stiffness stays below this. Higher overshoots, because of that 0.1 s
FEEL_TIME, FEEL_MOVE = 0.4, 5e-5    # s, m   stiffness = change of force / travel over this time, if it moved this far
CONTACT = 2.0            # N    this much force = the paper is tight. Moving in air already reads up to about 1 N
RETREAT_WAIT = 0.4       # s    a drop does not count as "let go" if the arm itself backed off this recently
STUCK_TIME = 5.0         # s    stop if the arm is told to move but stands still this long
CTRL_ALPHA, CTRL_EPS = 0.10, 1e-4   # smoothing and dead band (rad/s) of the running joint_velocity_controller
SHAKE_FORCE, SHAKE_COUNT, SHAKE_TIME = 1.0, 5, 4.0   # error swings past +-1 N this often within this time = shaking


class ForceReader:
    """Latest zeroed and smoothed force, received in its own thread."""

    def __init__(self, zero):
        self.zero, self.force, self.at = np.array(zero[:3]), None, 0.0
        self.node = rclpy.create_node("force_pull_reader")
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(WrenchStamped, WRENCH_TOPIC, self._on_wrench, qos)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _on_wrench(self, msg):
        f = np.array([msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z]) - self.zero
        now = time.monotonic()
        if self.force is None:
            self.force = f
        else:
            self.force = self.force + (1.0 - math.exp(-(now - self.at) / FILTER)) * (f - self.force)
        self.at = now

    def close(self):
        self.ex.shutdown(timeout_sec=1.0)
        self.th.join(timeout=2.0)
        self.node.destroy_node()


class SlowJoints:
    """Publisher wrapper that makes slow joint speeds work.

    The joint_velocity_controller averages the commands (v = 0.1 new + 0.9 old) and sets v to 0 below 1e-4 rad/s, so a
    joint at rest ignores every command below 1e-3 rad/s. This follows that average. A joint that would be cut to 0 gets one
    larger command, just enough to pass the dead band. Speeds inside the dead band are sent as short pulses with the right
    average."""

    def __init__(self, pub, n):
        self.pub, self.v, self.owed = pub, np.zeros(n), np.zeros(n)

    def publish(self, msg):
        want = np.array(msg.data, dtype=float)
        cmd, step = want.copy(), 1.02 * CTRL_EPS
        for i, w in enumerate(want):
            old = (1.0 - CTRL_ALPHA) * self.v[i]
            if w == 0.0:
                self.owed[i] = 0.0
            elif abs(w) <= 1.1 * CTRL_EPS:                                   # inside the dead band: pulses
                self.owed[i] += w
                pulse = step * np.sign(self.owed[i]) if abs(self.owed[i]) >= step else 0.0
                self.owed[i] -= pulse
                cmd[i] = (pulse - old) / CTRL_ALPHA
            elif abs(CTRL_ALPHA * w + old) < CTRL_EPS:                       # would be cut to 0: get it going
                cmd[i] = (step * np.sign(w) - old) / CTRL_ALPHA
        v = CTRL_ALPHA * cmd + (1.0 - CTRL_ALPHA) * self.v
        self.v = np.where(np.abs(v) < CTRL_EPS, 0.0, v)
        msg.data = cmd.tolist()
        self.pub.publish(msg)


class ForcePullDS:
    """custom_ds of the DLSVelocityCommander. Zero until start(); then the force controller."""

    def __init__(self, node, reader, u, target, gain, rate, speed, travel, hold, stop_on_break, first_pose):
        self.node, self.reader, self.u, self.target = node, reader, u, target
        self.gain, self.rate, self.speed, self.travel = gain, rate, speed, travel
        self.hold, self.stop_on_break = hold, stop_on_break
        self.latest_pose = first_pose
        self.phase, self.reason = "idle", ""
        self.rows, self.peak, self.peak_at, self.broke_at = [], 0.0, 0.0, None
        self.v = self.s = self.pull = 0.0
        self._low = self._held = self._js = self._tight_at = None
        self._retreat = -1.0
        self._still = (0.0, 0.0)                            # travel and time when the arm last moved
        self._side, self._swings = 0, []
        self.stiff, self._felt = 0.0, deque()               # N/m, and the last (time, travel, force)

    def start(self):
        self.p0 = self.latest_pose["position"].copy()
        self.q0 = self.latest_pose["orientation_xyzw"].copy()
        self.t0 = self._last = self._js_at = time.monotonic()
        self._still = (0.0, self.t0)
        self.phase = "pull"

    def _end(self, phase, why):
        self.phase, self.reason, self.v = phase, why, 0.0
        return np.zeros(6)

    def _problem(self, now, f, p, o):
        """-> reason to stop at once, or None"""
        msg = self.node._last_joint_state_msg
        if msg is not self._js:
            self._js, self._js_at = msg, now
        if now - self.reader.at > STALE:
            return "the force messages stopped"
        if now - self._js_at > STALE:
            return "the joint messages stopped"
        total = float(np.linalg.norm(f))
        if total > self.target + OVER:
            return f"force {total:.1f} N, more than {OVER:g} N above the wanted {self.target:g} N"
        if self.pull < -WRONG_SIGN:
            return (f"the force along the pull direction reads {self.pull:.1f} N. It should be positive while pulling: "
                    f"wrong sign, or something pushes the hand")
        move = p - self.p0
        if np.linalg.norm(move - self.s * self.u) > MAX_DRIFT:
            return "pulled sideways by more than 1 cm"
        if np.linalg.norm(quaternion_log_error(self.q0, o)) > MAX_TILT:
            return "the hand was turned by more than 6 deg"
        q = self.node._get_q_chain()
        bad = limit_problem(self.node.chain_joint_names, q, self.node_limits)
        if bad:
            return f"joint limit: {bad}"
        if H.sigma_min_of(H.jacobian_np(self.node, q)) < FRANKA["sing_stop"]:
            return "singularity"
        if abs(self.s - self._still[0]) > 1e-4 or abs(self.v) < 1e-4:
            self._still = (self.s, now)
        if now - self._still[1] > STUCK_TIME:
            return "the arm is told to move but stands still"
        if len(self._swings) >= SHAKE_COUNT:
            return "the force is shaking: use a smaller --gain"
        return None

    node_limits = FRANKA["limits"]

    def __call__(self, pose):
        self.latest_pose = pose
        if self.phase != "pull":
            return np.zeros(6)
        now = time.monotonic()
        dt, self._last = now - self._last, now
        t = now - self.t0
        p, o = pose["position"], pose["orientation_xyzw"]
        f = self.reader.force.copy()
        self.pull, self.s = float(f @ self.u), float((p - self.p0) @ self.u)
        contact = min(CONTACT, 0.5 * self.target)
        if self._tight_at is None and self.pull >= contact:
            self._tight_at = now
        wanted = contact if self._tight_at is None else min(self.target, contact + self.rate * (now - self._tight_at))
        err = wanted - self.pull

        side = 1 if err > SHAKE_FORCE else -1 if err < -SHAKE_FORCE else 0
        if side and side == -self._side and self.broke_at is None:
            self._swings.append(now)
        self._side = side or self._side
        self._swings = [x for x in self._swings if now - x < SHAKE_TIME]

        self.rows.append([t, wanted, self.pull, *f, float(np.linalg.norm(f)), self.v, self.s, *p,
                          *self.node._get_q_chain()])
        why = self._problem(now, f, p, o)
        if why:
            return self._end("abort", why)

        if self.broke_at is None:
            if self.pull > self.peak:
                self.peak, self.peak_at = self.pull, self.s
            if self.v < -1e-5:
                self._retreat = now
            if (self.peak >= BREAK_MIN and self.pull < BREAK_DROP * min(self.peak, wanted)
                    and now - self._retreat > RETREAT_WAIT):
                self._low = self._low or now
                if now - self._low >= BREAK_TIME:
                    self.broke_at = self.s
                    if self.stop_on_break:
                        return self._end("done", "let go")
            else:
                self._low = None
        if self.s >= self.travel:
            return self._end("done", "travel")
        if wanted >= self.target and abs(err) <= max(HELD_TOL, 0.1 * self.target):
            self._held = self._held or now
            if now - self._held >= self.hold:
                return self._end("done", "held")
        else:
            self._held = None

        self._felt.append((now, self.s, self.pull))
        while now - self._felt[0][0] > FEEL_TIME:
            self._felt.popleft()
        moved = self.s - self._felt[0][1]
        self.stiff *= math.exp(-dt)                         # forgets slowly, notices stiff paper at once
        if abs(moved) > FEEL_MOVE:
            self.stiff = max(self.stiff, (self.pull - self._felt[0][2]) / moved)

        if self._tight_at is None:
            v = SLACK_SPEED
        elif self.broke_at is not None:
            v = self.speed * (1.0 - self.pull / self.target)
        else:
            v = min(self.gain, CLOSE_RATE / max(self.stiff, 1.0)) * err
        v = float(np.clip(v, -self.speed, self.speed))
        if self.s <= 0.0:
            v = max(v, 0.0)                                 # give way, but never push past the start
        self.v += float(np.clip(v - self.v, -MAX_ACC * dt, MAX_ACC * dt))
        off = (self.p0 + self.s * self.u) - p
        return np.concatenate([self.v * self.u + KP_SIDE * off, KR_ORI * quaternion_log_error(self.q0, o)])


def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("axis", choices=["x", "-x", "y", "-y", "z", "-z"], metavar="axis",
                    type=lambda s: s.lower().replace("neg_", "-").lstrip("+"), help="pull direction, marker axis: +x -x +y -y +z -z")
    ap.add_argument("force", type=float, help=f"wanted force in newtons (at most {MAX_TARGET:g})")
    ap.add_argument("--travel", type=float, default=0.10, help="stop after this distance, m (default 0.10)")
    ap.add_argument("--speed", type=float, default=0.005, help=f"speed limit, m/s (default 0.005, at most {MAX_SPEED})")
    ap.add_argument("--rate", type=float, default=1.0, help="how fast the wanted force rises, N/s (default 1)")
    ap.add_argument("--gain", type=float, default=0.002, help="most m/s for every N of error (default 0.002)")
    ap.add_argument("--hold", type=float, default=3.0, help="stop after holding the force this long, s (default 3)")
    ap.add_argument("--after-break", choices=["stop", "continue"], default="stop",
                    help="when the paper lets go: stop (default), or keep pulling until --travel")
    ap.add_argument("--id", type=int, default=10, help="marker id (default 10)")
    ap.add_argument("--marker-plane", choices=["vertical", "horizontal"], default="vertical", help="how the marker stands")
    ap.add_argument("--frames", type=int, default=60, help="camera frames used (default 60)")
    ap.add_argument("--no-window", action="store_true", help="do not show the camera image")
    ap.add_argument("--check-only", action="store_true", help="find the axis and check the path; nothing moves")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    # argparse takes "-z" for an option
    a = ap.parse_args(["neg_" + s[1] if s.lower() in ("-x", "-y", "-z") else s for s in sys.argv[1:]])
    for name, top in (("force", MAX_TARGET), ("travel", MAX_TRAVEL), ("speed", MAX_SPEED), ("rate", 10.0),
                      ("gain", 0.01), ("hold", 600.0)):
        if not 0.0 < getattr(a, name) <= top:
            sys.exit(f"{name} must be more than 0 and at most {top:g}")
    return a


def save(ds, joints):
    base = os.path.join(ROOT, "logs", "force_pull_" + time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(os.path.dirname(base), exist_ok=True)
    with open(base + ".csv", "w", newline="") as fh:
        out = csv.writer(fh)
        out.writerow(["time_s", "wanted_N", "pull_N", "fx_N", "fy_N", "fz_N", "total_N", "speed_cmd", "travel_m",
                      "x_m", "y_m", "z_m", *joints])
        out.writerows([[f"{v:.5f}" for v in row] for row in ds.rows])
    print(f"log: {base}.csv")
    a = np.array(ds.rows)
    if len(a) > 10:
        save_plot(base + ".png", a[:, 0], a[:, 3:6], a[:, 6], a[:, 8] * 1000, f"Force pull, wanted {ds.target:g} N")
        print(f"plot: {base}.png")


def main():
    a = parse()
    R = FRANKA
    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    arm = reader = ds = zero = None
    ok = False
    try:
        refuse_if_commanded(R)
        u, unc = find_axis(a, CAM2_TO_FRANKA)
        kin = Kin(FRANKA_URDF, R["base"], R["tip"])
        q = kin.q_from(read_joint_states({"arm": R["js"]})["arm"])
        p0, quat = kin.fk(q)
        sign = a.axis if a.axis.startswith("-") else "+" + a.axis
        print(f"  marker {sign} axis in {R['base']}: {np.round(u, 3)}  (good to ~{unc:.1f} deg)")
        print(f"  pull up to {a.force:g} N, rising {a.rate:g} N/s; at most {a.travel * 100:.0f} cm and {a.speed * 1000:.0f} mm/s")
        why = check_target(R, kin, q, p0 + a.travel * u, quat, "full travel")
        if why:
            sys.exit(f"refusing: {why}\nUse a smaller --travel or another direction.")
        if a.check_only:
            print("check only: nothing moved")
            ok = True
            return
        if not a.yes and input("Hands off the arm. Press Enter to zero the force and pull, anything else to cancel: ").strip():
            print("cancelled")
            ok = True
            return
        rec = Recorder()
        try:
            zero, noise = measure_zero(rec, 2.0)
        finally:
            rec.node.destroy_node()
        print(f"  zeroed (noise {noise:.2f} N): what already pulls on the hand now counts as 0")

        reader = ForceReader(zero)
        arm = Arm(R, R["tip"], a.speed, 0.10)
        arm.node.pub = SlowJoints(arm.node.pub, len(R["joints"]))
        t0 = time.monotonic()
        while reader.force is None:
            if time.monotonic() - t0 > 3.0:
                sys.exit("no force messages")
            time.sleep(0.02)
        ds = ForcePullDS(arm.node, reader, u, a.force, a.gain, a.rate, a.speed, a.travel, a.hold,
                         a.after_break == "stop", arm.ds.latest_pose)
        arm.ds = arm.node.custom_ds = ds
        print("  pulling ... (Ctrl+C stops)")
        ds.start()
        shown = 0.0
        while ds.phase == "pull":
            time.sleep(0.02)
            if time.monotonic() - shown > 0.5:
                shown = time.monotonic()
                print(f"    force {ds.pull:5.1f} N   travel {ds.s * 1000:5.1f} mm")
        ok = ds.phase == "done"
        print({"let go": f"\nLET GO: the force dropped after {ds.peak:.1f} N, at {ds.peak_at * 1000:.1f} mm. Torn or slipped: check by eye",
               "held": f"\nHELD {ds.pull:.1f} N for {a.hold:g} s: the paper did not tear at {a.force:g} N",
               "travel": f"\nTRAVEL limit of {a.travel * 100:.0f} cm reached"}.get(ds.reason, f"\nSTOPPED: {ds.reason}"))
        print(f"  highest pull {ds.peak:.1f} N, moved {ds.s * 1000:.1f} mm"
              + (f", let go at {ds.broke_at * 1000:.1f} mm" if ds.broke_at is not None else ""))
    except (KeyboardInterrupt, EOFError):
        print("\ninterrupted - stopping" if arm else "\ninterrupted - nothing moved")
    except RuntimeError as e:
        print(f"refusing: {e}")
    finally:
        if arm:
            arm.close()
        if reader:
            reader.close()
        rclpy.try_shutdown()
        if ds and ds.rows:
            save(ds, arm.node.chain_joint_names)
    if not ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
