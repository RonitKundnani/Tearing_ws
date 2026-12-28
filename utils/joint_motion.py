"""Joint-space move of either arm, and the checks of such a move against the other arm."""
from __future__ import annotations

import math
import time
from collections import deque

import numpy as np
import PyKDL as kdl
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from heal import heal_init as HI    # move(): speed limit, smooth start and stop, timeout

STALL_TIME = 1.0        # s     look at the last second ...
STALL_MIN = 0.05        # rad   ... if at least this much motion was asked for ...
STALL_RATIO = 0.3       #       ... and less than this part of it happened, something holds the arm
ZERO_TIME = 0.6         # s     Franka's controller smooths its input, so one zero is not enough


class Blocked(Exception):
    pass


class JointMover(Node):
    """What heal_init.move() needs from a node, for the arm described by R (utils/robots.py)."""

    def __init__(self, R):
        super().__init__(f"joint_mover_{R['name'].lower()}")
        self.R, self.js, self.js_time = R, None, 0.0
        self.sent = deque()         # (time, joints, commanded velocity)
        self.create_subscription(JointState, R["js"], self._js_cb, 1)   # 1 = always the newest message
        self.pub = self.create_publisher(Float64MultiArray, R["cmd"], 10)

    def _js_cb(self, msg):
        if set(self.R["joints"]).issubset(msg.name):
            self.js = dict(zip(msg.name, msg.position))
            self.js_time = time.monotonic()

    def q_now(self):
        return np.array([self.js[j] for j in self.R["joints"]])

    def _publish(self, qdot):
        msg = Float64MultiArray()
        msg.data = [float(v) for v in qdot]
        self.pub.publish(msg)

    def send(self, qdot):
        now, q = time.monotonic(), self.q_now()
        self.sent.append((now, q, np.array(qdot)))
        if now - self.sent[0][0] > STALL_TIME:
            hist = list(self.sent)
            asked = sum(v * (b[0] - a[0]) for a, b in zip(hist, hist[1:]) for v in [a[2]])
            j = int(np.argmax(np.abs(asked)))
            if abs(asked[j]) > STALL_MIN and (q[j] - hist[0][1][j]) / asked[j] < STALL_RATIO:
                raise Blocked(f"{self.R['joints'][j]} does not follow - is something holding the arm?")
            while now - self.sent[0][0] > STALL_TIME:
                self.sent.popleft()
        self._publish(qdot)

    def zero(self):
        for _ in range(3):
            self._publish(np.zeros(len(self.R["joints"])))
            time.sleep(0.01)


def move_joints(R, q_target):
    """Move all joints together to q_target (order of R['joints']). -> True if reached. Always ends with zero velocity."""
    node = JointMover(R)
    ok, why = False, "it did not reach the target"
    try:
        t0 = time.monotonic()
        while node.js is None or not node.count_subscribers(R["cmd"]):
            if time.monotonic() - t0 > 10.0:
                raise Blocked("no joint states or no velocity controller")
            rclpy.spin_once(node, timeout_sec=0.05)
        far = float(np.max(np.abs(q_target - node.q_now())))
        print(f"  {R['name']}: largest joint move {math.degrees(far):.0f} deg, about "
              f"{far / HI.MAX_JOINT_VEL + 1:.0f} s ... (Ctrl+C stops)")
        ok = HI.move(node, np.array(q_target, dtype=float))
    except Blocked as e:
        why = str(e)
    except KeyboardInterrupt:
        why = "Ctrl+C"
    finally:
        end = time.monotonic() + ZERO_TIME
        while time.monotonic() < end:
            node.zero()
        node.destroy_node()
    print(f"\n  {R['name']}: " + ("arrived" if ok else f"STOPPED - {why}"))
    return ok


# ------------------------------------------------------------------ checks
def body_points(kin, q, spacing=0.03):
    """Points along the centre line of the arm, base to tool tip, in its base frame."""
    frames = [np.zeros(3)]
    f, qj = kdl.Frame(), kin._j(q)
    for k in range(1, kin.chain.getNrOfSegments() + 1):
        kin.fks.JntToCart(qj, f, k)
        frames.append(np.array([f.p.x(), f.p.y(), f.p.z()]))
    pts = [frames[0]]
    for a, b in zip(frames, frames[1:]):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / spacing)))
        pts += [a + (b - a) * i / n for i in range(1, n + 1)]
    return np.array(pts)


def arm_gaps(kin, q0, q1, other_points, T=None, steps=50):
    """Smallest distance between the two centre lines at every step of the joint move q0 -> q1.

    other_points must be in the frame that T (4x4) brings this arm's points into."""
    gaps = []
    for s in np.linspace(0.0, 1.0, steps + 1):
        p = body_points(kin, q0 + s * (q1 - q0))
        if T is not None:
            p = p @ T[:3, :3].T + T[:3, 3]
        gaps.append(float(np.linalg.norm(p[:, None] - other_points[None], axis=2).min()))
    return np.array(gaps)
