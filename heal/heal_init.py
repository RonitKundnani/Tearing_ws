#!/usr/bin/env python3
"""
heal_init.py - bring the Heal to the INIT joint angles (joint space, NO IK)

  * Reads the current joints from /joint_states (only full arm messages; other
    devices publishing on /joint_states are ignored).
  * Moves ALL joints straight to INIT_JOINTS by sending joint velocities to
    /velocity_controller/commands. All joints start and arrive together; speed is
    limited (MAX_JOINT_VEL) and ramps up/down smoothly.
  * FK (KDL, from /robot_description, base_link -> end-effector) prints the
    end-effector pose of the target and of where it ended up.
  * Asks you to press Enter before moving. Zero velocity on finish, error,
    timeout, lost /joint_states and Ctrl+C.
  * Refuses to move if another program publishes to the velocity topic
    (Addverb's controller stops with two publishers) and prints its name.

Run (robot launch up, teleop / IK scripts closed):
    python3 heal/heal_init.py
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

import PyKDL as kdl
from urdf_parser_py.urdf import URDF
from kdl_parser_py.urdf import treeFromUrdfModel

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

# =========================
# INIT joint angles [rad] (new home, recorded from /joint_states, 2026-11-14 08:20)
# /joint_states order was joint2, joint6, joint3, joint5, joint1, joint4 - mapped here by name.
# =========================
INIT_JOINTS = {
    "joint1": -0.90792,
    "joint2": 0.869769,
    "joint3": 0.337065,
    "joint4": -0.460476,
    "joint5": 1.99165,
    "joint6": 0.209929,
}

CMD_TOPIC = "/velocity_controller/commands"   # same topic and joint order (joint1..6) as the teleop
JOINT_STATES_TOPIC = "/joint_states"
ROBOT_DESCRIPTION_TOPIC = "/robot_description"
BASE_LINK = "base_link"
TIP_LINK = "end-effector"
JOINT_ORDER = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

MAX_JOINT_VEL = 0.25   # rad/s, fastest joint
MAX_JOINT_ACC = 0.5    # rad/s^2, smooth start
KP = 1.5               # 1/s, slows down smoothly near the target
TOL_RAD = 0.003        # done when every joint is within ~0.17 deg
RATE_HZ = 100.0
JS_TIMEOUT_S = 0.5
EXTRA_TIME_S = 15.0    # timeout = estimated move time + this


class HealInit(Node):
    def __init__(self):
        super().__init__("heal_init")
        self.js = None
        self.js_time = 0.0
        self.urdf = None
        self.create_subscription(JointState, JOINT_STATES_TOPIC, self._js_cb, 50)
        qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(String, ROBOT_DESCRIPTION_TOPIC, self._urdf_cb, qos)
        self.pub = None

    def _js_cb(self, msg):
        if set(JOINT_ORDER).issubset(msg.name):          # only the arm's full messages
            self.js = dict(zip(msg.name, msg.position))
            self.js_time = time.monotonic()

    def _urdf_cb(self, msg):
        self.urdf = msg.data

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def q_now(self):
        return np.array([self.js[j] for j in JOINT_ORDER])

    def send(self, qdot):
        msg = Float64MultiArray()
        msg.data = [float(x) for x in qdot]
        self.pub.publish(msg)

    def zero(self):
        if self.pub is not None:
            for _ in range(3):
                try:
                    self.send(np.zeros(len(JOINT_ORDER)))
                except Exception:
                    pass
                time.sleep(0.01)


def fk(urdf_xml, joints):
    """End-effector pose (pos, quat x,y,z,w) for a {joint: angle} dict."""
    ok, tree = treeFromUrdfModel(URDF.from_xml_string(urdf_xml))
    chain = tree.getChain(BASE_LINK, TIP_LINK)
    names = [chain.getSegment(i).getJoint().getName() for i in range(chain.getNrOfSegments())
             if chain.getSegment(i).getJoint().getTypeName() not in ("None", "Fixed")]
    q = kdl.JntArray(len(names))
    for i, n in enumerate(names):
        q[i] = float(joints[n])
    f = kdl.Frame()
    kdl.ChainFkSolverPos_recursive(chain).JntToCart(q, f)
    return [f.p[0], f.p[1], f.p[2]], list(f.M.GetQuaternion())


def fmt_pose(p, qt):
    return (f"pos [{p[0]:+.4f}, {p[1]:+.4f}, {p[2]:+.4f}] m   "
            f"quat x,y,z,w [{qt[0]:+.4f}, {qt[1]:+.4f}, {qt[2]:+.4f}, {qt[3]:+.4f}]")


def move(node, target):
    """Straight joint-space move; returns True when every joint is within TOL_RAD."""
    dt = 1.0 / RATE_HZ
    q0 = node.q_now()
    est = float(np.max(np.abs(target - q0))) / MAX_JOINT_VEL + MAX_JOINT_VEL / MAX_JOINT_ACC
    deadline = time.monotonic() + est + EXTRA_TIME_S
    speed = 0.0                                   # current speed of the fastest joint (ramped)
    next_print = 0.0
    while rclpy.ok():
        t_loop = time.monotonic()
        rclpy.spin_once(node, timeout_sec=0.0)
        if t_loop - node.js_time > JS_TIMEOUT_S:
            node.zero()
            print("\nERROR: /joint_states stopped - stopped the robot.")
            return False
        if t_loop > deadline:
            node.zero()
            print("\nERROR: timeout - stopped the robot.")
            return False

        err = target - node.q_now()
        emax = float(np.max(np.abs(err)))
        if emax < TOL_RAD:
            node.zero()
            return True

        # direction: all joints in proportion -> straight line, everyone arrives together
        want = min(MAX_JOINT_VEL, KP * emax)               # slow down near the end
        speed = min(want, speed + MAX_JOINT_ACC * dt)      # smooth start
        if want < speed:
            speed = want
        qdot = err / emax * speed
        node.send(qdot)

        if t_loop >= next_print:
            next_print = t_loop + 0.5
            print(f"\r  max joint error {math.degrees(emax):6.2f} deg", end="", flush=True)
        time.sleep(max(0.0, dt - (time.monotonic() - t_loop)))
    node.zero()
    return False


def main():
    try:  # keep ROS alive on Ctrl+C so the zero velocity still goes out
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = HealInit()
    try:
        # 1. nobody else may command the robot
        node.spin_for(0.5)
        others = node.get_publishers_info_by_topic(CMD_TOPIC)
        if others:
            names = sorted({p.node_name for p in others})
            print(f"ERROR: {names} already publish(es) to {CMD_TOPIC}.")
            print("Close it first (e.g. pkill -INT -f heal_dls_ik.py / close the teleop). Not moving.")
            return
        node.pub = node.create_publisher(Float64MultiArray, CMD_TOPIC, 10)

        # 2. wait for joints + URDF
        t0 = time.monotonic()
        while (node.js is None or node.urdf is None) and time.monotonic() - t0 < 10.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.js is None:
            print(f"ERROR: no full arm message on {JOINT_STATES_TOPIC} - is the robot launch running?")
            return

        target = np.array([INIT_JOINTS[j] for j in JOINT_ORDER])
        q = node.q_now()
        print("\n joint     now [deg]   target [deg]   move [deg]")
        for j, a, b in zip(JOINT_ORDER, q, target):
            print(f" {j:7s} {math.degrees(a):10.2f} {math.degrees(b):13.2f} {math.degrees(b - a):+11.2f}")
        if node.urdf:
            print("\nFK target   :", fmt_pose(*fk(node.urdf, INIT_JOINTS)))
            print("FK now      :", fmt_pose(*fk(node.urdf, dict(zip(JOINT_ORDER, q)))))
        else:
            print(f"\n(no URDF on {ROBOT_DESCRIPTION_TOPIC} - skipping FK printout)")

        biggest = float(np.max(np.abs(target - q)))
        if biggest < TOL_RAD:
            print("\nAlready at INIT. Nothing to do.")
            return
        print(f"\nLargest joint move {math.degrees(biggest):.1f} deg, about "
              f"{biggest / MAX_JOINT_VEL + 1:.0f} s at {MAX_JOINT_VEL} rad/s. Keep the e-stop in reach.")
        input("Press Enter to move (Ctrl+C to cancel) ")

        # 3. move
        node.spin_for(0.05)
        ok = move(node, target)

        # 4. report
        node.spin_for(0.2)
        q = node.q_now()
        print(f"\n\n{'INIT reached.' if ok else 'INIT NOT reached.'}  "
              f"max joint error {math.degrees(float(np.max(np.abs(target - q)))):.2f} deg")
        if node.urdf:
            p_t, _ = fk(node.urdf, INIT_JOINTS)
            p_n, qt_n = fk(node.urdf, dict(zip(JOINT_ORDER, q)))
            print("FK now      :", fmt_pose(p_n, qt_n))
            print(f"position error {math.dist(p_t, p_n) * 1000:.1f} mm")
    except (KeyboardInterrupt, EOFError):
        print("\nCancelled.")
    finally:
        node.zero()
        time.sleep(0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
