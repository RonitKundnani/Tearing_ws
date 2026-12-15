#!/usr/bin/env python3
"""
franka_dls_ik.py - move the Franka FR3 to a target pose with utils/dls_velocity_commander.py.

    python3 franka_dls_ik.py X Y Z QX QY QZ QW [MAX_RUNTIME_S]

    e.g. python3 franka_dls_ik.py 0.45 0.0 0.40 1.0 0.0 0.0 0.0

Target = pose of TIP_LINK in BASE_LINK (metres, quaternion x y z w).
The commander runs in its classic mode (DLS IK toward the target, velocity-clipped).
The script exits when the commander reports goal_reached(), or after MAX_RUNTIME_S (default 30 s).

Run 
/bin/python utils/franka_dls_ik.py  0.3834 0.3834 0.6379 0.6564 0.2982 -0.2299 0.6536
"""
from __future__ import annotations
#   position:
#     x: 0.38345230928648716
#     y: -0.13342495360133194
#     z: 0.6379487483956724
#   orientation:
#     x: 0.6564168999216115
#     y: 0.29824928840427073
#     z: -0.22998721589233553
#     w: 0.6536590058966061



import os
import sys
import time

import rclpy

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from utils.dls_velocity_commander import DLSVelocityCommander  # noqa: E402

# Franka config (same topics as franka_refill.py)
ROBOT_NS = "/NS_1"
BASE_LINK = "fr3_link0"
TIP_LINK = "fr3_hand_tcp"
JOINT_NAMES = [f"fr3_joint{i}" for i in range(1, 8)]

MAX_CARTESIAN_VEL = 0.03   # m/s
MAX_ANGULAR_VEL = 0.10     # rad/s
DLS_DAMPING = 0.05


def main():
    if len(sys.argv) < 8:
        sys.exit(__doc__)
    target_pos = [float(v) for v in sys.argv[1:4]]
    target_quat = [float(v) for v in sys.argv[4:8]]
    max_runtime_s = float(sys.argv[8]) if len(sys.argv) > 8 else 30.0

    rclpy.init()
    node = DLSVelocityCommander(
        robot_id="franka",
        base_link=BASE_LINK,
        tip_link=TIP_LINK,
        joint_names=JOINT_NAMES,
        target_pos=target_pos,
        target_quat=target_quat,
        joint_state_topic=ROBOT_NS + "/franka/joint_states",
        velocity_command_topic=ROBOT_NS + "/joint_velocity_controller/commands",
        robot_description_topic=ROBOT_NS + "/robot_description",
        max_cartesian_vel=MAX_CARTESIAN_VEL,
        max_angular_vel=MAX_ANGULAR_VEL,
        dt=0.01,
        damping=DLS_DAMPING,
    )

    t_start = None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)

            # start the clock once the commander is actually running (KDL + joint states in)
            if t_start is None:
                if node.current_pose is not None:
                    t_start = time.monotonic()
                continue

            if node.goal_reached():
                node.get_logger().info(f"Goal reached: {node.current_pose['position'].round(4).tolist()}")
                break
            if time.monotonic() - t_start > max_runtime_s:
                node.get_logger().warn(f"Max runtime {max_runtime_s:.1f} s reached, stopping.")
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_zero_velocity()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
