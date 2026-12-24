#!/usr/bin/env python3
"""
franka_dls_ik.py - move the Franka FR3 to a target pose with utils/dls_velocity_commander.py.

    python3 franka/franka_dls_ik.py X Y Z QX QY QZ QW [MAX_RUNTIME_S]

    e.g. python3 franka/franka_dls_ik.py 0.45 0.0 0.40 1.0 0.0 0.0 0.0

Target = pose of TIP_LINK in BASE_LINK (metres, quaternion x y z w).
The commander runs in its classic mode (DLS IK toward the target, velocity-clipped).
The script exits when the commander reports goal_reached(), or after MAX_RUNTIME_S (default 30 s).
"""
from __future__ import annotations

import os
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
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


#for home position
#   position:
#     x: 0.3075333646397907
#     y: 0.000517652333133968
#     z: 0.4864385083215182
#   orientation:
#     x: 0.9999766711987857
#     y: -0.005849213673706785
#     z: -0.0031938637432072908
#     w: -0.0014976621731076026
"""
/bin/python franka/franka_dls_ik.py 0.3075333646397907 0.000517652333133968 0.4864385083215182 0.9999766711987857 -0.005849213673706785 -0.0031938637432072908 -0.0014976621731076026
"""
#for tearing position
#   position:
#     x: 0.4022321560564896
#     y: -0.24359735621940376
#     z: 0.6163552049613175
#   orientation:
#     x: 0.500499489020399
#     y: 0.517798338332828
#     z: -0.5157013437695306
#     w: 0.46415220170153476
"""
/bin/python franka/franka_dls_ik.py 0.4022321560564896 -0.24359735621940376 0.6163552049613175 0.500499489020399 0.517798338332828 -0.5157013437695306 0.46415220170153476
"""
#for vertical position
#   position:
#     x: 0.37953874645287095
#     y: -0.32527269377762347
#     z: 0.3477520891645813
#   orientation:
#     x: 0.7155014867156979
#     y: 0.6982853238968318
#     z: -0.019666303692363555
#     w: 0.008274384388109
"""
/bin/python franka/franka_dls_ik.py 0.37953874645287095 -0.32527269377762347 0.3477520891645813 0.7155014867156979 0.6982853238968318 -0.019666303692363555 0.008274384388109
"""


# position:
#   x: -1.139132703
#   y: -0.454136252
#   z: 0.545777062
# orientation:
#   x: -0.006173506
#   y: 0.022963474
#   z: 0.807725927
#   w: 0.589078427

"""
/bin/python franka/franka_dls_ik.py -1.139132703 -0.454136252 0.545777062 -0.006173506 0.022963474 0.807725927 0.589078427
"""
def main():
    if len(sys.argv) < 8:
        sys.exit(__doc__)
    target_pos = [float(v) for v in sys.argv[1:4]]
    target_quat = [float(v) for v in sys.argv[4:8]]
    max_runtime_s = float(sys.argv[8]) if len(sys.argv) > 8 else 30.0

    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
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
