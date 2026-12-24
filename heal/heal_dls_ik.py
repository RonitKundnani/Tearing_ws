#!/usr/bin/env python3
# dual_dls_velocity_commander_ros2.py

from __future__ import annotations
import sys
import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
    qos_profile_sensor_data,
)

from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from urdf_parser_py.urdf import URDF
from kdl_parser_py.urdf import treeFromUrdfModel
import PyKDL as kdl


# =========================
# Quaternion / SO(3) utils
# =========================

def normalize_quaternion(q_xyzw: np.ndarray) -> np.ndarray:
    q = np.array(q_xyzw, dtype=float).reshape(4,)
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    return q / n


def quaternion_multiply(q1_xyzw: np.ndarray, q2_xyzw: np.ndarray) -> np.ndarray:
    x1, y1, z1, w1 = q1_xyzw
    x2, y2, z2, w2 = q2_xyzw
    x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
    z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
    w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    return np.array([x, y, z, w], dtype=float)


def quaternion_log_error(q_target_xyzw: np.ndarray, q_current_xyzw: np.ndarray) -> np.ndarray:
    q1 = normalize_quaternion(q_target_xyzw)
    q2 = normalize_quaternion(q_current_xyzw)

    q2_inv = np.array([-q2[0], -q2[1], -q2[2], q2[3]], dtype=float)
    q_err = quaternion_multiply(q1, q2_inv)
    q_err = normalize_quaternion(q_err)

    # shortest-arc convention
    if q_err[3] < 0.0:
        q_err *= -1.0

    w = float(np.clip(q_err[3], -1.0, 1.0))
    angle = 2.0 * math.acos(w)

    if angle < 1e-6:
        return np.zeros(3, dtype=float)

    s = math.sin(angle / 2.0)
    axis = q_err[:3] / max(s, 1e-12)
    return angle * axis


# =========================
# DLS Velocity Commander
# =========================

class DLSVelocityCommander(Node):
    def __init__(
        self,
        *,
        robot_id: str,
        base_link: str,
        tip_link: str,
        joint_names: list[str],
        target_pos: list[float],
        target_quat: list[float],
        joint_state_topic: str,
        velocity_command_topic: str,
        robot_description_topic: str = "/robot_description",
        ee_pose_topic: str | None = None,
        ee_pose_is_stamped: bool = True,
        custom_ds=None,                    # fn(pos_xyz)->twist[6]
        max_cartesian_vel: float = 0.05,
        max_angular_vel: float = 0.05,
        dt: float = 0.01,
        damping: float = 0.1,
        coordinated_sync_mode: bool = False,
        virtual_pose_fn=None,
        virtual_goal=None,
        max_runtime_s: float = 25.0,
    ):
        super().__init__(f"dls_velocity_commander_{robot_id}")

        self.robot_id = robot_id
        self.base_link = base_link
        self.tip_link = tip_link

        self.dt = float(dt)
        self.damping = float(damping)

        self.max_cartesian_vel = float(max_cartesian_vel)
        self.max_angular_vel = float(max_angular_vel)
        self.custom_ds = custom_ds

        # thresholds (same as your ROS1)
        self.pos_thresh = 0.003
        self.ori_thresh = 0.005

        # coordinated sync fields (kept)
        self.coordinated_sync_mode = bool(coordinated_sync_mode)
        self.get_virtual_pose_fn = virtual_pose_fn
        self._virtual_goal = virtual_goal
        self.virtual_pos_thresh = 0.002
        self.virtual_ori_thresh = 0.005

        self.sync_mode = False
        self.partner: DLSVelocityCommander | None = None

        self.q_dA = None
        self.q_dB = None
        self.r_A = None
        self.r_B = None

        # ROS pub
        self.pub = self.create_publisher(Float64MultiArray, velocity_command_topic, 1)

        # state
        self.joint_names_ordered = list(joint_names)
        self.current_joint_state: np.ndarray | None = None
        self.current_pose = None

        # QoS FIX 1: joint_states is typically SensorDataQoS (BEST_EFFORT)
        self.create_subscription(
            JointState, joint_state_topic, self.joint_state_callback, qos_profile_sensor_data
        )

        # optional ee pose
        self.ee_pose_topic = ee_pose_topic
        if self.ee_pose_topic:
            msg_type = PoseStamped if ee_pose_is_stamped else Pose
            self.create_subscription(msg_type, self.ee_pose_topic, self.ee_pose_callback, 10)

        # KDL deferred init
        self._kdl_ready = False
        self.chain = None
        self.n_joints = 0
        self.fk_solver = None
        self.jac_solver = None

        # QoS FIX 2: robot_description is often latched/transient_local
        robot_desc_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._robot_desc_sub = self.create_subscription(
            String, robot_description_topic, self._robot_description_cb, robot_desc_qos
        )

        # target frame
        self.target_pos_kdl = kdl.Vector(*target_pos)
        qx, qy, qz, qw = normalize_quaternion(np.array(target_quat, dtype=float))
        self.target_quat_xyzw = np.array([qx, qy, qz, qw], dtype=float)
        self.target_rot_kdl = kdl.Rotation.Quaternion(qx, qy, qz, qw)
        self.target_frame = kdl.Frame(self.target_rot_kdl, self.target_pos_kdl)

        # timers
        self._timer = self.create_timer(self.dt, self._on_timer)
        self._status_timer = self.create_timer(2.0, self._status_tick)

        self._zero_published = False
        self._last_dq_norm = None
        self._converged = False
        self._start_time = self.get_clock().now()
        self._best_pos_error = float("inf")
        self._last_improve_time = self._start_time
        self._consecutive_pos_ok = 0

        self.max_runtime_s = float(max_runtime_s)
        self.pos_settle_cycles = 15
        self.stall_timeout_s = 6.0
        self.stall_pos_thresh = 0.012

        self.get_logger().info(
            f"[{self.robot_id}] Started. Waiting for /robot_description + /joint_states..."
        )

    # ------------------------
    # Debug status
    # ------------------------

    def _status_tick(self):
        kdl_s = "READY" if self._kdl_ready else "WAIT"
        js_s = "OK" if self.current_joint_state is not None else "WAIT"
        self.get_logger().info(
            f"[{self.robot_id}] status: KDL={kdl_s}, joint_state={js_s}, n_joints={self.n_joints}, last|dq|={self._last_dq_norm}"
        )

    # ---------------------------------
    # URDF -> KDL once
    # ---------------------------------

    def _robot_description_cb(self, msg: String):
        if self._kdl_ready:
            return

        urdf_xml = msg.data
        if not urdf_xml or "<robot" not in urdf_xml:
            self.get_logger().error("Got /robot_description but it doesn't look like URDF XML.")
            return

        try:
            robot = URDF.from_xml_string(urdf_xml)
            ok, tree = treeFromUrdfModel(robot)
            if not ok:
                self.get_logger().error("Failed to construct KDL tree from URDF.")
                return

            chain = tree.getChain(self.base_link, self.tip_link)
            n = int(chain.getNrOfJoints())
            if n <= 0:
                self.get_logger().error(
                    f"KDL chain has 0 joints. Check base_link='{self.base_link}' and tip_link='{self.tip_link}'."
                )
                return

            self.chain = chain
            self.n_joints = n
            self.fk_solver = kdl.ChainFkSolverPos_recursive(self.chain)
            self.jac_solver = kdl.ChainJntToJacSolver(self.chain)

            self._kdl_ready = True
            self.get_logger().info(f"[{self.robot_id}] KDL READY. Chain joints={self.n_joints}.")
            # stop listening after success
            self.destroy_subscription(self._robot_desc_sub)

        except Exception as e:
            self.get_logger().error(f"Exception creating KDL from URDF: {e}")

    # ------------------------
    # Callbacks
    # ------------------------

    def ee_pose_callback(self, msg):
        pose = msg.pose if isinstance(msg, PoseStamped) else msg
        pos = pose.position
        ori = pose.orientation
        quat = normalize_quaternion(np.array([ori.x, ori.y, ori.z, ori.w], dtype=float))
        self.current_pose = {
            "position": np.array([pos.x, pos.y, pos.z], dtype=float),
            "rotation_kdl": kdl.Rotation.Quaternion(*quat),
            "orientation_xyzw": quat,
        }

    def joint_state_callback(self, msg: JointState):
        name_to_index = {n: i for i, n in enumerate(msg.name)}
        try:
            q = [msg.position[name_to_index[jn]] for jn in self.joint_names_ordered]
            self.current_joint_state = np.array(q, dtype=float)
        except KeyError as e:
            self.get_logger().warn(f"[{self.robot_id}] Joint name missing in JointState: {e}")

    # ------------------------
    # Stop
    # ------------------------

    def publish_zero_velocity(self):
        if self._zero_published or (self.n_joints <= 0):
            return
        msg = Float64MultiArray()
        msg.data = [0.0] * self.n_joints
        self.pub.publish(msg)
        self._zero_published = True
        self.get_logger().info(f"[{self.robot_id}] Published zero velocity.")

    # ------------------------
    # Convergence
    # ------------------------

    def _fk_pose(self) -> tuple[np.ndarray, np.ndarray] | tuple[None, None]:
        if (not self._kdl_ready) or (self.current_joint_state is None):
            return None, None

        q_kdl = kdl.JntArray(self.n_joints)
        for i in range(self.n_joints):
            q_kdl[i] = float(self.current_joint_state[i])

        frame = kdl.Frame()
        self.fk_solver.JntToCart(q_kdl, frame)
        pos = np.array([frame.p.x(), frame.p.y(), frame.p.z()], dtype=float)
        quat_xyzw = normalize_quaternion(np.array(frame.M.GetQuaternion(), dtype=float))
        return pos, quat_xyzw

    def has_converged(self) -> bool:
        current_pos, current_quat = self._fk_pose()
        if current_pos is None:
            return False

        target_pos = np.array([self.target_pos_kdl.x(), self.target_pos_kdl.y(), self.target_pos_kdl.z()], dtype=float)
        pos_error = float(np.linalg.norm(current_pos - target_pos))
        ori_error = float(np.linalg.norm(
            quaternion_log_error(self.target_quat_xyzw, current_quat)
        ))
        # Stop criterion requested by caller: position convergence.
        return pos_error < self.pos_thresh

    def _current_position_error(self) -> float | None:
        current_pos, _ = self._fk_pose()
        if current_pos is None:
            return None

        target_pos = np.array([self.target_pos_kdl.x(), self.target_pos_kdl.y(), self.target_pos_kdl.z()], dtype=float)
        return float(np.linalg.norm(current_pos - target_pos))

    # ------------------------
    # Core DLS IK
    # ------------------------

    def compute_dls_ik(self, q_current: kdl.JntArray) -> np.ndarray:
        if not self._kdl_ready:
            return np.zeros(self.n_joints, dtype=float)

        # FK (since ee_pose_topic is None in your usage)
        current_frame = kdl.Frame()
        self.fk_solver.JntToCart(q_current, current_frame)

        current_pos = np.array([current_frame.p.x(), current_frame.p.y(), current_frame.p.z()], dtype=float)
        current_quat_xyzw = normalize_quaternion(np.array(current_frame.M.GetQuaternion(), dtype=float))

        # linear error
        linear_vec = self.target_frame.p - kdl.Vector(*current_pos)
        linear = np.array([linear_vec.x(), linear_vec.y(), linear_vec.z()], dtype=float)

        # hemisphere continuity
        tgt = self.target_quat_xyzw
        cur = current_quat_xyzw
        if float(np.dot(tgt, cur)) < 0.0:
            tgt = -tgt
            self.target_quat_xyzw = tgt
            self.target_rot_kdl = kdl.Rotation.Quaternion(*tgt)
            self.target_frame = kdl.Frame(self.target_rot_kdl, self.target_pos_kdl)

        angular = quaternion_log_error(self.target_quat_xyzw, cur)

        # clip
        n_lin = float(np.linalg.norm(linear))
        if n_lin > self.max_cartesian_vel:
            linear = (linear / max(n_lin, 1e-12)) * self.max_cartesian_vel

        n_ang = float(np.linalg.norm(angular))
        if n_ang > self.max_angular_vel:
            angular = (angular / max(n_ang, 1e-12)) * self.max_angular_vel

        e = np.concatenate([linear, angular], axis=0)  # (6,)

        # Jacobian
        jac = kdl.Jacobian(self.n_joints)
        self.jac_solver.JntToJac(q_current, jac)
        J = np.array([[jac[i, j] for j in range(self.n_joints)] for i in range(6)], dtype=float)

        # DLS
        lam2 = self.damping ** 2
        A = J @ J.T + lam2 * np.eye(6)
        try:
            A_inv = np.linalg.inv(A)
        except np.linalg.LinAlgError:
            self.get_logger().error(f"[{self.robot_id}] DLS inversion failed!")
            return np.zeros(self.n_joints, dtype=float)

        dq = (J.T @ A_inv) @ e
        return dq

    # ------------------------
    # Control loop
    # ------------------------

    def _on_timer(self):
        # if you never received robot_description or joint_states, we just wait (status timer prints why)
        if (not self._kdl_ready) or (self.current_joint_state is None):
            return

        now = self.get_clock().now()
        pos_error = self._current_position_error()
        if pos_error is not None:
            if pos_error < self._best_pos_error - 1e-4:
                self._best_pos_error = pos_error
                self._last_improve_time = now

            if pos_error < self.pos_thresh:
                self._consecutive_pos_ok += 1
            else:
                self._consecutive_pos_ok = 0

            if self._consecutive_pos_ok >= self.pos_settle_cycles:
                if not self._converged:
                    self._converged = True
                    self.publish_zero_velocity()
                    self.get_logger().info(
                        f"[{self.robot_id}] Position converged (err={pos_error:.4f} m). Exiting IK node."
                    )
                    rclpy.shutdown()
                return

            stall_age_s = (now - self._last_improve_time).nanoseconds / 1e9
            if stall_age_s > self.stall_timeout_s and pos_error < self.stall_pos_thresh:
                if not self._converged:
                    self._converged = True
                    self.publish_zero_velocity()
                    self.get_logger().warn(
                        f"[{self.robot_id}] Near-target stall accepted (err={pos_error:.4f} m, no improvement for {stall_age_s:.1f}s). Exiting IK node."
                    )
                    rclpy.shutdown()
                return

        runtime_s = (now - self._start_time).nanoseconds / 1e9
        if runtime_s > self.max_runtime_s:
            if not self._converged:
                self._converged = True
                self.publish_zero_velocity()
                self.get_logger().warn(
                    f"[{self.robot_id}] Max runtime {self.max_runtime_s:.1f}s reached. Exiting IK node."
                )
                rclpy.shutdown()
            return

        if self.has_converged():
            if not self._converged:
                self._converged = True
                self.publish_zero_velocity()
                self.get_logger().info(f"[{self.robot_id}] Target position converged. Exiting IK node.")
                rclpy.shutdown()
            return

        # Build q
        q_kdl = kdl.JntArray(self.n_joints)
        for i in range(self.n_joints):
            q_kdl[i] = float(self.current_joint_state[i])

        dq = self.compute_dls_ik(q_kdl)

        self._last_dq_norm = float(np.linalg.norm(dq))

        msg = Float64MultiArray()
        msg.data = dq.tolist()
        self.pub.publish(msg)


def main():
    # without this, Ctrl+C shuts ROS down before the zero velocity goes out and the arm keeps moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    node = DLSVelocityCommander(
        robot_id="robotA",
        base_link="base_link",
        tip_link="rq_tool_tip",
        # YOUR joint_states names are: joint1..joint6 (order can be anything; we reorder)
        joint_names=["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
        target_pos=list(map(float, sys.argv[1:4])),
        target_quat=list(map(float, sys.argv[4:8])),
        joint_state_topic="/joint_states",
        velocity_command_topic="/velocity_controller/commands",
        robot_description_topic="/robot_description",
        ee_pose_topic=None,
        ee_pose_is_stamped=False,
        max_cartesian_vel=0.04,
        max_angular_vel=0.04,
        dt=0.01,
        damping=0.1,
        max_runtime_s=float(sys.argv[8]) if len(sys.argv) > 8 else 25.0,
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_zero_velocity()
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
