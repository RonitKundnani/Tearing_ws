#!/usr/bin/env python3
"""ArUco marker pose -> "X Y Z QX QY QZ QW" ready to feed to the IK scripts.

For every marker seen it prints, once per REPORT frames (median over them):

  1. CAMERA  : marker pose in the camera colour optical frame
               (x right, y down, z forward).
  2. ROBOT   : the same pose in the robot base frame (Franka and/or HEAL)
  3. GRASP   : a gripper pose for that marker
               tool Z points INTO the marker (gripper approaches it),
               tool X = marker X, optionally raised by --hover along the
               marker normal.  Printed as a ready command line.

Quaternions are always printed x y z w (the order franka_dls_ik.py,
heal_dls_ik.py and franka_then_heal_point.py take).

Calibrations (camera = cam2 colour optical frame, quaternion w x y z):
  Franka : config/cam2_to_franka.yml
  HEAL   : config/cam2_to_heal.yml   (= franka_to_heal.yml x cam2_to_franka.yml)

Examples
  python3 camera/aruco_to_robot.py --ids 10 11                 # both robots
  python3 camera/aruco_to_robot.py --ids 10 --robot heal --hover 0.05
  python3 camera/aruco_to_robot.py --ids 10 --robot none       # camera frame only
"""

import argparse
import os
import sys

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from utils.paths import CAM2_TO_FRANKA, CAM2_TO_HEAL  # noqa: E402

IK_COMMAND = {
    'franka': 'python3 ' + os.path.join(ROOT, 'franka', 'franka_dls_ik.py'),
    'heal': 'python3 ' + os.path.join(ROOT, 'heal', 'heal_dls_ik.py'),
}
TOOL_FRAME = {'franka': 'fr3_hand_tcp', 'heal': 'rq_tool_tip'}
CALIB = {'franka': CAM2_TO_FRANKA, 'heal': CAM2_TO_HEAL}


# ---------------------------------------------------------------- maths
def quat_xyzw_to_rot(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_to_quat_xyzw(R):
    t = np.trace(R)
    if t > 0:
        s = 2.0 * np.sqrt(t + 1.0)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
             (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
        q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q      # keep w >= 0 for a stable printout


def mean_quat(quats):
    """Average of nearby quaternions (sign aligned, then normalised)."""
    quats = np.array(quats)
    ref = quats[0]
    aligned = np.array([q if np.dot(q, ref) >= 0 else -q for q in quats])
    q = aligned.mean(axis=0)
    return q / np.linalg.norm(q)


def load_cam_to_robot(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    if 'T_cam_to_robot' not in data:
        raise SystemExit(f'{path}: no T_cam_to_robot entry')
    t = np.array(data['T_cam_to_robot']['position'], float)
    w, x, y, z = data['T_cam_to_robot']['quaternion']          # file is w x y z
    T = np.eye(4)
    T[:3, :3] = quat_xyzw_to_rot([x, y, z, w])
    T[:3, 3] = t
    return T


def fmt_pose(p, q):
    return (f'{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}  '
            f'{q[0]:.4f} {q[1]:.4f} {q[2]:.4f} {q[3]:.4f}')


# ---------------------------------------------------------------- node
class ArucoToRobot(Node):

    def __init__(self, args):
        super().__init__('aruco_to_robot')
        self.args = args
        self.ids = set(args.ids) if args.ids else None
        robots = ['franka', 'heal'] if args.robot == 'both' else \
            [] if args.robot == 'none' else [args.robot]
        calib = {'franka': args.calib_franka, 'heal': args.calib_heal}
        self.T_cr = {r: load_cam_to_robot(calib[r]) for r in robots}

        h = args.size / 2
        self.object_points = np.array(
            [[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.frame_count = 0
        self.samples = {}           # id -> list of (p_cam, q_cam_xyzw)

        aruco_dict = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, args.dict))
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, params)

        self.create_subscription(CameraInfo, args.info_topic,
                                 self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, args.image_topic,
                                 self.image_cb, qos_profile_sensor_data)
        where = ', '.join(f'{r} via {os.path.basename(calib[r])}' for r in robots) \
            or 'camera frame only'
        self.get_logger().info(f'Waiting for images. Output: {where}')

    def info_cb(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.d, dtype=np.float64)

    def image_cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.K is None:
            self.show(frame, 'Waiting for camera_info', (0, 0, 255))
            return

        grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(grey)
        seen = []
        if ids is not None:
            for mid, c in zip(ids.flatten(), corners):
                mid = int(mid)
                if self.ids is not None and mid not in self.ids:
                    continue
                ok, rvec, tvec = cv2.solvePnP(
                    self.object_points, c.reshape(4, 2).astype(np.float32),
                    self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok:
                    continue
                R, _ = cv2.Rodrigues(rvec)
                self.samples.setdefault(mid, []).append(
                    (tvec.flatten(), rot_to_quat_xyzw(R)))
                cv2.drawFrameAxes(frame, self.K, self.D, rvec, tvec, self.args.size)
                seen.append(mid)

        self.frame_count += 1
        if self.frame_count >= self.args.report:
            self.report()
        text = f'Markers: {sorted(seen)}' if seen else 'No marker'
        self.show(frame, text, (0, 255, 0) if seen else (0, 0, 255))

    def report(self):
        print('=' * 78)
        if not self.samples:
            print('No marker seen in the last frames')
        for mid in sorted(self.samples):
            ps = np.array([s[0] for s in self.samples[mid]])
            qs = [s[1] for s in self.samples[mid]]
            p_cam = np.median(ps, axis=0)
            q_cam = mean_quat(qs)
            noise = ps.std(axis=0).max() * 1000
            # orientation spread: largest angle between a sample and the mean
            spread = max(np.degrees(2 * np.arccos(min(1.0, abs(np.dot(q, q_cam)))))
                         for q in qs)
            print(f'Marker {mid}  ({len(ps)}/{self.frame_count} frames, '
                  f'pos noise {noise:.1f} mm, orientation spread {spread:.1f} deg)')
            print(f'  CAMERA  X Y Z QX QY QZ QW : {fmt_pose(p_cam, q_cam)}')

            for robot, T in self.T_cr.items():
                R_m = T[:3, :3] @ quat_xyzw_to_rot(q_cam)
                p_m = T[:3, :3] @ p_cam + T[:3, 3]
                q_m = rot_to_quat_xyzw(R_m)
                tag = robot.upper()
                print(f'  {tag:6}  marker X Y Z QX QY QZ QW : {fmt_pose(p_m, q_m)}')

                # Gripper: tool Z into the marker = marker frame turned 180 deg about X
                R_g = R_m @ np.diag([1.0, -1.0, -1.0])
                p_g = p_m + R_m[:, 2] * self.args.hover   # back off along marker normal
                q_g = rot_to_quat_xyzw(R_g)
                tilt = np.degrees(np.arccos(np.clip(-R_g[2, 2], -1, 1)))
                print(f'  {tag:6}  GRASP  X Y Z QX QY QZ QW : {fmt_pose(p_g, q_g)}'
                      f'   ({TOOL_FRAME[robot]}, hover {self.args.hover*100:.0f} cm,'
                      f' tool Z {tilt:.0f} deg from straight down)')
                print(f'     -> {IK_COMMAND[robot]} {fmt_pose(p_g, q_g)}')
            if spread > 5:
                print('  !! orientation is jumping between frames: the marker is too small '
                      'or too oblique for a reliable angle; trust the position only')

        self.frame_count = 0
        self.samples = {}

    @staticmethod
    def show(frame, text, colour):
        cv2.putText(frame, text, (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
        cv2.imshow('ArUco -> robot', frame)
        cv2.waitKey(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ids', type=int, nargs='*', help='marker IDs to use (default: all)')
    ap.add_argument('--size', type=float, default=0.060,
                    help='black square side in metres (default 0.060)')
    ap.add_argument('--dict', default='DICT_4X4_50')
    ap.add_argument('--robot', choices=['both', 'franka', 'heal', 'none'], default='both')
    ap.add_argument('--calib-franka', default=CALIB['franka'],
                    help='yml with T_cam_to_robot (w x y z) for the Franka')
    ap.add_argument('--calib-heal', default=CALIB['heal'],
                    help='yml with T_cam_to_robot (w x y z) for HEAL')
    ap.add_argument('--hover', type=float, default=0.05,
                    help='grasp pose distance above the marker, metres (default 0.05)')
    ap.add_argument('--report', type=int, default=30, help='frames per printout')
    ap.add_argument('--image-topic', default='/camera/camera/color/image_raw')
    ap.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    args = ap.parse_args()

    rclpy.init()
    node = ArucoToRobot(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
