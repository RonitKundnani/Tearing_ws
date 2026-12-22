#!/usr/bin/env python3
"""3D pose of the A4-stand markers (DICT_4X4_50, IDs 10 and 11).

Positions are in metres in the camera's colour optical frame:
x = right, y = down, z = forward (away from the camera).
The X, Y and Z distances are measured from the left marker to the right one.
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

IMAGE_TOPIC = '/camera/camera/color/image_raw'
INFO_TOPIC = '/camera/camera/color/camera_info'

ARUCO_DICT = cv2.aruco.DICT_4X4_50
LEFT_ID = 10
RIGHT_ID = 11
MARKER_NAMES = {LEFT_ID: 'Left', RIGHT_ID: 'Right'}

MARKER_SIZE = 0.020     # black square side in metres: measure your print!
REPORT_FRAMES = 30      # print one result per this many frames

# Marker corners in the marker's own frame, in the order OpenCV returns them:
# top-left, top-right, bottom-right, bottom-left
H = MARKER_SIZE / 2
OBJECT_POINTS = np.array(
    [[-H, H, 0], [H, H, 0], [H, -H, 0], [-H, -H, 0]], dtype=np.float32)


class ArucoPose(Node):

    def __init__(self):
        super().__init__('aruco_pose')

        self.bridge = CvBridge()
        self.K = None           # camera matrix
        self.D = None           # lens distortion
        self.frame_count = 0
        self.samples = {i: [] for i in MARKER_NAMES}
        self.gaps = []
        self.offsets = []       # right minus left, per frame

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)

        # Support both newer (4.7+) and older OpenCV versions
        new_api = hasattr(cv2.aruco, 'ArucoDetector')
        if new_api:
            self.parameters = cv2.aruco.DetectorParameters()
        else:
            self.parameters = cv2.aruco.DetectorParameters_create()
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = (
            cv2.aruco.ArucoDetector(self.aruco_dict, self.parameters)
            if new_api else None)

        self.create_subscription(
            CameraInfo, INFO_TOPIC, self.info_callback, qos_profile_sensor_data)
        self.create_subscription(
            Image, IMAGE_TOPIC, self.image_callback, qos_profile_sensor_data)

        self.get_logger().info('Started, waiting for camera_info and images')

    def info_callback(self, msg):
        if self.K is None:
            self.get_logger().info(
                f'Camera calibration received ({msg.width}x{msg.height})')
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.d, dtype=np.float64)

    def detect(self, frame):
        """Return {marker_id: 4x2 corner array} for the stand markers only."""
        grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(grey)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                grey, self.aruco_dict, parameters=self.parameters)
        if ids is None:
            return {}
        return {
            int(i): c.reshape(4, 2)
            for i, c in zip(ids.flatten(), corners) if int(i) in MARKER_NAMES
        }

    def estimate_pose(self, corners):
        """Return (rvec, tvec) of a marker in the camera frame, or None."""
        ok, rvec, tvec = cv2.solvePnP(
            OBJECT_POINTS, corners.astype(np.float32), self.K, self.D,
            flags=cv2.SOLVEPNP_IPPE_SQUARE)
        return (rvec, tvec) if ok else None

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as error:
            self.get_logger().error(str(error))
            return

        if self.K is None:
            self.show(frame, 'Waiting for camera_info', (0, 0, 255))
            return

        poses = {}
        for marker_id, corners in self.detect(frame).items():
            pose = self.estimate_pose(corners)
            if pose is None:
                continue
            poses[marker_id] = pose
            self.samples[marker_id].append(pose[1].flatten())
            self.draw_marker(frame, marker_id, corners, *pose)

        if LEFT_ID in poses and RIGHT_ID in poses:
            self.gaps.append(
                np.linalg.norm(poses[LEFT_ID][1] - poses[RIGHT_ID][1]))
            self.offsets.append(
                (poses[RIGHT_ID][1] - poses[LEFT_ID][1]).flatten())

        self.frame_count += 1
        if self.frame_count >= REPORT_FRAMES:
            self.report()

        missing = [i for i in MARKER_NAMES if i not in poses]
        if missing:
            self.show(frame, 'Waiting for marker '
                      + ' and '.join(map(str, missing)), (0, 0, 255))
        else:
            self.show(frame, 'Both markers detected', (0, 255, 0))

    def report(self):
        """Print the median over the last frames, then start again."""
        print('-' * 66)
        for marker_id, name in MARKER_NAMES.items():
            points = np.array(self.samples[marker_id])
            seen = f'seen {len(points)}/{self.frame_count}'
            if len(points) == 0:
                print(f'{name:5} ID {marker_id} | not detected')
                continue
            x, y, z = np.median(points, axis=0)
            noise = points.std(axis=0).max() * 1000
            print(f'{name:5} ID {marker_id} | x={x:+.4f} y={y:+.4f} '
                  f'z={z:+.4f} m | noise {noise:.1f} mm | {seen}')
        if self.gaps:
            print(f'Gap between marker centres: '
                  f'{np.median(self.gaps) * 1000:.1f} mm')
            # Only reached when both markers were seen in the same frame
            dx, dy, dz = np.median(self.offsets, axis=0) * 1000
            print(f'X distance: {abs(dx):.1f} mm (right marker is '
                  f'{"right" if dx >= 0 else "left"} of left marker)')
            print(f'Y distance: {abs(dy):.1f} mm (right marker is '
                  f'{"below" if dy >= 0 else "above"} left marker)')
            print(f'Z distance: {abs(dz):.1f} mm (right marker is '
                  f'{"farther than" if dz >= 0 else "nearer than"} left marker)')

        self.frame_count = 0
        self.samples = {i: [] for i in MARKER_NAMES}
        self.gaps = []
        self.offsets = []

    def draw_marker(self, frame, marker_id, corners, rvec, tvec):
        outline = np.round(corners).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(frame, [outline], True, (0, 255, 0), 1)
        # Axes: red = marker x, green = marker y, blue = out of the marker
        cv2.drawFrameAxes(frame, self.K, self.D, rvec, tvec, MARKER_SIZE)
        u, v = np.round(corners.mean(axis=0)).astype(int)
        label_v = v - 35 if marker_id == LEFT_ID else v + 45
        cv2.putText(frame, f'ID {marker_id} z={tvec[2, 0]:.3f}m',
                    (int(u) - 50, int(label_v)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 0), 2)

    @staticmethod
    def show(frame, text, colour):
        cv2.putText(frame, text, (20, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
        cv2.imshow('ArUco Pose', frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoPose()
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