#!/usr/bin/env python3
"""Detect the two fixed A4-stand markers (DICT_4X4_50, IDs 10 and 11)."""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

IMAGE_TOPIC = '/camera/camera/color/image_raw'
ARUCO_DICT = cv2.aruco.DICT_4X4_50
LEFT_ID = 10    # left pocket
RIGHT_ID = 11   # right pocket
MARKER_NAMES = {LEFT_ID: 'Left', RIGHT_ID: 'Right'}


class ArucoDetection(Node):

    def __init__(self):
        super().__init__('aruco_detection')

        self.bridge = CvBridge()
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)

        # Support both newer (4.7+) and older OpenCV versions
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.parameters = cv2.aruco.DetectorParameters()
        else:
            self.parameters = cv2.aruco.DetectorParameters_create()

        # Sub-pixel corners give steadier marker centres
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(
                self.aruco_dict, self.parameters)
        else:
            self.detector = None

        self.subscription = self.create_subscription(
            Image, IMAGE_TOPIC, self.image_callback, qos_profile_sensor_data)

        self.get_logger().info(
            f'ArUco detection started, looking for IDs {LEFT_ID} and {RIGHT_ID}')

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
            int(marker_id): marker_corners.reshape(4, 2)
            for marker_id, marker_corners in zip(ids.flatten(), corners)
            if int(marker_id) in MARKER_NAMES
        }

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as error:
            self.get_logger().error(str(error))
            return

        markers = self.detect(frame)

        for marker_id, corners in sorted(markers.items()):
            centre = np.mean(corners, axis=0)
            u, v = int(round(centre[0])), int(round(centre[1]))
            name = MARKER_NAMES[marker_id]

            print(f'{name} marker | ID: {marker_id} | Centre: ({u}, {v})')

            outline = np.round(corners).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(frame, [outline], True, (0, 255, 0), 2)
            cv2.circle(frame, (u, v), 3, (0, 0, 255), -1)

            # Left label sits above its marker, right label below,
            # so the two do not overlap
            label_v = v - 20 if marker_id == LEFT_ID else v + 35
            cv2.putText(frame, f'{name} ID: {marker_id}', (u - 40, label_v),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        missing = [i for i in MARKER_NAMES if i not in markers]
        if missing:
            text = 'Waiting for marker ' + ' and '.join(map(str, missing))
            colour = (0, 0, 255)
        else:
            text = 'Both markers detected'
            colour = (0, 255, 0)

        cv2.putText(frame, text, (20, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)

        cv2.imshow('RealSense ArUco Detection', frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetection()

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