#!/usr/bin/env python3
"""
franka_axis_move_marker.py - move the Franka tool in a straight line along an axis of the ARUCO MARKER.

    python3 franka/franka_axis_move_marker.py +x 0.05                # 5 cm along the marker's +X
    python3 franka/franka_axis_move_marker.py +x 0.05 --check-only   # find the marker and check, nothing moves
    python3 franka/franka_axis_move_marker.py +y 0.02 --speed 0.01    # 2 cm up along the page, slowly

Same as axis_move.py, but the axis is the marker's and not the robot's. cam2 finds the marker first.
Marker axes: X red = to the right of the marker, Y green = up, Z blue = out of the page towards the camera.
Only the DIRECTION comes from the marker: the move starts where the tool is now, and the orientation is held.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from utils.marker_move import run  # noqa: E402
from utils.paths import CAM2_TO_FRANKA, FRANKA_URDF  # noqa: E402
from utils.robots import FRANKA  # noqa: E402

if __name__ == "__main__":
    run(FRANKA, FRANKA_URDF, CAM2_TO_FRANKA, __doc__, "franka_axis_move_marker")
