#!/usr/bin/env python3
"""
heal_rotate_marker.py - rotate the HEAL tool about an axis of the ARUCO MARKER, without moving the tip.

    python3 heal/heal_rotate_marker.py +z 20                # +20 deg about the marker's Z (out of the page)
    python3 heal/heal_rotate_marker.py +z 20 --check-only   # find the marker and check, nothing moves
    python3 heal/heal_rotate_marker.py +x 10                # about the marker's X instead

Same as heal_rotate.py, but the axis is the marker's and not the robot's. cam2 finds the marker first.
Marker axes: X red = to the right of the marker, Y green = up, Z blue = out of the page towards the camera.
Seen by cam2, + about Z turns counter-clockwise and - clockwise.

Only the DIRECTION of the axis comes from the marker. The axis passes through the tip, so the tip stays where it is.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from heal import heal_rotate  # noqa: E402
from utils.marker_rotate import run  # noqa: E402
from utils.paths import CAM2_TO_HEAL  # noqa: E402
from utils.robots import HEAL  # noqa: E402

if __name__ == "__main__":
    run(HEAL, heal_rotate, CAM2_TO_HEAL, __doc__, "heal_rotate_marker", ["rq_tool_tip"])
