"""Find an ArUco marker with cam2 and work out where the gripper should go. Used by both grasp scripts."""
from __future__ import annotations

import math
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from utils.dls_velocity_commander import normalize_quaternion, quaternion_log_error
from utils.kinematics import quat_to_rot, rot_to_quat

MAX_SPREAD_DEG = 5.0        # refuse marker-based orientation if it jumps more than this
MARKER_SIZE = 0.060         # m  black square side of the printed markers: the ONE place to change it
MAX_MEDIAN_ERR = 0.004      # m  refuse if the median position is less certain than this
MAX_FRAME_JITTER = 0.030    # m  refuse if single frames jump more than this (unstable detection)



# ------------------------------------------------------------------ math
def load_cam_to_robot(path):
    with open(path) as f:
        d = yaml.safe_load(f)["T_cam_to_robot"]
    w, x, y, z = d["quaternion"]                                   # file order w x y z
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(normalize_quaternion(np.array([x, y, z, w], float)))
    T[:3, 3] = d["position"]
    return T


def mean_quat(qs):
    ref = qs[0]
    q = np.mean([q if np.dot(q, ref) >= 0 else -q for q in qs], axis=0)
    return q / np.linalg.norm(q)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def closer_variant(R, q_now):
    """R or R turned 180 deg about its Z, whichever is closer to q_now (parallel-gripper symmetry)."""
    best = None
    for Rv in (R, R @ rot_z(math.pi)):
        q = rot_to_quat(Rv)
        a = float(np.linalg.norm(quaternion_log_error(q, q_now)))
        if best is None or a < best[1]:
            best = (q, a, Rv)
    return best


AXES = {"x": (0, 1.0), "-x": (0, -1.0), "y": (1, 1.0), "-y": (1, -1.0), "z": (2, 1.0), "-z": (2, -1.0)}
MAX_AXIS_UNCERTAINTY_DEG = 5.0   # refuse a marker-axis hover if the median axis is less certain than this


def _median_axis(vs):
    a = np.median(vs, axis=0)
    return a / np.linalg.norm(a)


def marker_axis(R_cr, Rs_cam, name):
    """One marker axis in the robot base, robust to the frames whose pose flips (a marker facing the
    camera head-on has two near-equal tilt solutions): componentwise median of the per-frame axes.
    -> (unit vector, uncertainty deg = angle between the medians of the even and odd frames,
        share of frames within 10 deg of the median)."""
    i, sgn = AXES[name]
    vs = np.array([sgn * (R_cr @ R[:, i]) for R in Rs_cam])
    a = _median_axis(vs)
    unc = math.degrees(math.acos(max(-1.0, min(1.0, float(_median_axis(vs[0::2]) @ _median_axis(vs[1::2]))))))
    near = float(np.mean(vs @ a > math.cos(math.radians(10))))
    return a, unc, near


def hover_along_marker_axis(args, R_cr, Rs_cam, p_m, frame):
    """--hover-axis x/y/z: hover point = marker centre + hover along that marker axis. -> p_hover."""
    a, unc, near = marker_axis(R_cr, Rs_cam, args.hover_axis)
    up = math.degrees(math.acos(max(-1.0, min(1.0, float(a[2])))))
    print(f"  marker {args.hover_axis} axis in {frame}: {np.round(a, 3)} ({up:.0f} deg from straight up), "
          f"uncertain by ~{unc:.1f} deg (= {args.hover * math.sin(math.radians(unc)) * 1000:.1f} mm at the hover "
          f"point); {near * 100:.0f}% of frames within 10 deg")
    if unc > MAX_AXIS_UNCERTAINTY_DEG:
        sys.exit(f"refusing: the marker {args.hover_axis} axis is uncertain by {unc:.1f} deg "
                 f"(> {MAX_AXIS_UNCERTAINTY_DEG:.0f}) - use more --frames or tilt the marker slightly "
                 f"away from facing the camera head-on")
    return p_m + a * args.hover


def depth_point(st, corners):
    """Marker centre in the colour optical frame from aligned depth, or None."""
    dimg = st["depth"]
    if dimg is None:
        return None
    a, b_, c, d = corners
    # centre = intersection of the diagonals (a-c, b-d): exact centre of the square under perspective
    r, s_ = c - a, d - b_
    den = r[0] * s_[1] - r[1] * s_[0]
    centre = a + r * ((b_ - a)[0] * s_[1] - (b_ - a)[1] * s_[0]) / den if abs(den) > 1e-9 else corners.mean(axis=0)
    mask = np.zeros(dimg.shape[:2], np.uint8)
    cv2.fillConvexPoly(mask, np.round(corners).astype(np.int32), 1)
    vals = dimg[mask > 0].astype(float)
    vals = vals[vals > 0]
    if len(vals) < 10:
        return None
    z = float(np.median(vals)) / 1000.0                      # RealSense depth = z along the optical axis, mm
    xn, yn = cv2.undistortPoints(centre.reshape(1, 1, 2).astype(np.float64), st["K"], st["D"]).ravel()
    return np.array([xn * z, yn * z, z])


def plane_chooser(R_cr, plane):
    """Cost for picking the pose solution: vertical = marker normal horizontal, horizontal = normal up."""
    if plane == "vertical":
        return lambda R: abs(float((R_cr @ R[:, 2])[2]))
    if plane == "horizontal":
        return lambda R: 1.0 - float((R_cr @ R[:, 2])[2])
    return None


def check_ambiguity(args, amb):
    """Refuse to use the marker orientation when the pose is ambiguous and no --marker-plane was given."""
    uses_orientation = args.orient != "keep" or args.hover_axis != "approach"
    print(f"  pose ambiguity: {amb * 100:.0f}% of frames had two equally good orientations"
          + (f" -> resolved with --marker-plane {args.marker_plane}" if args.marker_plane != "auto" else ""))
    if args.marker_plane == "auto" and amb > 0.3 and uses_orientation:
        sys.exit("refusing: the marker orientation is ambiguous (seen small / head-on) - the axes may be tens of "
                 "degrees off. Say how the marker lies: --marker-plane vertical (standing up) or "
                 "--marker-plane horizontal (flat on the table), or use --orient keep with --hover-axis approach.")


# ------------------------------------------------------------------ detection
AMBIG_ANGLE_DEG = 15.0      # the two pose solutions of a frame differ by more than this ...
AMBIG_ERR_RATIO = 2.0       # ... and fit the corners about equally well -> that frame is ambiguous


DEPTH_TOPIC = "/camera/camera/aligned_depth_to_color/image_raw"


def detect_marker(marker_id, size, frames, image_topic, info_topic, dict_name, timeout=15.0, show=True,
                  choose=None, depth_topic=None):
    """Median pose of one marker in the camera optical frame.
    A square marker has TWO pose solutions (IPPE); seen small or head-on they fit almost equally well and
    the wrong one can win in every frame (orientation off by tens of degrees, position still right).
    choose(R_cam) -> cost picks between them (e.g. "the marker stands vertical"); without it the better
    corner fit wins.
    depth_topic (depth aligned to the colour image, uint16 mm): the POSITION is taken from the depth camera
    (marker centre pixel back-projected with the median depth inside the marker) instead of from the marker
    size - independent of the printed size and consistent with the depth-based cam2 calibration.
    The orientation always comes from the marker corners.
    -> (p, q_xyzw, per-axis std_m, spread_deg, n, per-frame rotations, ambiguous share)"""
    node = rclpy.create_node("aruco_grasp_detector")
    bridge = CvBridge()
    st = {"K": None, "D": None, "imgs": 0, "p": [], "q": [], "R": [], "amb": 0, "depth": None, "pnp": []}
    h = size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name)), params)

    def info_cb(m):
        st["K"] = np.array(m.k, float).reshape(3, 3)
        st["D"] = np.array(m.d, float)

    def img_cb(m):
        if st["K"] is None:
            return
        frame = bridge.imgmsg_to_cv2(m, desired_encoding="bgr8")
        st["imgs"] += 1
        corners, ids, _ = det.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        if ids is not None:
            for i, c in zip(ids.flatten(), corners):
                if int(i) != marker_id:
                    continue
                n_sol, rvecs, tvecs, errs = cv2.solvePnPGeneric(
                    obj, c.reshape(4, 2).astype(np.float32), st["K"], st["D"], flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if n_sol:
                    cands = [(cv2.Rodrigues(r)[0], r, t, float(np.ravel(e)[0]))
                             for r, t, e in zip(rvecs, tvecs, errs if errs is not None else [[0.0]] * n_sol)]
                    if len(cands) == 2:
                        (Ra, _, _, ea), (Rb, _, _, eb) = cands
                        diff = math.degrees(math.acos(max(-1.0, min(1.0, float(Ra[:, 2] @ Rb[:, 2])))))
                        if diff > AMBIG_ANGLE_DEG and max(ea, eb) < AMBIG_ERR_RATIO * max(min(ea, eb), 0.05):
                            st["amb"] += 1
                    if choose is not None:
                        R, rvec, tvec, _ = min(cands, key=lambda c_: choose(c_[0]))
                    else:
                        R, rvec, tvec, _ = min(cands, key=lambda c_: c_[3])
                    p_frame = tvec.flatten()
                    if depth_topic is not None:
                        p_d = depth_point(st, c.reshape(4, 2))
                        if p_d is None:
                            continue                       # no valid depth on the marker in this frame
                        st["pnp"].append(p_frame)
                        p_frame = p_d
                    q = rot_to_quat(R)
                    st["p"].append(p_frame)
                    st["q"].append(q if q[3] >= 0 else -q)
                    st["R"].append(R)
                    if show:
                        cv2.drawFrameAxes(frame, st["K"], st["D"], rvec, tvec, size)
        if show:
            cv2.putText(frame, f"ID {marker_id}: {len(st['p'])}/{frames}", (20, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.imshow("aruco grasp", frame)
            cv2.waitKey(1)

    node.create_subscription(CameraInfo, info_topic, info_cb, qos_profile_sensor_data)
    node.create_subscription(Image, image_topic, img_cb, qos_profile_sensor_data)
    if depth_topic is not None:
        node.create_subscription(Image, depth_topic,
                                 lambda m: st.__setitem__("depth", bridge.imgmsg_to_cv2(m)), qos_profile_sensor_data)
    t0 = time.monotonic()
    while len(st["p"]) < frames and time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    if show:
        cv2.destroyAllWindows()
        cv2.waitKey(1)
    if st["K"] is None:
        sys.exit(f"no camera_info on {info_topic}")
    if st["imgs"] == 0:
        sys.exit(f"no images on {image_topic}")
    if depth_topic is not None and st["depth"] is None:
        sys.exit(f"no depth images on {depth_topic} (enable align_depth in the camera launch, or --position aruco)")
    if len(st["p"]) < max(5, frames // 3):
        sys.exit(f"marker {marker_id} seen with valid {'depth' if depth_topic else 'pose'} in only "
                 f"{len(st['p'])} of {st['imgs']} images - not moving")
    ps = np.array(st["p"])
    p = np.median(ps, axis=0)
    if depth_topic is not None:
        p_pnp = np.median(np.array(st["pnp"]), axis=0)
        d = (np.linalg.norm(p_pnp) - np.linalg.norm(p)) * 1000
        print(f"  position from DEPTH camera. From the marker size ({size * 1000:.0f} mm) it would be "
              f"{abs(d):.0f} mm {'farther' if d > 0 else 'nearer'} -> printed square is really about "
              f"{size * np.linalg.norm(p) / np.linalg.norm(p_pnp) * 1000:.1f} mm")
    q = mean_quat(st["q"])
    spread = max(math.degrees(2 * math.acos(min(1.0, abs(float(np.dot(qq, q)))))) for qq in st["q"])
    return p, q, ps.std(axis=0), spread, len(ps), np.array(st["R"]), st["amb"] / len(ps)
