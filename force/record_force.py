#!/usr/bin/env python3
"""Record the force on Franka's hand and plot it. Only listens: it never moves a robot.

The reading is zeroed first, then everything is saved until Ctrl+C (or --time seconds):
    logs/force_<time>[_<name>].csv    every sample
    logs/force_<time>[_<name>].png    force and hand travel over time

    python3 force/record_force.py
    python3 force/record_force.py --name lift --time 30
"""
import argparse
import csv
import math
import os
import re
import signal
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

STATE = "/NS_1/franka_robot_state_broadcaster"
WRENCH_TOPIC = f"{STATE}/external_wrench_in_base_frame"
POSE_TOPIC = f"{STATE}/current_pose"

WAIT = 10.0             # s   wait this long for the first message
LOST = 1.0              # s   no message for this long = connection lost
MAX_ZERO_NOISE = 0.3    # N   more than this while zeroing = something touches the hand
MAX_ZERO_MOVE = 0.002   # m   more than this while zeroing = the arm is moving
WARN_FORCE = 30.0       # N   Franka's own safety stop is set at about 40 N
DROP_WINDOW = 0.05      # s   a tear or slip shows as a force drop inside this time
SMOOTH = 0.02           # s   average used for the maximum and the drop


class Recorder:
    """Collects (time, force xyz, torque xyz) and (time, position xyz); times are the robot's own."""

    def __init__(self):
        self.node = rclpy.create_node("force_recorder")
        self.wrench, self.pose = [], []
        self.last = None        # when the last force message arrived
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(WrenchStamped, WRENCH_TOPIC, self._on_wrench, qos)
        self.node.create_subscription(PoseStamped, POSE_TOPIC, self._on_pose, qos)

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_wrench(self, msg):
        f, m = msg.wrench.force, msg.wrench.torque
        self.wrench.append((self._stamp(msg), f.x, f.y, f.z, m.x, m.y, m.z))
        self.last = time.monotonic()

    def _on_pose(self, msg):
        p = msg.pose.position
        self.pose.append((self._stamp(msg), p.x, p.y, p.z))

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.05)

    def lost(self):
        return time.monotonic() - self.last > LOST

    def clear(self):
        self.wrench, self.pose = [], []


def measure_zero(rec, seconds):
    """Average reading with nothing touching the hand. Exits if the arm moves or the force is not steady."""
    t0 = time.monotonic()
    while rec.last is None:
        if time.monotonic() - t0 > WAIT:
            sys.exit(f"no force messages on {WRENCH_TOPIC}\n"
                     f"Is the Franka launch running? ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', 'unset')}")
        rec.spin()
    print(f"Zeroing for {seconds:g} s: keep the arm still and do not touch it ...")
    rec.clear()
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        rec.spin()
        if rec.lost():
            sys.exit("the force messages stopped while zeroing")
    w = np.array(rec.wrench)[:, 1:]
    noise = float(w[:, :3].std(axis=0).max())
    if noise == 0.0:
        sys.exit("the force reading never changes, so it is not a real measurement")
    if noise > MAX_ZERO_NOISE:
        sys.exit(f"the force was not steady while zeroing (noise {noise:.2f} N): is something touching the hand?")
    if rec.pose:
        p = np.array(rec.pose)[:, 1:]
        moved = float(np.linalg.norm(np.ptp(p, axis=0)))
        if moved > MAX_ZERO_MOVE:
            sys.exit(f"the arm moved {moved * 1000:.1f} mm while zeroing: wait until it is still")
    return w.mean(axis=0), noise


def record(rec, zero, seconds):
    """Collect until --time, Ctrl+C or a lost connection; prints the force 4 times a second."""
    rec.clear()
    t0 = shown = time.monotonic()
    warned = False
    try:
        while seconds is None or time.monotonic() - t0 < seconds:
            rec.spin()
            if rec.lost():
                print("\nSTOPPED: the force messages stopped. Saving what was recorded.")
                return
            now = time.monotonic()
            if now - shown >= 0.25 and rec.wrench:
                shown = now
                f = np.array(rec.wrench[-20:])[:, 1:4].mean(axis=0) - zero[:3]
                total = float(np.linalg.norm(f))
                print(f"\r  {now - t0:6.1f} s   x {f[0]:+6.2f}   y {f[1]:+6.2f}   z {f[2]:+6.2f}   "
                      f"total {total:6.2f} N ", end="", flush=True)
                if total > WARN_FORCE and not warned:
                    warned = True
                    print(f"\n  WARNING: above {WARN_FORCE:g} N. Franka's own safety stop is at about 40 N.")
    except KeyboardInterrupt:
        pass
    print()


def process(rec, zero):
    """Arrays for the file: time from 0, zeroed force and torque, hand position, hand travel."""
    w = np.array(rec.wrench)
    w = w[np.argsort(w[:, 0], kind="stable")]
    t, load = w[:, 0], w[:, 1:] - zero
    if len(rec.pose) > 1:
        p = np.array(rec.pose)
        p = p[np.argsort(p[:, 0], kind="stable")]
        pos = np.column_stack([np.interp(t, p[:, 0], p[:, i]) for i in (1, 2, 3)])
    else:
        pos = np.full((len(t), 3), np.nan)
    travel = np.linalg.norm(pos - pos[0], axis=1) * 1000.0
    return t - t[0], load, pos, travel


def smooth(t, x):
    """Moving average over SMOOTH seconds, the same length as x."""
    n = max(1, int(round(SMOOTH * (len(t) - 1) / max(t[-1], 1e-9))))
    n = min(n, len(x))
    padded = np.pad(x, (n // 2, n - 1 - n // 2), mode="edge")
    return np.convolve(padded, np.ones(n) / n, mode="valid")


def biggest_drop(t, total):
    """(drop in N, time) of the fastest fall of the total force within DROP_WINDOW."""
    later = np.minimum(np.searchsorted(t, t + DROP_WINDOW), len(t) - 1)
    drop = total - total[later]
    i = int(np.argmax(drop))
    return float(drop[i]), float(t[i])


def save_csv(path, t, load, pos, travel):
    with open(path, "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["time_s", "fx_N", "fy_N", "fz_N", "total_N", "tx_Nm", "ty_Nm", "tz_Nm",
                      "x_m", "y_m", "z_m", "travel_mm"])
        for i in range(len(t)):
            row = [*load[i, :3], np.linalg.norm(load[i, :3]), *load[i, 3:], *pos[i], travel[i]]
            out.writerow([f"{t[i]:.4f}"] + [f"{v:.5f}" for v in row])


def save_plot(path, t, load, total, travel, title):
    import matplotlib
    matplotlib.use("Agg")       # draws to a file, no window needed
    import matplotlib.pyplot as plt

    ink, grey = "#191919", "#666666"
    has_pose = not np.isnan(travel).all()
    rows = 3 if has_pose else 2
    fig, axes = plt.subplots(rows, 1, sharex=True, figsize=(11, 2.9 * rows), layout="constrained")
    i = int(np.argmax(total))
    axes[0].plot(t, total, color=ink, lw=2)
    axes[0].plot(t[i], total[i], "o", color=ink, ms=8, mec="white", mew=2)
    right = t[i] > 0.8 * t[-1]
    axes[0].annotate(f"max {total[i]:.1f} N at {t[i]:.1f} s", (t[i], total[i]), color=ink, va="center",
                     xytext=(-10 if right else 10, 0), textcoords="offset points", ha="right" if right else "left")
    axes[0].set_ylabel("Total force (N)", color=grey)
    axes[0].set_ylim(0, max(1.0, 1.15 * float(total[i])))
    for k, (axis, color) in enumerate((("x", "#257de0"), ("y", "#f47230"), ("z", "#00b894"))):
        axes[1].plot(t, smooth(t, load[:, k]), color=color, lw=2, label=axis)
    axes[1].set_ylabel("Force by axis (N)", color=grey)
    axes[1].legend(loc="lower left", bbox_to_anchor=(0, 1), ncol=3, frameon=False, labelcolor=ink)
    if has_pose:
        axes[2].plot(t, travel, color=ink, lw=2)
        axes[2].set_ylabel("Hand travel (mm)", color=grey)
        axes[2].set_ylim(0, max(1.0, 1.1 * float(np.nanmax(travel))))
    axes[-1].set_xlabel("Time (s)", color=grey)
    for ax in axes:
        ax.grid(color="#e7e7e7", lw=1)
        ax.set_axisbelow(True)
        ax.tick_params(colors=grey, length=0)
        ax.margins(x=0.01)
        for side, line in ax.spines.items():
            line.set_visible(side == "bottom")
            line.set_color("#c2c2c2")
    fig.suptitle(title, color=ink)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def positive(text):
    value = float(text)
    if not (math.isfinite(value) and value > 0):
        raise argparse.ArgumentTypeError("must be more than 0")
    return value


def main():
    ap = argparse.ArgumentParser(description="Record and plot the force on Franka's hand. Nothing moves.")
    ap.add_argument("--time", type=positive, help="stop after this many seconds (default: until Ctrl+C)")
    ap.add_argument("--name", default="", help="added to the file names, e.g. lift")
    ap.add_argument("--zero-time", type=positive, default=2.0, help="seconds used to zero the reading (default 2)")
    a = ap.parse_args()
    name = re.sub(r"[^A-Za-z0-9-]+", "_", a.name).strip("_")

    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)     # closing the terminal also saves the recording
    signal.signal(signal.SIGHUP, stop)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    rec = Recorder()
    try:
        zero, noise = measure_zero(rec, a.zero_time)
        print(f"Zero: x {zero[0]:+.2f}  y {zero[1]:+.2f}  z {zero[2]:+.2f} N (noise {noise:.3f} N)")
        if not rec.pose:
            print(f"No hand position on {POSE_TOPIC}: recording the force only.")
        print("RECORDING" + (f" for {a.time:g} s" if a.time else "") + ". Ctrl+C stops and saves.")
        record(rec, zero, a.time)
    except KeyboardInterrupt:
        print("\nStopped before the recording started; nothing saved.")
        return
    finally:
        rec.node.destroy_node()
        rclpy.shutdown()

    if len(rec.wrench) < 2:
        sys.exit("nothing was recorded")
    t, load, pos, travel = process(rec, zero)
    total = smooth(t, np.linalg.norm(load[:, :3], axis=1))
    base = "force_" + time.strftime("%Y%m%d_%H%M%S") + (f"_{name}" if name else "")
    path = os.path.join(ROOT, "logs", base)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    save_csv(path + ".csv", t, load, pos, travel)

    i = int(np.argmax(total))
    drop, when = biggest_drop(t, total)
    rate = (len(t) - 1) / max(t[-1], 1e-9)
    print(f"Recorded {t[-1]:.1f} s, {len(t)} samples ({rate:.0f} per second)")
    print(f"  max force     {total[i]:.2f} N at {t[i]:.2f} s   "
          f"(x {load[i, 0]:+.2f}, y {load[i, 1]:+.2f}, z {load[i, 2]:+.2f})")
    print(f"  fastest drop  {drop:.2f} N within {DROP_WINDOW * 1000:.0f} ms, at {when:.2f} s")
    print(f"  at the end    {total[-1]:.2f} N")
    if not np.isnan(travel).all():
        print(f"  hand travel   {np.nanmax(travel):.1f} mm at most")
    print(f"Saved {path}.csv")
    save_plot(path + ".png", t, load, total, travel, "Force on Franka's hand" + (f" - {a.name}" if a.name else ""))
    print(f"Saved {path}.png")


if __name__ == "__main__":
    main()
