#!/usr/bin/env python3
"""Record force, displacement and turning angle of Franka's hand together. Only listens: it never moves a robot.

The force is zeroed first, then everything is saved until Ctrl+C (or --time seconds):
    logs/force_angle_<time>[_<name>].csv    every sample
    logs/force_angle_<time>[_<name>].png    total force, force by axis, displacement and angle over time

    python3 force/record_force_angle.py --name twist_and_pull
    python3 force/record_force_angle.py --name no_paper --time 150
"""
import argparse
import csv
import os
import re
import signal
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import rclpy
from rclpy.signals import SignalHandlerOptions

from force.record_force import (DROP_WINDOW, POSE_TOPIC, WAIT, WARN_FORCE, Recorder, biggest_drop, measure_zero,  # noqa: E402
                                positive, process, smooth)


class AngleRecorder(Recorder):
    """Recorder that also keeps the hand's orientation, and that Ctrl+C can only interrupt between two messages."""

    def __init__(self):
        super().__init__()
        self.quat = []          # (time, x, y, z, w)
        self.stop = False

    def _on_pose(self, msg):
        super()._on_pose(msg)
        o = msg.pose.orientation
        self.quat.append((self.pose[-1][0], o.x, o.y, o.z, o.w))

    def clear(self):
        super().clear()
        self.quat = []

    def spin(self):
        super().spin()
        if self.stop:
            raise KeyboardInterrupt


def turned(q0, q):
    """Angle in degrees between orientation q0 and every row of q (x, y, z, w)."""
    q0, q = np.asarray(q0, float), np.atleast_2d(np.asarray(q, float))
    q0, q = q0 / np.linalg.norm(q0), q / np.linalg.norm(q, axis=1)[:, None]
    w = q @ q0
    v = q0[3] * q[:, :3] - q[:, 3:] * q0[:3] - np.cross(q[:, :3], q0[:3])
    return np.degrees(2.0 * np.arctan2(np.linalg.norm(v, axis=1), np.abs(w)))


def record(rec, zero, seconds):
    """Collect until --time, Ctrl+C or a lost connection; prints force, displacement and angle 4 times a second."""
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
            if now - shown >= 0.25 and rec.wrench and rec.pose:
                shown = now
                total = float(np.linalg.norm(np.array(rec.wrench[-20:])[:, 1:4].mean(axis=0) - zero[:3]))
                moved = float(np.linalg.norm(np.subtract(rec.pose[-1][1:], rec.pose[0][1:]))) * 1000.0
                angle = float(turned(rec.quat[0][1:], rec.quat[-1][1:])[0])
                print(f"\r  {now - t0:6.1f} s   force {total:6.2f} N   displacement {moved:6.1f} mm   "
                      f"angle {angle:6.1f} deg ", end="", flush=True)
                if total > WARN_FORCE and not warned:
                    warned = True
                    print(f"\n  WARNING: above {WARN_FORCE:g} N. Franka's own safety stop is at about 40 N.")
    except KeyboardInterrupt:
        pass
    print()


def angle_at(rec, stamps):
    """Angle turned since the start, at the times of the force samples."""
    q = np.array(rec.quat)
    q = q[np.argsort(q[:, 0], kind="stable")]
    return np.interp(stamps, q[:, 0], turned(q[0, 1:], q[:, 1:]))


def save_csv(path, t, load, pos, travel, angle):
    """The columns of record_force.py plus angle_deg at the end."""
    with open(path, "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["time_s", "fx_N", "fy_N", "fz_N", "total_N", "tx_Nm", "ty_Nm", "tz_Nm",
                      "x_m", "y_m", "z_m", "travel_mm", "angle_deg"])
        for i in range(len(t)):
            row = [*load[i, :3], np.linalg.norm(load[i, :3]), *load[i, 3:], *pos[i], travel[i], angle[i]]
            out.writerow([f"{t[i]:.4f}"] + [f"{v:.5f}" for v in row])


def save_plot(path, t, load, total, travel, angle, title):
    import matplotlib
    matplotlib.use("Agg")       # draws to a file, no window needed
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    ink, grey = "#191919", "#666666"
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(11, 11.6), layout="constrained")
    i = int(np.argmax(total))
    side = "left" if t[i] < 0.1 * t[-1] else "right" if t[i] > 0.9 * t[-1] else "center"
    axes[0].plot(t, total, color=ink, lw=2)
    axes[0].plot(t[i], total[i], "o", color=ink, ms=8, mec="white", mew=2)
    axes[0].annotate(f"max {total[i]:.1f} N at {t[i]:.1f} s", (t[i], total[i]), color=ink, ha=side,
                     xytext=(0, 9), textcoords="offset points")
    axes[0].set_ylabel("Total force (N)", color=grey)
    axes[0].set_ylim(0, max(1.0, 1.25 * float(total[i])))
    for k, (axis, color) in enumerate((("x", "#257de0"), ("y", "#f47230"), ("z", "#00b894"))):
        axes[1].plot(t, smooth(t, load[:, k]), color=color, lw=2, label=axis)
    axes[1].set_ylabel("Force by axis (N)", color=grey)
    axes[1].legend(loc="lower left", bbox_to_anchor=(0, 1), ncol=3, frameon=False, labelcolor=ink)
    for ax, y, label in ((axes[2], travel, "Displacement (mm)"), (axes[3], angle, "Angle turned (deg)")):
        ax.plot(t, y, color=ink, lw=2)
        ax.set_ylabel(label, color=grey)
        ax.set_ylim(0, max(1.0, 1.1 * float(y.max())))
    axes[3].yaxis.set_major_locator(MaxNLocator(steps=[1, 1.5, 3, 10]))     # round angles: 10, 15 or 30 deg apart
    axes[-1].set_xlabel("Time (s)", color=grey)
    for ax in axes:
        ax.grid(color="#e7e7e7", lw=1)
        ax.set_axisbelow(True)
        ax.tick_params(colors=grey, length=0)
        ax.margins(x=0.01)
        for side, line in ax.spines.items():
            line.set_visible(side == "bottom")
            line.set_color("#c2c2c2")
    fig.align_ylabels(axes)
    fig.suptitle(title, color=ink)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description="Record and plot force, displacement and angle of Franka's hand. Nothing moves.")
    ap.add_argument("--time", type=positive, help="stop after this many seconds (default: until Ctrl+C)")
    ap.add_argument("--name", default="", help="added to the file names, e.g. twist_and_pull")
    ap.add_argument("--zero-time", type=positive, default=2.0, help="seconds used to zero the force (default 2)")
    a = ap.parse_args()
    name = re.sub(r"[^A-Za-z0-9-]+", "_", a.name).strip("_")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    rec = AngleRecorder()

    def stop(*_):
        rec.stop = True         # looked at between two messages, so no message is cut in half
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):    # closing the terminal also saves the recording
        signal.signal(s, stop)

    try:
        zero, noise = measure_zero(rec, a.zero_time)
        t0 = time.monotonic()
        while not rec.pose:
            if time.monotonic() - t0 > WAIT:
                sys.exit(f"no hand pose on {POSE_TOPIC}: displacement and angle cannot be recorded")
            rec.spin()
        print(f"Zero: x {zero[0]:+.2f}  y {zero[1]:+.2f}  z {zero[2]:+.2f} N (noise {noise:.3f} N)")
        print("RECORDING" + (f" for {a.time:g} s" if a.time else "") + ". Ctrl+C stops and saves.")
        record(rec, zero, a.time)
    except KeyboardInterrupt:
        print("\nStopped before the recording started; nothing saved.")
        return
    finally:
        rec.node.destroy_node()
        rclpy.shutdown()

    if len(rec.wrench) < 2 or len(rec.pose) < 2:
        sys.exit("nothing was recorded")
    print("Saving ...")
    t, load, pos, travel = process(rec, zero)
    angle = angle_at(rec, t + min(w[0] for w in rec.wrench))
    total = smooth(t, np.linalg.norm(load[:, :3], axis=1))
    base = "force_angle_" + time.strftime("%Y%m%d_%H%M%S") + (f"_{name}" if name else "")
    path = os.path.join(ROOT, "logs", base)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    save_csv(path + ".csv", t, load, pos, travel, angle)

    i = int(np.argmax(total))
    drop, when = biggest_drop(t, total)
    k = int(np.searchsorted(t, when))
    rate = (len(t) - 1) / max(t[-1], 1e-9)
    print(f"Recorded {t[-1]:.1f} s, {len(t)} samples ({rate:.0f} per second)")
    print(f"  max force      {total[i]:.2f} N at {t[i]:.2f} s, {angle[i]:.1f} deg, {travel[i]:.1f} mm")
    print(f"  fastest drop   {drop:.2f} N within {DROP_WINDOW * 1000:.0f} ms, at {when:.2f} s, {angle[k]:.1f} deg, {travel[k]:.1f} mm")
    print(f"  displacement   {travel.max():.1f} mm at most, {travel[-1]:.1f} mm at the end")
    print(f"  angle          {angle.max():.1f} deg at most, {angle[-1]:.1f} deg at the end")
    print(f"Saved {path}.csv")
    save_plot(path + ".png", t, load, total, travel, angle,
              "Force, displacement and angle of Franka's hand" + (f" - {a.name}" if a.name else ""))
    print(f"Saved {path}.png")


if __name__ == "__main__":
    main()
