#!/usr/bin/env python3
"""Plot the base linear velocity logged by wbc_node.

Columns in wbc_vel_log.csv:
  time, stance, vx, vy, vz, v_fwd, v_lat, speed, yaw

vx/vy/vz are WORLD frame (the MuJoCo bridge publishes the free joint's qvel[0:3],
which MuJoCo keeps in the world frame). v_fwd/v_lat are the same vector rotated
into the body frame, so they stay meaningful once the robot turns -- v_fwd is the
one to read as "walking speed".

Top panel:    body-frame forward and lateral velocity, shaded by stance leg.
Middle panel: the raw world-frame components.
Bottom panel: in-plane speed, with its running mean.

Usage:
    python3 plot_vel.py [path/to/wbc_vel_log.csv]
"""
import sys

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

csv_path = sys.argv[1] if len(sys.argv) > 1 else "/home/nate/legs_ws/logs/wbc_vel_log.csv"
df = pd.read_csv(csv_path)

time = df["time"].to_numpy()
stance = df["stance"].to_numpy()        # 0 = left stance, 1 = right stance

# Same stance/swing colors as plot_q.py so the two figures read together.
LEFT_C = "tab:blue"
RIGHT_C = "tab:orange"

fig, (ax_b, ax_w, ax_s) = plt.subplots(3, 1, figsize=(13, 9), sharex=True)

# --- body frame: the walking speed itself ---
# Shade the background by which leg is in stance. Each contiguous run of equal
# stance value becomes one axvspan, so double-support chatter stays visible.
edges = np.flatnonzero(np.diff(stance)) + 1
for lo, hi in zip(np.r_[0, edges], np.r_[edges, len(stance)]):
    ax_b.axvspan(time[lo], time[hi - 1],
                 color=(LEFT_C if stance[lo] == 0 else RIGHT_C), alpha=0.08)

ax_b.plot(time, df["v_fwd"], color="tab:green", label="v_fwd (body x)")
ax_b.plot(time, df["v_lat"], color="tab:red", alpha=0.7, label="v_lat (body y)")
ax_b.axhline(0.0, color="k", lw=0.8)
ax_b.set_ylabel("[m/s]")
ax_b.set_title("Body-frame base velocity  (shading: blue = left stance, orange = right stance)")
ax_b.legend(loc="upper right")
ax_b.grid(True)

# --- world frame: what the odometry actually published ---
for col, c in (("vx", "tab:blue"), ("vy", "tab:orange"), ("vz", "tab:purple")):
    ax_w.plot(time, df[col], color=c, label=col)
ax_w.axhline(0.0, color="k", lw=0.8)
ax_w.set_ylabel("[m/s]")
ax_w.set_title("World-frame base velocity")
ax_w.legend(loc="upper right")
ax_w.grid(True)

# --- speed and its running mean ---
# The instantaneous speed swings hard within each step (the torso surges over the
# stance foot and slows at the transfer), so the mean is what to compare against a
# commanded walking speed. Window = 1 s worth of samples at the logged rate.
dt = np.median(np.diff(time)) if len(time) > 1 else 0.002
win = max(1, int(round(1.0 / dt)))
mean_speed = pd.Series(df["speed"]).rolling(win, center=True, min_periods=1).mean()

ax_s.plot(time, df["speed"], color="gray", alpha=0.5, label="speed |v_xy|")
ax_s.plot(time, mean_speed, color="k", lw=2.0, label=f"running mean ({win} samples, ~1 s)")
ax_s.set_xlabel("time [s]")
ax_s.set_ylabel("[m/s]")
ax_s.set_title("In-plane speed")
ax_s.legend(loc="upper right")
ax_s.grid(True)

# Net forward progress: integrate world vx/vy rather than reading a final pose,
# since no pose is logged here. Trapezoid over the real (uneven) timestamps.
if len(time) > 1:
    # trapezoid() on numpy >= 2.0, trapz() before it.
    trap = getattr(np, "trapezoid", None) or np.trapz
    dx = trap(df["vx"].to_numpy(), time)
    dy = trap(df["vy"].to_numpy(), time)
    span = time[-1] - time[0]
    print(f"samples        : {len(time)}  over {span:.2f} s  (dt median {dt*1e3:.2f} ms)")
    print(f"mean v_fwd     : {df['v_fwd'].mean():+.4f} m/s")
    print(f"mean v_lat     : {df['v_lat'].mean():+.4f} m/s")
    print(f"mean speed     : {df['speed'].mean():.4f} m/s   peak {df['speed'].max():.4f} m/s")
    print(f"net drift      : dx {dx:+.4f} m   dy {dy:+.4f} m   (integrated world velocity)")
    print(f"implied avg    : {np.hypot(dx, dy)/span:.4f} m/s over the whole run")

fig.suptitle("Base linear velocity during walking")
fig.tight_layout()
plt.show()
