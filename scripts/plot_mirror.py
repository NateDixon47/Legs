#!/usr/bin/env python3
"""Compare the bench motors' measured angles against the simulated joints they mirror.

Reads mirror_log.csv, written by legs_description/scripts/sim_mirror.py, with columns:
  time, engaged, <joint>_sim, <joint>_cmd, <joint>_motor   (three per mirrored joint)

One subplot per joint, with three traces:
  sim    -- the simulated joint angle, i.e. what we are trying to reproduce
  cmd    -- what sim_mirror actually published, after the ramp and the +/-limit clamp
  motor  -- the angle the motor reported back

Reading the two gaps separately is the point. sim vs cmd is the bridge's own doing
(ramp-in while approaching, clipping if the sim exceeds `limit`); cmd vs motor is the
motor's tracking, set by the PP-mode MAX_VEL/ACC_SET limits.

The shaded span marks the pre-engagement ramp, where cmd is deliberately not following
the sim yet, so the errors printed below exclude it.

Lag is estimated by shifting the motor trace against cmd and taking the shift with the
lowest sum of squared error -- assumes the log is close to uniformly sampled, which it
is when sim_mirror publishes on its timer.

Usage:
    python3 plot_mirror.py [path/to/mirror_log.csv]
"""
import sys

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

csv_path = sys.argv[1] if len(sys.argv) > 1 else "/home/nate/legs_ws/logs/mirror_log.csv"
df = pd.read_csv(csv_path)

time = df["time"].to_numpy()
joints = [c[:-4] for c in df.columns if c.endswith("_sim")]
if not joints:
    sys.exit(f"no <joint>_sim columns in {csv_path}")

engaged = df["engaged"].to_numpy().astype(bool)
# Compare only once the ramp has handed over; before that cmd is meant to differ.
on = engaged if engaged.any() else np.ones_like(time, dtype=bool)
t_engage = time[on][0] if engaged.any() else None

SIM_C = "tab:blue"
CMD_C = "tab:gray"
MOTOR_C = "tab:orange"

dt = np.median(np.diff(time)) if len(time) > 1 else 0.0

fig, axes = plt.subplots(len(joints), 1, figsize=(13, 3.2 * len(joints)), sharex=True)
axes = np.atleast_1d(axes)

print(f"{len(df)} rows, {time[-1] - time[0]:.1f} s, median dt {dt * 1e3:.1f} ms")
if t_engage is not None:
    print(f"engaged at t = {t_engage:.2f} s; errors below are computed after that\n")

for ax, j in zip(axes, joints):
    sim = df[f"{j}_sim"].to_numpy()
    cmd = df[f"{j}_cmd"].to_numpy()
    motor = df[f"{j}_motor"].to_numpy()

    ax.plot(time, sim, color=SIM_C, label="sim")
    ax.plot(time, cmd, color=CMD_C, linestyle="--", linewidth=1.0, label="cmd")
    ax.plot(time, motor, color=MOTOR_C, label="motor")

    if t_engage is not None and t_engage > time[0]:
        ax.axvspan(time[0], t_engage, color="black", alpha=0.06)

    # Tracking error, engaged samples only, ignoring any NaN motor readings.
    good = on & ~np.isnan(motor)
    if good.sum() > 1:
        e_track = motor[good] - cmd[good]      # motor vs what it was told
        e_total = motor[good] - sim[good]      # motor vs the sim (what we care about)
        rms = float(np.sqrt(np.mean(e_track ** 2)))
        worst = float(np.max(np.abs(e_track)))

        # Best-fit lag of motor behind cmd, in samples -> seconds.
        lag_s = float("nan")
        if dt > 0:
            c, m = cmd[good], motor[good]
            n = min(len(c) // 4, 60)  # search up to ~0.6 s at 100 Hz
            if n > 1:
                sse = [np.mean((m[k:] - c[: len(c) - k]) ** 2) for k in range(n)]
                lag_s = int(np.argmin(sse)) * dt

        ax.set_title(
            f"{j}   |   motor vs cmd: RMS {rms:.4f} rad, max {worst:.4f} rad, "
            f"lag ~{lag_s * 1e3:.0f} ms   |   motor vs sim: RMS "
            f"{float(np.sqrt(np.mean(e_total ** 2))):.4f} rad"
        )
        print(
            f"{j:<16} motor-vs-cmd RMS {rms:.4f}  max {worst:.4f}  lag {lag_s * 1e3:5.0f} ms"
            f"   motor-vs-sim RMS {float(np.sqrt(np.mean(e_total ** 2))):.4f} rad"
        )
    else:
        ax.set_title(j)

    ax.set_ylabel("angle [rad]")
    ax.grid(True)

axes[0].legend(fontsize=8, loc="upper right")
axes[-1].set_xlabel("time [s]")
fig.suptitle("Bench motors vs simulated joints (shaded = pre-engagement ramp)")
fig.tight_layout()
plt.show()
