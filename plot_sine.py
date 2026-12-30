#!/usr/bin/env python3
"""Compare the commanded sine against what the bench motor actually did.

Reads sine_log.csv, written by legs_description/scripts/sine_probe.py, with columns:
  time, phase, <joint>_cmd, <joint>_motor, <joint>_motor_vel

Two subplots per joint:
  position  -- cmd (what sine_probe published) against motor (what came back)
  velocity  -- the motor's reported velocity against the commanded velocity

The question this is built to answer: does the motor track a STREAMED position setpoint,
and up to what commanded speed? A single large step tracks fine and a slow streamed sine
tracks fine, but sim_mirror.py oscillates at ~2.5 Hz. RunMode::POSITION is PP, a
trapezoidal profile generator rather than a streaming mode, so the suspicion is that it
fails once the setpoint itself moves near MAX_VEL. Run sine_probe at several `period`
values and read these three numbers off each run:

  RMS / max tracking error  -- grows sharply when the profile generator stops keeping up
  peak |measured velocity|  -- if it overshoots the commanded peak badly, it is ringing,
                               not lagging (this is what exposed ~100 rad/s in
                               mirror_log.csv against a nominal 10 rad/s cap)
  dominant error frequency  -- at the commanded frequency it is lag or gain error; at some
                               unrelated frequency it is a genuine oscillation

The shaded spans are the settle phases either side of the sweep, where the command is held
constant on purpose; every statistic below is computed over the `sweep` rows only.

Differentiating `cmd` here is safe, unlike differentiating a measured log: cmd is a sine
this code generated, so it carries no sensor noise. The motor's velocity is NOT
differentiated -- it is read from the joint_state_broadcaster as the motor reported it.

Usage:
    python3 plot_sine.py [path/to/sine_log.csv]
"""
import sys

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

csv_path = sys.argv[1] if len(sys.argv) > 1 else "/home/nate/legs_ws/logs/sine_log.csv"
df = pd.read_csv(csv_path)

time = df["time"].to_numpy()
joints = [c[:-4] for c in df.columns if c.endswith("_cmd")]
if not joints:
    sys.exit(f"no <joint>_cmd columns in {csv_path}")

phase = df["phase"].to_numpy().astype(str)
sweep = phase == "sweep"
if not sweep.any():
    # A run cut short before the sweep began, or an older log without the column.
    sys.exit(f"no rows with phase == 'sweep' in {csv_path}; nothing was swept")

CMD_C = "tab:gray"
MOTOR_C = "tab:orange"
VEL_C = "tab:green"

dt = float(np.median(np.diff(time))) if len(time) > 1 else 0.0


def dominant_freq(x):
    """Strongest non-DC frequency in x, or NaN if the record is too short."""
    if dt <= 0.0 or len(x) < 32:
        return float("nan")
    x = x - np.mean(x)
    spec = np.abs(np.fft.rfft(x))
    freqs = np.fft.rfftfreq(len(x), dt)
    if len(spec) < 3:
        return float("nan")
    return float(freqs[1:][np.argmax(spec[1:])])


fig, axes = plt.subplots(
    2 * len(joints), 1, figsize=(13, 3.0 * 2 * len(joints)), sharex=True
)
axes = np.atleast_1d(axes)

print(f"{len(df)} rows, {time[-1] - time[0]:.1f} s, median dt {dt * 1e3:.1f} ms")
print(f"sweep: {int(sweep.sum())} rows, "
      f"t = {time[sweep][0]:.2f} to {time[sweep][-1]:.2f} s\n")

for n, j in enumerate(joints):
    ax_p, ax_v = axes[2 * n], axes[2 * n + 1]

    cmd = df[f"{j}_cmd"].to_numpy()
    motor = df[f"{j}_motor"].to_numpy()
    vel = df[f"{j}_motor_vel"].to_numpy()

    # Commanded velocity by finite difference of the synthetic command. np.gradient keeps
    # the array the same length as time, so the two traces stay aligned. A duplicate or
    # backwards timestamp would make it divide by zero, so fall back to the median dt --
    # the timer makes that the right answer anyway, and a silent inf here would poison the
    # peak-velocity comparison below.
    if len(cmd) < 2 or dt <= 0.0:
        cmd_vel = np.zeros_like(cmd)
    elif np.all(np.diff(time) > 0.0):
        cmd_vel = np.gradient(cmd, time)
    else:
        print("  (non-monotonic timestamps; commanded velocity uses the median dt)")
        cmd_vel = np.gradient(cmd, dt)

    ax_p.plot(time, cmd, color=CMD_C, linestyle="--", linewidth=1.2, label="cmd")
    ax_p.plot(time, motor, color=MOTOR_C, label="motor")
    ax_v.plot(time, cmd_vel, color=CMD_C, linestyle="--", linewidth=1.2, label="cmd vel")
    ax_v.plot(time, vel, color=VEL_C, label="motor vel")

    # Shade everything that is not the sweep: the held-command settle phases.
    for ax in (ax_p, ax_v):
        if (~sweep).any():
            edges = np.flatnonzero(np.diff(sweep.astype(int)) != 0)
            bounds = [0, *(edges + 1), len(time)]
            for a, b in zip(bounds[:-1], bounds[1:]):
                if not sweep[a]:
                    ax.axvspan(time[a], time[min(b, len(time) - 1)],
                               color="black", alpha=0.06)
        ax.grid(True)

    good = sweep & ~np.isnan(motor)
    if good.sum() > 1:
        err = motor[good] - cmd[good]
        rms = float(np.sqrt(np.mean(err ** 2)))
        worst = float(np.max(np.abs(err)))

        # Best-fit lag of motor behind cmd, in samples -> seconds. Same estimator as
        # plot_mirror.py; assumes near-uniform sampling, which the timer gives.
        lag_s = float("nan")
        if dt > 0:
            c, m = cmd[good], motor[good]
            k_max = min(len(c) // 4, 60)  # search up to ~0.6 s at 100 Hz
            if k_max > 1:
                sse = [np.mean((m[k:] - c[: len(c) - k]) ** 2) for k in range(k_max)]
                lag_s = int(np.argmin(sse)) * dt

        f_err = dominant_freq(err)
        f_cmd = dominant_freq(cmd[good])

        cmd_pk = float(np.max(np.abs(cmd_vel[good])))
        vel_ok = good & ~np.isnan(vel)
        mot_pk = float(np.max(np.abs(vel[vel_ok]))) if vel_ok.sum() else float("nan")

        ax_p.set_title(
            f"{j}   |   motor vs cmd: RMS {rms:.4f} rad, max {worst:.4f} rad, "
            f"lag ~{lag_s * 1e3:.0f} ms"
        )
        ax_v.set_title(
            f"velocity   |   commanded peak {cmd_pk:.2f} rad/s, measured peak "
            f"{mot_pk:.2f} rad/s   |   error at {f_err:.2f} Hz, command at {f_cmd:.2f} Hz"
        )

        ratio = f"   ({mot_pk / cmd_pk:.1f}x)" if cmd_pk > 0 else ""
        print(f"{j}")
        print(f"  tracking error     RMS {rms:.4f} rad   max {worst:.4f} rad")
        print(f"  lag                {lag_s * 1e3:.0f} ms")
        print(f"  peak velocity      commanded {cmd_pk:.2f}   "
              f"measured {mot_pk:.2f} rad/s{ratio}")
        print(f"  dominant frequency error {f_err:.2f} Hz   command {f_cmd:.2f} Hz")
        if cmd_pk > 0 and mot_pk > 3.0 * cmd_pk:
            print("  -> measured speed far exceeds the command: this is ringing, not lag")
        if not np.isnan(f_err) and not np.isnan(f_cmd) and f_err > 2.0 * f_cmd:
            print("  -> error frequency is unrelated to the command: genuine oscillation")
        print()
    else:
        ax_p.set_title(f"{j} (no motor readings during the sweep)")

    ax_p.set_ylabel("angle [rad]")
    ax_v.set_ylabel("velocity [rad/s]")

axes[0].legend(fontsize=8, loc="upper right")
axes[1].legend(fontsize=8, loc="upper right")
axes[-1].set_xlabel("time [s]")
fig.suptitle("Commanded sine vs bench motor (shaded = held-command settle phases)")
fig.tight_layout()
plt.show()
