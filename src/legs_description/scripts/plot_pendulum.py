#!/usr/bin/env python3
"""Plot a pendulum_node CSV: commanded vs actual position, and the torque breakdown.

    python3 plot_pendulum.py pendulum_log.csv
    python3 plot_pendulum.py pendulum_log.csv --save out.png
    python3 plot_pendulum.py a.csv b.csv            # overlay two runs

The torque panel plots tau_ff, tau_p and tau_d SEPARATELY, not just the total. That is the
point: a single tau trace cannot tell you whether the feedforward is carrying the load or
the PD is quietly covering for a wrong feedforward, and those need opposite fixes.

WHAT TO LOOK FOR

  * tau_ff stepping while q_meas has not moved
        The feedforward is being computed from a reference the arm is not at. Feeding
        forward from the DESIRED pose is a legitimate architecture (inverse-dynamics
        feedforward), but it requires a smooth, feasible reference -- so it must read
        q_ref (slewed), not q_des (which steps the instant you publish a target).
  * tau_p large at steady state
        The feedforward is not carrying the static load; check mgr against m*g*r measured
        on the real arm. At rest the ideal is tau_ff ~= the whole hold torque and tau_p
        only trimming.
  * q_seen lagging q_meas
        That is the simulated transport delay doing its job (sim_delay_ms). On hardware it
        is real and not optional.
  * clamped == 1 anywhere
        Everything else on the plot is then measuring the clamp, not the loop. Raise
        effort_limit or lower the gains before reading any other number.
  * tau_meas diverging from tau_cmd on transients
        Expected: delivered torque lags commanded through the current loop. Judge it by
        comparing the two traces, NOT by their instantaneous ratio -- sampling that ratio
        at command spikes reads as "torque loss" when nothing is wrong.
"""
import argparse
import csv
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DEG = 180.0 / np.pi


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit("%s is empty" % path)
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--save", default=None, help="PNG path (default <first csv>.png)")
    ap.add_argument("--from-t", type=float, default=None)
    ap.add_argument("--to-t", type=float, default=None)
    args = ap.parse_args()

    fig, ax = plt.subplots(3, 1, figsize=(12, 10), sharex=True)
    styles = ["-", "--", ":"]

    for n, path in enumerate(args.csv):
        d = load(path)
        t = d["time"]
        m = np.ones_like(t, dtype=bool)
        if args.from_t is not None:
            m &= t >= args.from_t
        if args.to_t is not None:
            m &= t <= args.to_t
        ls = styles[n % len(styles)]
        tag = "" if len(args.csv) == 1 else "  [%s]" % path.split("/")[-1]

        # --- position
        ax[0].plot(t[m], d["q_des"][m] * DEG, ls, color="0.55", lw=1.2,
                   label="target q_des" + tag)
        ax[0].plot(t[m], d["q_ref"][m] * DEG, ls, color="tab:orange", lw=1.6,
                   label="reference q_ref (slewed)" + tag)
        ax[0].plot(t[m], d["q_meas"][m] * DEG, ls, color="tab:blue", lw=1.6,
                   label="actual q_meas" + tag)
        if "q_seen" in d and not np.allclose(d["q_seen"], d["q_meas"]):
            ax[0].plot(t[m], d["q_seen"][m] * DEG, ls, color="tab:cyan", lw=0.9,
                       alpha=0.7, label="q_seen (delayed+quantized)" + tag)

        # --- error
        ax[1].plot(t[m], d["err"][m] * DEG, ls, color="tab:red", lw=1.4,
                   label="q_ref - q_seen" + tag)

        # --- torque breakdown
        ax[2].plot(t[m], d["tau_ff"][m], ls, color="tab:green", lw=1.8,
                   label="tau_ff (gravity FF)" + tag)
        ax[2].plot(t[m], d["tau_p"][m], ls, color="tab:purple", lw=1.2,
                   label="tau_p (kp term)" + tag)
        ax[2].plot(t[m], d["tau_d"][m], ls, color="tab:brown", lw=1.2,
                   label="tau_d (kd term)" + tag)
        ax[2].plot(t[m], d["tau_cmd"][m], ls, color="k", lw=1.8,
                   label="tau_cmd (total)" + tag)
        if "tau_meas" in d and np.abs(d["tau_meas"]).max() > 1e-9:
            ax[2].plot(t[m], d["tau_meas"][m], ls, color="tab:gray", lw=1.0,
                       alpha=0.8, label="tau_meas (delivered)" + tag)
        if "tau_coul" in d and np.abs(d["tau_coul"]).max() > 1e-9:
            ax[2].plot(t[m], d["tau_coul"][m], ls, color="tab:olive", lw=1.0,
                       label="tau_coul" + tag)

        # shade any interval where the command was clamped -- everything else on the
        # plot is meaningless there, so make it impossible to miss
        if "clamped" in d and d["clamped"].max() > 0:
            for a in ax:
                a.fill_between(t[m], 0, 1, where=d["clamped"][m] > 0,
                               transform=a.get_xaxis_transform(),
                               color="red", alpha=0.10, lw=0,
                               label="_clamped" if n else "AT CLAMP")

        # --- a summary, printed rather than drawn
        settled = t > (t[0] + 0.75 * (t[-1] - t[0]))
        print("=== %s" % path)
        print("   duration            %.2f s, %d rows" % (t[-1] - t[0], len(t)))
        print("   final target        %+.4f rad (%+.2f deg)" % (d["q_des"][-1], d["q_des"][-1] * DEG))
        print("   steady |err|        %.3f deg   (last quarter)"
              % (np.abs(d["err"][settled]).mean() * DEG))
        print("   peak |err|          %.3f deg" % (np.abs(d["err"]).max() * DEG))
        print("   time at clamp       %.1f %%" % (100.0 * d["clamped"].mean()))
        print("   steady tau_ff       %+.3f Nm" % d["tau_ff"][settled].mean())
        print("   steady tau_p        %+.3f Nm   <- should be SMALL if the FF is right"
              % d["tau_p"][settled].mean())
        print("   steady tau_cmd      %+.3f Nm" % d["tau_cmd"][settled].mean())
        # the diagnostic that matters for a feedforward bug
        ffstep = np.abs(np.diff(d["tau_ff"])).max()
        print("   largest tau_ff jump %.3f Nm in one tick%s" % (
            ffstep, "   <-- FF IS STEPPING, see the module docstring"
            if ffstep > 0.05 else ""))

    ax[0].set_ylabel("angle [deg]")
    ax[0].set_title("Pendulum: commanded vs actual position")
    ax[1].set_ylabel("tracking error [deg]")
    ax[1].axhline(0.0, color="0.7", lw=0.8)
    ax[2].set_ylabel("torque [Nm]")
    ax[2].set_xlabel("time [s]")
    ax[2].set_title("Torque breakdown  (tau_cmd = tau_ff + tau_p + tau_d + tau_coul, clamped)")
    ax[2].axhline(0.0, color="0.7", lw=0.8)
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(loc="best", fontsize=8, ncol=2)
    fig.tight_layout()

    out = args.save or (args.csv[0].rsplit(".", 1)[0] + ".png")
    fig.savefig(out, dpi=130)
    print("\nwrote %s" % out)


if __name__ == "__main__":
    main()
