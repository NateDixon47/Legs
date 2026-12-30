#!/usr/bin/env python3
"""Effort-control rehearsal for the single-motor pendulum rig.

Written 2026-12-14. The point of this script is NOT to simulate a pendulum - that is
trivial and would tell you every gain works. The point is to reproduce the three things
that actually decided the leg's behaviour on 2026-12-13:

  1. ~25 ms of round-trip delay. This is what makes kd dangerous, and it is why
     raising vel_filter_tau from 0.02 to 0.05 made the real leg ERRATIC: the filter's
     own phase lag stacks on the transport delay and the damping term inverts.

     The boundary, for delayed velocity feedback on an inertia I with delay T:
         I*s + kd*e^(-sT) = 0  ->  unstable at omega = pi/(2T), i.e. f = 1/(4T)
         kd_crit = pi*I/(2T)       NOT I/T - that shorthand drops the pi/2.
     Verified in this sim 2026-12-14: a frictionless plant with I = 0.150 and T = 25 ms
     (kd_crit 9.43) stays clean to kd 9.4 and saturates from kd 12 up. Adding the
     modelled friction (damping 0.20, frictionloss 0.35) pushes the onset to kd ~ 24,
     i.e. FRICTION BUYS ABOUT 2.5x OF MARGIN. That is the leg knee's whole story: its
     kd_crit is 0.38 and it was run at 3.0, eight times over, stable only on friction -
     so when friction drifted as things warmed, the same gains that gave a clean run
     gave a limit cycle an hour later.
  2. Encoder quantization, 0.000384 rad/LSB.
  3. Coulomb friction, which is what produces stick-slip at low speed - the real
     remaining defect on the leg, and not fixable by tuning.

The control law below is a port of leg_bench_node's effort path. Keep them in step.

    tau = g(q_meas) + coulomb*sign(qd_des) + kp*(q_des - q_meas) + kd*(qd_des - qd_filt)

Usage:
    python3 pendulum_sim.py --mode sine --kp 200 --kd 4
    python3 pendulum_sim.py --mode push --kp 200 --kd 4
    python3 pendulum_sim.py --sweep                 # find the kd stability boundary
"""
import argparse, csv, os, sys
import numpy as np
import mujoco

XML = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "..", "mujoco", "pendulum.xml")


def run(kp, kd, mode="sine", delay_ms=25.0, rate=200.0, vel_tau=0.02,
        coulomb_ff=0.0, coulomb_eps=0.02, effort_limit=6.0, duration=20.0,
        amp=0.25, period=4.0, enc_lsb=0.000384, vel_noise=0.077, log=None,
        quiet=False):
    """One run. Returns a dict of metrics. Angles in rad, torques in Nm."""
    model = mujoco.MjModel.from_xml_path(XML)
    data = mujoco.MjData(model)

    # the physical constants the controller's gravity model needs. Taken from the model
    # here; on the real rig these come from a scale and a ruler edge.
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "arm")
    m_tot = model.body_mass[bid]
    r_com = abs(model.body_ipos[bid][2])
    mgr = m_tot * 9.81 * r_com

    phys_dt = model.opt.timestep
    ctrl_dt = 1.0 / rate
    steps_per_tick = max(1, int(round(ctrl_dt / phys_dt)))
    n_delay = int(round((delay_ms / 1000.0) / ctrl_dt))

    # start hanging plumb, at rest
    data.qpos[0] = 0.0
    data.qvel[0] = 0.0
    mujoco.mj_forward(model, data)

    fb = [(0.0, 0.0)] * max(1, n_delay)      # delayed (q, v) the controller sees
    vel_filt = 0.0
    prev_q_des = None
    tau_applied = 0.0
    rng = np.random.default_rng(1)
    rows = []
    n_ticks = int(duration / ctrl_dt)

    for k in range(n_ticks):
        t = k * ctrl_dt

        # ---- the reference the controller is tracking -------------------------------
        if mode == "hold":
            q_des, phase = 0.0, "hold"
        elif mode == "sine":
            if t < 2.0:
                q_des, phase = 0.0, "hold"
            else:
                q_des = amp * np.sin(2.0 * np.pi * (t - 2.0) / period)
                phase = "traj"
        elif mode == "push":
            q_des, phase = 0.0, "hold"
        else:
            raise SystemExit("mode must be hold, sine or push")

        # ---- what the controller can actually see -----------------------------------
        # quantized position and the MOTOR's own noisy velocity estimate, both stale by
        # the transport delay. On the real rig the velocity comes over the wire from the
        # motor (driver.cpp:537) at 16-bit over +/-20 rad/s, so wire resolution is not
        # the limit - the motor's estimate is simply noisy.
        q_raw, v_raw = fb[0]
        q_meas = np.round(q_raw / enc_lsb) * enc_lsb
        v_meas = v_raw + rng.normal(0.0, vel_noise)

        a = ctrl_dt / (vel_tau + ctrl_dt)
        vel_filt += a * (v_meas - vel_filt)

        qd_des = 0.0 if prev_q_des is None else (q_des - prev_q_des) / ctrl_dt
        prev_q_des = q_des

        # ---- the control law (port of leg_bench_node effort_command) -----------------
        tau_grav = mgr * np.sin(q_meas)          # gravity opposes +q, feedforward cancels it
        tau = tau_grav
        tau += kd * (qd_des - vel_filt)
        tau += kp * (q_des - q_meas)
        if abs(qd_des) > coulomb_eps and coulomb_ff > 0.0:
            tau += coulomb_ff * (1.0 if qd_des > 0.0 else -1.0)
        tau = float(np.clip(tau, -effort_limit, effort_limit))
        tau_applied = tau

        # ---- advance the plant ------------------------------------------------------
        data.ctrl[0] = tau_applied
        for _ in range(steps_per_tick):
            # a disturbance you can push against, to watch the return
            if mode == "push" and 3.0 <= t < 3.25:
                data.qfrc_applied[0] = 2.5
            else:
                data.qfrc_applied[0] = 0.0
            mujoco.mj_step(model, data)

        fb.append((float(data.qpos[0]), float(data.qvel[0])))
        fb.pop(0)

        rows.append(dict(time=t, phase=phase, q_cmd=q_des, q_meas=float(data.qpos[0]),
                         v_meas=float(data.qvel[0]), tau_cmd=tau_applied,
                         tau_grav=tau_grav, q_seen=q_meas))

    # ---- metrics --------------------------------------------------------------------
    tr = [r for r in rows if r["phase"] == "traj"] or rows
    tt = np.array([r["time"] for r in tr])
    qm = np.array([r["q_meas"] for r in tr])
    qc = np.array([r["q_cmd"] for r in tr])
    vm = np.array([r["v_meas"] for r in tr])
    tc = np.array([r["tau_cmd"] for r in tr])

    def bandrms(x, lo, hi):
        X = np.fft.rfft(x - x.mean())
        fr = np.fft.rfftfreq(len(x), ctrl_dt)
        X[(fr < lo) | (fr > hi)] = 0
        return np.fft.irfft(X, n=len(x)).std()

    met = dict(kp=kp, kd=kd,
               err_mean=np.degrees(np.abs(qc - qm).mean()),
               err_max=np.degrees(np.abs(qc - qm).max()),
               ring=np.degrees(bandrms(qm, 1.0, 6.0)),
               v_max=np.abs(vm).max(),
               clamp=100.0 * np.mean(np.abs(np.abs(tc) - effort_limit) < 1e-9),
               stuck=100.0 * np.mean(np.abs(vm) < 0.02),
               diverged=bool(np.abs(qm).max() > 2.5 or not np.isfinite(qm).all()))
    if mode == "sine" and qc.std() > 1e-9:
        d = qc - qc.mean(); mm = qm - qm.mean()
        met["gain"] = mm.std() / d.std()
        met["lag_ms"] = (np.argmax(np.correlate(mm, d, "full")) - (len(d) - 1)) * ctrl_dt * 1000

    if log:
        with open(log, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        if not quiet:
            print("wrote %s" % log)
    return met


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mode", default="sine", choices=["hold", "sine", "push"])
    p.add_argument("--kp", type=float, default=200.0)
    p.add_argument("--kd", type=float, default=4.0)
    p.add_argument("--delay-ms", type=float, default=25.0)
    p.add_argument("--vel-tau", type=float, default=0.02)
    p.add_argument("--coulomb-ff", type=float, default=0.0)
    p.add_argument("--effort-limit", type=float, default=6.0)
    p.add_argument("--amp", type=float, default=0.25, help="rad")
    p.add_argument("--period", type=float, default=4.0)
    p.add_argument("--duration", type=float, default=20.0)
    p.add_argument("--log", default=None)
    p.add_argument("--sweep", action="store_true", help="map the kd stability boundary")
    args = p.parse_args()

    if args.sweep:
        import mujoco as _mj
        _m = _mj.MjModel.from_xml_path(XML)
        _b = _mj.mj_name2id(_m, _mj.mjtObj.mjOBJ_BODY, "arm")
        _I = _m.body_inertia[_b][0] + _m.body_mass[_b] * _m.body_ipos[_b][2] ** 2
        _T = args.delay_ms / 1000.0
        print("kd stability boundary. kd_crit = pi*I/(2T) = %.2f for I=%.4f, T=%.0f ms."
              % (np.pi * _I / (2 * _T), _I, args.delay_ms))
        print("Plant friction typically buys ~2.5x on top of that, which is exactly the")
        print("margin you must NOT rely on - it drifts as the motor warms.")
        print("%6s %6s %9s %9s %8s %8s %7s" % (
            "kp", "kd", "err_mean", "ring", "|v|max", "clamp%", ""))
        for kp in (100.0, 200.0, 400.0):
            for kd in (1.0, 2.0, 4.0, 6.0, 8.0, 12.0):
                m = run(kp, kd, mode="push", delay_ms=args.delay_ms,
                        effort_limit=args.effort_limit, duration=8.0, quiet=True)
                # instability on a clamped loop shows up as SATURATION, not divergence
                if m["diverged"]:
                    flag = "DIVERGED"
                elif m["clamp"] > 5.0:
                    flag = "SATURATING"
                elif m["ring"] > 1.0:
                    flag = "ringing"
                else:
                    flag = "ok"
                print("%6.0f %6.1f %9.3f %9.3f %8.2f %8.1f %7s" % (
                    kp, kd, m["err_mean"], m["ring"], m["v_max"], m["clamp"], flag))
        return

    m = run(args.kp, args.kd, mode=args.mode, delay_ms=args.delay_ms,
            vel_tau=args.vel_tau, coulomb_ff=args.coulomb_ff,
            effort_limit=args.effort_limit, amp=args.amp, period=args.period,
            duration=args.duration, log=args.log)
    print("kp %.0f  kd %.1f  delay %.0f ms  mode %s" % (
        args.kp, args.kd, args.delay_ms, args.mode))
    for k in ("err_mean", "err_max", "ring", "v_max", "clamp", "stuck", "gain", "lag_ms"):
        if k in m:
            print("   %-10s %9.3f" % (k, m[k]))
    if m["diverged"]:
        print("   *** DIVERGED ***")


if __name__ == "__main__":
    main()
