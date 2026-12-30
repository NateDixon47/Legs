# Engineering notes

Measured values, design decisions, and failure modes found while building this robot.
Lifted out of the source comments so the code stays readable. Dates are when the
measurement was taken.

---

## CAN transport (RobStride CH340 USB adapter)

The adapter is a CH340 serial converter speaking RobStride's own 17-byte AT framing. The
kernel cannot present it as a `can0` interface, so `robstride_can_bridge` is the transport
in place of `ros2_socketcan`.

### Reply loss below a 1.5 ms frame gap

The adapter **silently drops replies** when frames are transmitted closer together than
about 1.5 ms. Measured 2026-12-06 against the three-motor right leg (ids 2/3/4) at 100 Hz
per motor, motors de-energized, 2 s per point:

| Gap between frames | Replies delivered |
|---:|---:|
| 0.00 ms (driver's natural burst) | 66.7% |
| 0.50 ms | 75.2% |
| 1.00 ms | 85.5% |
| 1.25 ms | 97.7% |
| 1.50 ms | 100.0% |

This is **not bandwidth**. 1.5 ms per frame is ~667 frames/s, where 17-byte AT frames at
921600 baud allow ~6776 — the link sits near 20% utilisation and still loses frames.
Commanding one motor at a time delivers ~100% at any rate, so the loss appears only when
several frames go out back to back.

Unpaced, it breaks activation outright: `enable_and_confirm_all()` sends three enables
inside ~1 ms, one is dropped, that motor never leaves Reset, and `on_activate` fails with
"Not all motors entered Run mode". *Which* motor fails is random, so it reads like a
different dead motor on every attempt, and the driver's retry does not recover it. The same
mechanism makes `write_and_confirm_parameter()` need a retry on its first read.

The fix is a pacing queue in the bridge: `on_tx()` converts and queues, and a dedicated
thread drains no faster than `min_tx_gap_us`. Pacing there rather than in the driver fixes
every caller at once and keeps the vendored driver untouched.

**Cost:** a three-joint command burst takes ~3 ms to leave, on top of the ~3.7 ms round trip
already measured. The implied ceiling is `1 / (N * 1.5 ms)` — **222 Hz for 3 motors, 56 Hz
for 12**. That is a real constraint on the full robot, and a property of this adapter rather
than of the motors or the CAN wire.

### Framing gotchas

- `CAN_EFF_FLAG` is not optional: `SerialTransport::transmit()` returns
  `ERR_PROTOCOL_MISMATCH` without it and sends nothing.
- `CAN_EFF_MASK` keeps all 29 bits. Masking to 11 bits still "works" in position mode while
  silently zeroing every torque command, because the driver puts the torque feedforward in
  ID bits 23..8, not in the data bytes.
- QoS must match the driver's hardcoded `KeepLast(max(32, motors*4))` publisher and
  `KeepLast(can_rx_qos_depth)` subscriber, both RELIABLE and VOLATILE. A BEST_EFFORT
  publisher against the driver's RELIABLE subscriber **delivers nothing and reports
  nothing**.
- Topic names must be absolute. The driver creates its own un-namespaced node
  (`<component_name>_can_transport`), so its relative `to_can_bus` resolves to
  `/to_can_bus` regardless of namespace. Launching the bridge inside `/bench` with relative
  names puts it on `/bench/to_can_bus` and nothing connects, with no error from either side.
- Queue overflow drops the **oldest** frame: for a control stream the freshest command is
  the one worth sending, and bounding the queue bounds staleness. 64 frames is ~96 ms of
  backlog at the 1.5 ms gap.

---

## Pendulum rig system identification

A single-actuator pendulum rig (one RS03, 0.750 kg payload at 0.432 m) built 2026-12-14 to
take torque-mode development off the assembled leg.

### Rotational inertia is ~1.7x the CAD estimate

Measured **I = 0.24 kg m²** at the output including the reflected rotor, from four
free-swing drops on 2026-12-15. The geometry model says 0.1416.

Method: fitting the per-half-cycle amplitude decrement against amplitude separates the two
friction terms — `dec = 0.1339 + 0.2922*A`, giving **Coulomb 0.229 Nm**, **viscous 0.168
Nm·s/rad**, **ζ = 0.093**. Correcting the observed period for that damping gives
`T0 = 1.59–1.66 s` and `I = 0.218–0.238`.

**It is not a gravity-term error.** `T = 2π·sqrt(I/mgr)` cannot distinguish a large `I` from
a small `mgr`, so the arm's CoM was swept across its entire physically possible range, hub
to payload: `mgr` 2.686 to 4.140, and the excess inertia never falls below +0.068 kg m².
No CoM position lets the geometry reach the measured period. For a 6e-4 kg m² rotor that
implies a reduction near 10–13, i.e. the reflected rotor is 50–75% as large as the whole arm
and payload.

An earlier single drop said 0.19; four drops say 0.24. Still provisional until the payload
sweep, which holds the actuator term constant while everything else changes. `a_avail` falls
from 28.2 rad/s² at the geometry figure to 16.7 at the measured one.

### Velocity noise floor

With the arm provably still (position moving by 1–2 encoder LSB over 1000+ samples) the
motor still reports velocity noise with **std 0.075 rad/s**, and 52% of samples exceed
0.05 rad/s. Reproduced in two separate captures, 2026-12-15, motor id 2.

This is noise in the motor's own estimate, **not** wire quantization: velocity arrives
16-bit across ±20 rad/s (`driver.cpp:537`), which is 0.00061 rad/s per count — 125x finer.
There is no better velocity to ask for.

Consequence: a breakaway-detection threshold must sit on the *filtered* velocity. At
`vel_filter_tau` 0.02 / 200 Hz the filter cuts white noise by `sqrt(a/(2-a)) = 0.33`, so the
filtered floor is about 0.025 rad/s and a 0.15 threshold is 6σ — roughly one false trigger
per 10⁵ runs. An earlier 0.05 threshold on the *raw* signal sat below the noise and fired on
the first tick of a torque ramp, reporting breakaway at 0.0060 Nm. That was read as "the sim
has no static friction"; it was the threshold.

### Measured hard stops

Pushed to each stop by hand with a live readout, 2026-12-15: **+0.733 rad (+42°)** into the
table, **−4.189 rad (−240°)** the free way. The rig is asymmetric and the software band has
to be too.

### Breakaway vs sliding friction

Breakaway (static) friction reads **1.85–2.7x the sliding value**. Conflating the two caused
two false diagnoses on the leg.

### Other measured figures

- Free swing from 120° peaks at **8.5 rad/s** (`sqrt(2·mgr·(1−cos 2.0944)/I)` with mgr
  3.4126, I 0.1416). The RS03 itself allows 20. Driven identification runs stay near 5 rad/s.
- Free swing peaked at **3.115 rad/s**, needing `v²/(2·a_avail) = 0.23 rad` to stop.
- `mgr` **must be measured** (scale + ruler edge), never taken from CAD. A CAD-derived CoM
  error broke the leg's hip_pitch model for weeks.

---

## Torque-mode control

### kd is bounded by delay, not by noise

`kd_crit = π·I/(2T)`. The sim has no transport delay, so it will happily accept a `kd` that
makes the real rig limit-cycle. Always check a gain set against a delay model before
trusting it on hardware.

Plant friction buys roughly **2.5x of margin** above `kd_crit`, and it **drifts as the motor
warms** — a gain set that leans on it can be clean one hour and oscillating the next.

### Measured delay budget

**25.3 ms total** on the real rig: 5.0 ms control period, 3.7 ms bridge round trip, ~11.6 ms
motor-internal.

### Pendulum gains

`kp 30 / kd 3.0`, not `kp 100`. kp 100 clamped 81% of a 0.6 Hz sine because its closed-loop
resonance `sqrt(kp/I) = 4.2 Hz` lands where 25 ms of delay has already spent the phase
margin. 30/3.0 measured zero clamping, 5.9 mrad tracking, 2.43 Nm peak. For identification,
saturation-free data is the requirement and tracking accuracy is not.

### Effort-mode operational rules

- The effort command **seeds to zero on claim** — stream before switching, never after.
- Position mode can simply stop; the motor's own 20 kHz loop goes on holding the last
  command. **Effort mode cannot** — stopping freezes the last torque open loop with no PD
  left to correct drift. Keep publishing the hold until the node is killed.
- In pure effort mode **the hardware enforces no position limit whatsoever**.
  `driver.cpp:266` gates the position range check on `claimed.position`, and `:286` forces
  the transmitted position to 0.0 with `kp = 0` when position is unclaimed, so the URDF's
  `command_position_min/max` is **inert during a torque run**. Only the node's own safety
  layer keeps the arm inside its band.
- The driver **rejects** an out-of-range command rather than clamping it, which kills the
  command stream and drops the leg. Software clamps must always bind before the URDF
  backstop.

### Gravity feedforward: which angle to evaluate at

Open choice. Evaluating at the **measured** angle cancels the real gravity term and leaves
the PD acting on a near-pure double integrator — the better plant to identify against.
Evaluating at the **reference** adds restoring stiffness on top of kp. The rig spec says
measured; the code currently uses the reference. One-word change either way.

---

## Safety layer design (pendulum rig)

### Stopping-distance barrier, not a fixed margin

Authority to stop the arm is bounded by the torque clamp, so what has to be respected is a
**velocity envelope**: at position q, the fastest the arm may travel outward and still stop
by the soft edge is

```
v_allow = sqrt(2 * a_avail * distance_remaining),   a_avail = clamp / I
```

Below the envelope the barrier does nothing, so the whole band stays usable at low speed;
above it, the barrier brakes in proportion to the excess.

**A fixed margin was the first attempt and it failed in sim on 2026-12-14.** A margin sized
for one arrival speed is wrong at every other speed. At 6 Nm on this arm `a_avail` is
42 rad/s², so catching 4 rad/s needs 0.19 rad and catching 8 rad/s needs 0.75 rad — a
quarter of the entire band. The fixed 0.15 rad let the arm overshoot the hard limit by
0.31 rad while the barrier asked for 24.7 Nm against a 6 Nm clamp. **No value of a Nm/rad
gain fixes this:** the clamp caps the barrier's authority regardless of what the gain
requests.

### Two things learned by getting them wrong (sim, 2026-12-14)

1. **The taper must be continuous, not an on/off gate.** Zeroing the outward push the
   instant `q_pred` crosses `soft_hi` is bang-bang: the arm falls, the gate releases, full
   torque returns, the gate re-engages. Measured result was torque chattering between +6 and
   −6 Nm every tick while the arm buzzed at the edge — worse than having no limit at all.

2. **The taper must be applied after the clamp, not before.** Commanded 1.2 rad against a
   band ending at 0.5, `kp*err` asks for 87 Nm; scaling that by 0.5 still clamps to the full
   6 Nm. A pre-clamp taper does nothing until the scale is under 0.07 — which is an on/off
   gate again, just better disguised. Clamping first means the scale acts on the authority
   the motor will really deliver.

### Over-centre guard

The barrier sizes its envelope with `a_avail = effort_limit / inertia`, ignoring gravity.
That is **conservative for |q| < π**: gravity torque is `−mgr·sin(q)`, which always pulls
back toward plumb and therefore always *adds* to whatever the clamp can do against outward
motion. At 126° it contributes 2.76 Nm on top of a 4.0 Nm clamp.

Past π the sign of `sin(q)` flips, the arm is over centre, and gravity starts driving it
further out. At −240° it subtracts 2.96 Nm, leaving about a quarter of the assumed
authority. This rig **can** reach −240° — that is where its free-side hard stop is — so it
is a reachable state, not a hypothetical. Rather than teach the barrier about gravity,
refuse a band that reaches the region where its assumption breaks.

(π is the crossing, not 90°. Gravity is still restoring at 90°, and strongly. The sign of
`sin(q)` is the whole argument.)

### Why a fault ramps to zero rather than holding

On a pendulum, zero torque is a free swing: mechanically safe, since the arm can only
dissipate energy and settle at plumb. Holding the last command with stale feedback is the
actually dangerous option. But *stepping* to zero is an impulse, so it ramps.

### Stale-feedback detection

The node reports whether the feedback **value** changed since the last tick (`fb_fresh`) but
deliberately does **not** trip on it. A stationary arm legitimately reports a bit-identical
quantized position tick after tick, so unchanged values are not proof of a dropped frame.
The trip is time-based (`feedback_timeout_ms`); `fb_fresh` is instrumentation for the
offline pipeline, which uses it to drop duplicated samples before differentiating.

### Band sizing arithmetic

The gap between the **trip** point and the hard stop must be at least one stopping distance,
or a barrier that acts late still ends in an impact. `q_max` 0.45 trips at 0.50 and leaves
0.233 rad to the +0.733 stop — exactly the 0.23 rad stopping distance for the measured
3.115 rad/s peak.

`q_min` −2.2 is set by the experiment, not the mechanism: it allows the −60/−90/−120° hold
triplet, where `sin 60 = sin 120 = 0.866` makes a zero-offset error show up as asymmetry
between two holds that should read the same gravity torque.

**For free-swing drops, widen `q_max`.** A drop from −60° coasts through to +0.62 rad,
outside `q_max` 0.45, and trips on every drop. Nothing can be driven anywhere at zero
commanded torque, so the guard is inert there — pass `q_max:=0.70`, just inside the +0.733
stop.

### Trip margin

Tripped **outside** the band by `q_trip_margin`, not at the band edge. The taper drives the
outward push to zero exactly at `q_max`, so an arm parked there by an over-ambitious target
sits legitimately at the edge and encoder noise alone would otherwise latch a fault.

---

## Leg bench rig

### Tracking-error guard

A saturated PD turns a large displacement into a bang-bang limit cycle. Measured
2026-12-12: hand-pushing a joint 22–42° off target demanded 12–22 Nm from kp alone, pinned
the command to the clamp for 63–74% of samples, and produced **20–46° pk-pk oscillation at
2.0–2.6 Hz**. It stayed in whichever joint was pushed, so it is a per-joint saturated loop,
not a structural resonance.

Past `max_tracking_error` the controller latches to **gravity + damping**: kp and the
Coulomb feedforward are dropped, but **kd is kept**. Keeping kd was learned the hard way —
the first version dropped it too, latched while the yaw was moving at 0.66 rad/s, and the
joint coasted with nothing to absorb its energy: +1.5° → +39.4° → −12.3°, a ~50° excursion,
worse than the limit cycle being guarded against. `kd*(0 − qd)` is purely dissipative; it
cannot drive the joint anywhere.

Sticky on purpose: clearing it takes a node restart.

### Effort clamp history

3.0 → 8.0 Nm on 2026-12-13 for PD gain tuning (at kp=50 a 3.0 Nm clamp saturates at 3.4° of
error, below the disturbances used to identify the gains), then **put back to 4.0 the same
evening** after an 8.0 Nm run with `max_tracking_error` disabled had to be stopped by hand.
4.0 Nm covers the 2.86 Nm validated trajectory peak and the 1.53 Nm worst-case
gravity-plus-breakaway with margin. The URDF backstop is 5.0 Nm.

### Gravity logging

`tau_grav` is MuJoCo's `g(q)` at the **measured** angles, in the same joint frame and sign
as `tau_meas`, so `tau_meas − tau_grav` is a residual that should stay inside the joint's
Coulomb friction.

The other leg's angles are left at zero deliberately: gravity torque on this leg's joints
depends only on this leg's branch of the tree and on the base orientation.

Base pose is identity, i.e. the rig holds the torso upright. Measured sensitivity is about
**0.017 Nm per degree of torso tilt** against 0.29–0.40 Nm of joint friction, so a slightly
off-level rig is not worth a parameter; it would take roughly 5° to account for the
unexplained +0.08 Nm residual.

### Home position

Latch the home foot position from the **home angles**, not the measured ones. Under a P
controller the leg sits a little below target (1.04° of gravity droop at hip_pitch, p=150),
and centring the path on the drooped pose bakes that error into every later comparison.

### Velocity channel noise

±0.2 rad/s measured, which `kd` multiplies into torque ripple.

---

## Whole-body controller

### Constraint layout

`n_cons_ = 9 + n_act_`: 6 unactuated base dynamics rows, 3 contact acceleration rows, then
one torque-limit row per actuated joint. **There are no friction cone rows.**

A bug worth remembering: `l_.tail(n_act_)`, not `tail(6)`. They are the same number today,
but `tail()` counts from the end of a `9 + n_act_` long vector, so the literal only looked
right while `n_cons_` was 9 — there `tail(6)` landed on indices 3..8, overwriting three base
dynamics rows **and** all three contact rows. The QP then believed the stance foot could
accelerate freely.

### Base-task weights

One per axis of `baseJacobian`: `[x, y, z | roll, pitch, yaw]`. **x, y and yaw are
deliberately zero** — horizontal balance and heading are the footstep planner's job, and
tasking them fights the capture point. That leaves 3 base dimensions + 3 swing = 6, exactly
the free dimensions, so the tasks do not compete and the magnitude barely matters above ~5.

### Regularisation

`reg` must stay ≥ 1e-4 while the swing task is the only one: it makes P rank 15 instead of
rank 3. Below that OSQP reports dual infeasible and returns garbage.

### Base Jacobian frames

`baseJacobian()`'s angular rows are R (body → world). The tilt task is expressed in the body
frame, so they are replaced with the identity: MuJoCo stores free-joint `qvel[3:6]` as
**body-frame** angular velocity, so I is the correct map. Linear rows are `[I|0|0]` already
and stay world-frame, which is what the height task wants. Both blocks are then constant, so
`Jb_dot` is exactly zero.

### Tilt from gravity, not from a rotation error

`g_b` is world "up" in body coordinates — on hardware, just the normalised accelerometer
reading, so nothing needs a world-frame pose.

`e_tilt = ez × g_b = (−g_b.y, +g_b.x, 0)`. Its z component is identically zero, so heading
cannot contaminate it at any yaw. A `vee(R_error)` formulation fades as yaw drifts and
silently kills tilt control.

---

## Swing trajectory and gait

### Re-solving the swing arc

Solve from where the **reference** is, over the time **remaining**. Solving from the
measured foot folds tracking error into the reference, so a lagging foot looks like good
tracking while arriving late. Using the full `T_` instead of the remainder re-plans a fresh
full-length move every tick and never converges.

### Late touchdown

The arc can finish before the foot touches down — steps run longer than `T_`. Holding
position leaves only the position spring to close the last few mm (`Kp_z * 5 mm ≈ 0.9 N`),
which measured **24–134 ms of hover**. Walking the reference down instead makes the spring
and the feedforward push the same way.

### Current limitation

xy tracks the live foothold directly; only z follows a trajectory. This deliberately matches
the original single-node implementation.

---

## State estimation

### Yaw is not observable

The complementary filter's correction is a cross product of two gravity directions, so it
has no component about the vertical and **mathematically cannot** correct rotation about
gravity. Yaw drifts without bound by construction, not by defect. Callers must depend on
roll and pitch only.

### Why a gyro bias is estimated

A constant offset is what makes pure integration unusable: 0.01 rad/s is **36° of error per
minute**. A persistent disagreement with the accelerometer is the evidence of that offset.

### Initialisation

Set the attitude to the rotation taking `ez` to the measured gravity direction, with yaw
zero. Starting from identity leaves the filter converging from an arbitrary attitude, and
that transient is easily mistaken for a tuning problem.

### Negative dt handling

Store the timestamp **unconditionally**, which is what makes a sim reset self-healing: time
jumps backwards, one negative dt is discarded, and because the earlier stamp is now stored
the next sample is positive again. Storing only on success compares against a future stamp
forever, rejecting every message from then on.

---

## Simulation fidelity

### Sim-realism parameters

Three parameters model hardware effects the sim does not have. All default to **zero (off)**,
because on hardware they are already real and applying them again double-counts.

| Parameter | Value | What it models |
|---|---|---|
| `sim_delay_ms` | inject ~20 ms to reach a realistic 25 ms total | Transport delay. **The one that matters** — it sets `kd_crit = π·I/(2T)`, and at zero the sim will bless a kd that limit-cycles on hardware. |
| `enc_lsb` | 0.000384 rad on the RS03 | Encoder resolution |
| `vel_noise` | 0.077 rad/s measured | Noise in the motor's own velocity estimate |

They do **not** belong in the URDF: the MuJoCo plugin reads only `headless`,
`lidar_publish_rate`, `mujoco_model`, `pids_config_file` and `sim_speed_factor` as hardware
params and ignores anything else **silently**. Friction, rotor inertia, mass and CoM are
MuJoCo's business and live in the MJCF.

### Contact detection

`RobotModel` uses contact **existence** (a geometric test), not contact force. The model
reconstructs state from joint feedback without the true actuator state, so its constraint
forces are approximate while interpenetration is exact. **Sim only** — on hardware this is
replaced by a torque-residual estimator behind the same accessor.

---

## Trajectory smoothness

The amplitude envelope is a **quintic smoothstep** (`6x⁵ − 15x⁴ + 10x³`), not a raised
cosine. Both are continuous in position and velocity, but a raised cosine has a nonzero
second derivative at the ramp's start, so acceleration steps. The quintic has zero first
*and* second derivative at both ends, which is what "no discontinuity in desired
acceleration" actually requires.

The leg bench uses a raised-cosine fade instead, where continuity in acceleration at the
start is enough. It is **not** used by `mode:=sweep`: a triangle wave is already continuous
in position, and fading its velocity in would destroy the one property the measurement
depends on — exactly constant velocity between reversals.

---

## Identification experiment design

### Why a grid of discrete frequencies, not a chirp

A sweep smears every frequency together. Inertia and gravity are separated by how they scale
with ω², and one sweep cannot do that separation; several fixed frequencies can. Use a chirp
**for finding resonance only** — never identify from it.

### Experiment modes

| Mode | What it is for |
|---|---|
| `hold` | Track whatever is published on `/pendulum/q_des` |
| `sine` | `q = center + A·env(t)·sin(2πft)` with analytic qd and qdd. **The** primary identification excitation |
| `chirp` | Linear frequency sweep. Resonance finding only |
| `torque` | **Open loop**, no feedforward and no PD. A slow ramp measures breakaway friction; a constant value measures torque-to-acceleration with no controller in the path |
| `idle` | Exactly zero torque — the free-swing logging mode. The only **calibration-free** measurement on the rig, since its result depends on no torque constant whatsoever |

### Log column design

Log the torque **terms separately** (`tau_ff`, `tau_p`, `tau_d`, `tau_coul`), not just the
sum. That is what answers "is the feedforward carrying the load, or is the PD covering for
it?" — a single `tau` column cannot.

Keep `tau_barrier` and `tau_brake` separate so the pipeline can **discard** any sample where
they are nonzero: a barrier push is not actuator dynamics and would corrupt the fit.

Log commanded torque beside delivered. That is how the leg's "torque loss" scare on
2026-12-13 was resolved — it turned out to be an artifact of sampling the ratio at command
spikes, which a side-by-side plot makes obvious.

---

## Miscellaneous

- `JointState` guarantees **no ordering**, and on hardware the broadcaster's order is not
  the `ros2_control` block's order. Resolve by name every message. `velocity` and `effort`
  are optional fields and the three arrays are not guaranteed to be the same length.
- In sim, an unclaimed joint is left uncontrolled by the MuJoCo plugin, so the other leg
  hangs limp and swings. Bench nodes must publish all six joints in sim and only the real
  motors on hardware.
- Zeroing the command on shutdown must happen **before** `rclcpp::shutdown()` — a destructor
  running after it cannot publish. Send it repeatedly: a single message sent as the process
  exits is not reliably delivered, and the thing being delivered is "stop pushing".
