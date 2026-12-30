#!/usr/bin/env python3
"""Stream a sine position command to the bench rig and log command vs. measured angle.

This is the ROS-side twin of the SDK's own test_initialize sweep. Same shape of motion,
same 100 Hz streaming, but routed through robstride_hardware and a
forward_command_controller instead of calling MotorInterface directly, so the two can be
compared run for run.

Why it exists: a single large step command tracks fine (5 rad, confirmed 2026-12-02) and a
slow streamed sine tracks fine (+/-0.2 rad over 4 s, confirmed 2026-11-07), but
sim_mirror.py driving the same motor oscillates at ~2.5 Hz / +/-0.9 rad. The one thing the
failing case does that neither working case does is stream a setpoint that keeps MOVING at
close to MAX_VEL. RunMode::POSITION is PP -- a trapezoidal profile generator, not a
streaming mode -- so every LOC_REF write makes it re-plan from its current state. This node
sweeps the commanded velocity so the point where that breaks down can be found:

    peak velocity      vpk = amp * w
    peak acceleration  apk = amp * w^2  =  vpk^2 / amp        (w = 2*pi/period)

Hold `amp` fixed and walk `period` down, so the motion gets faster without getting bigger.
Both numbers are printed before anything moves, to be checked against the motor's own
MAX_VEL / ACC_SET. Acceleration binds before velocity whenever w > ACC_SET/MAX_VEL, which
is period < ~1.26 s at the current 10 / 2.0 limits.

SAFE START: nothing is published until the hardware's own joint_state_broadcaster has been
heard from, because the sine is centred on the MEASURED angle. sin(0) = 0, so the first
command equals where the shaft already is and there is no step at the start. The node then
holds that angle for `settle` seconds, runs `cycles` full back-and-forths, holds the start
angle again, prints the tracking error and exits. It never publishes an absolute angle it
did not derive from a measurement.

Run it against the 1-motor rig, after the component is active and the controllers are
switched on:

    ros2 run legs_description sine_probe.py --ros-args \\
        -p joints:="[left_hip_pitch]" -p period:=1.0 -p cycles:=4

Logs every published command to `log_path` (default /home/nate/legs_ws/logs/sine_log.csv) as
`time, phase, <j>_cmd, <j>_motor, <j>_motor_vel`. Measured velocity is included because the
oscillation's amplitude in velocity is what made it obvious in mirror_log.csv. Set log_path
to "" to disable (via the CLI that is -p log_path:="''", since -p log_path:= will not parse).

Note plot_mirror.py will NOT read this file: it derives its subplots from the `<joint>_sim`
columns that sim_mirror.py writes, and exits if there are none. There is no simulator in
this path, so there is no sim column to write.
"""

import csv
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class SineProbe(Node):
    def __init__(self):
        super().__init__("sine_probe")

        # Order here must match the joint order in the hardware's ros2_control block.
        self.joints = list(
            self.declare_parameter("joints", ["left_hip_pitch"])
            .get_parameter_value()
            .string_array_value
        )
        hw_topic = self.declare_parameter(
            "hw_topic", "/bench/joint_state_broadcaster/joint_states"
        ).value
        command_topic = self.declare_parameter(
            "command_topic", "/bench/position_controller/commands"
        ).value
        self.rate = float(self.declare_parameter("rate", 100.0).value)
        self.amp = float(self.declare_parameter("amp", 0.2).value)
        self.period = float(self.declare_parameter("period", 4.0).value)
        self.cycles = int(self.declare_parameter("cycles", 1).value)
        self.settle = float(self.declare_parameter("settle", 1.0).value)

        # Absolute backstop on the published angle. The sine cannot run away on its own --
        # it is bounded by start +/- amp -- so this only catches a start position or an amp
        # that was not what we thought. Generous by default: the shaft has legitimately
        # been driven to 5 rad on the bench.
        self.limit = float(self.declare_parameter("limit", 6.5).value)

        log_path = self.declare_parameter(
            "log_path", "/home/nate/legs_ws/logs/sine_log.csv"
        ).value

        if self.amp <= 0.0 or self.period <= 0.0 or self.cycles < 1 or self.rate <= 0.0:
            raise ValueError("amp, period and rate must be positive and cycles at least 1")

        self.hw_pos = None       # latest measured positions, in self.joints order
        self.hw_vel = None       # latest measured velocities, same order
        self.start = None        # measured angles the sine is centred on
        self.out = None          # last command published
        self.clamped = False     # whether self.limit has ever bitten

        # Phases, in ticks: hold the start angle, sweep, hold it again.
        self.k = 0
        self.settle_ticks = int(round(self.settle * self.rate))
        self.sweep_ticks = int(round(self.cycles * self.period * self.rate))
        self.sweep_end = self.settle_ticks + self.sweep_ticks
        self.total_ticks = self.sweep_end + self.settle_ticks

        # Tracking error, accumulated over the sweep only: the settle phases are a constant
        # command and would flatter the result.
        self.max_err = [0.0] * len(self.joints)
        self.sq_err = [0.0] * len(self.joints)
        self.err_n = 0

        self.log = None
        self.log_file = None
        self.log_t0 = None
        self.log_rows = 0
        if log_path:
            self.log_file = open(log_path, "w", newline="")
            self.log = csv.writer(self.log_file)
            header = ["time", "phase"]
            for j in self.joints:
                header += [f"{j}_cmd", f"{j}_motor", f"{j}_motor_vel"]
            self.log.writerow(header)
            self.get_logger().info(f"logging to {log_path}")

        self.create_subscription(JointState, hw_topic, self._on_hw, 10)
        self.pub = self.create_publisher(Float64MultiArray, command_topic, 10)
        self.timer = self.create_timer(1.0 / self.rate, self._tick)

        w = 2.0 * math.pi / self.period
        self.get_logger().info(
            f"sine on {self.joints}: amp {self.amp:g} rad, period {self.period:g} s, "
            f"{self.cycles} cycle(s) at {self.rate:g} Hz"
        )
        self.get_logger().info(
            f"  demands peak velocity {self.amp * w:.3f} rad/s, "
            f"peak acceleration {self.amp * w * w:.3f} rad/s^2"
        )

    def _extract(self, msg, field):
        """`field` for self.joints, or None if this message doesn't carry them all."""
        index = {name: i for i, name in enumerate(msg.name)}
        values = getattr(msg, field)
        try:
            return [values[index[j]] for j in self.joints]
        except (KeyError, IndexError):
            return None

    def _on_hw(self, msg):
        values = self._extract(msg, "position")
        if values is None:
            self.get_logger().warn(
                f"{self.joints} not all present on the hardware topic",
                throttle_duration_sec=5.0,
            )
            return
        self.hw_pos = values
        self.hw_vel = self._extract(msg, "velocity")

    def _tick(self):
        if self.start is None:
            # Centre the sine on the measured angle. Without this there is nothing to
            # publish that isn't a guess about where the shaft is.
            if self.hw_pos is None:
                self.get_logger().warn(
                    "waiting for hardware joint states; is the component active and "
                    "joint_state_broadcaster switched on?",
                    throttle_duration_sec=5.0,
                )
                return
            self.start = list(self.hw_pos)
            lo = [f"{s - self.amp:.4f}" for s in self.start]
            hi = [f"{s + self.amp:.4f}" for s in self.start]
            self.get_logger().info(
                f"start {[f'{s:.4f}' for s in self.start]} rad; "
                f"commanding between {lo} and {hi} rad"
            )

        if self.k >= self.total_ticks:
            self._finish()
            return

        if self.k < self.settle_ticks:
            phase, offset = "settle_in", 0.0
        elif self.k < self.sweep_end:
            t = (self.k - self.settle_ticks) / self.rate
            phase = "sweep"
            offset = self.amp * math.sin(2.0 * math.pi * t / self.period)
        else:
            phase, offset = "settle_out", 0.0

        self.out = []
        for i in range(len(self.joints)):
            value = self.start[i] + offset
            if abs(value) > self.limit:
                value = self.limit if value > 0.0 else -self.limit
                if not self.clamped:
                    self.clamped = True
                    self.get_logger().error(
                        f"command clamped to +/-{self.limit:g} rad -- the sweep is NOT the "
                        "shape that was asked for; check the start position and amp"
                    )
            self.out.append(value)

        self.pub.publish(Float64MultiArray(data=self.out))

        # Measured against the command just sent. The reply the motor is answering is one
        # cycle old, exactly as in the SDK's own test, so the two numbers are comparable.
        if phase == "sweep" and self.hw_pos is not None:
            for i in range(len(self.joints)):
                err = abs(self.hw_pos[i] - self.out[i])
                self.max_err[i] = max(self.max_err[i], err)
                self.sq_err[i] += err * err
            self.err_n += 1

        self._log_row(phase)
        self.k += 1

    def _log_row(self, phase):
        if self.log is None:
            return
        now = self.get_clock().now()
        if self.log_t0 is None:
            self.log_t0 = now
        row = [f"{(now - self.log_t0).nanoseconds * 1e-9:.6f}", phase]
        for i, _ in enumerate(self.joints):
            # NaN rather than a dropped row, so the columns stay aligned if a hardware
            # message is missing or the broadcaster publishes no velocity.
            motor = float("nan") if self.hw_pos is None else self.hw_pos[i]
            vel = float("nan") if not self.hw_vel else self.hw_vel[i]
            row += [f"{self.out[i]:.6f}", f"{motor:.6f}", f"{vel:.6f}"]
        self.log.writerow(row)
        self.log_rows += 1
        if self.log_rows % 100 == 0:
            self.log_file.flush()

    def _finish(self):
        self.timer.cancel()
        if self.err_n:
            for i, j in enumerate(self.joints):
                rms = math.sqrt(self.sq_err[i] / self.err_n)
                self.get_logger().info(
                    f"{j}: max tracking error {self.max_err[i]:.4f} rad, "
                    f"RMS {rms:.4f} rad over {self.err_n} samples"
                )
        else:
            self.get_logger().warn("no hardware state during the sweep; no error computed")
        self.get_logger().info(
            "done; the controller holds the last command, so the shaft stays where it is"
        )
        raise SystemExit

    def close_log(self):
        if self.log_file is not None:
            self.log_file.flush()
            self.log_file.close()
            self.log_file = None
            self.get_logger().info(f"wrote {self.log_rows} log rows")


def main():
    rclpy.init()
    node = SineProbe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.close_log()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
