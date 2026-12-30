#!/usr/bin/env python3
"""Mirror simulated joint positions onto the bench RobStride motors.

The sim and the hardware have to run in separate controller_manager processes: both
export `<joint>/position`, and the resource manager rejects duplicate interface keys.
This node is the link between them -- it reads the simulated robot's measured joint
positions and republishes a subset of them as position commands for the bench rig.

  bringup.launch.py        -> /joint_states          (sim, all 6 joints)
  this node                -> /bench/position_controller/commands
  bench_2motor.launch.py   -> the motors

Joints are resolved by NAME, not index: sensor_msgs/JointState makes no ordering
guarantee, and the `joints` parameter order is what the hardware expects (the order
the joints appear in the ros2_control block of bench_2motor.urdf).

SAFE START: on the first publish the output begins at the motors' *measured* position
and slews toward the sim at `ramp_rate` rad/s, so the motors do not jump to wherever
the sim happens to be. Once every joint is within `engage_tol` the node switches to
passing the sim positions straight through, and says so in the log. Run the sim
standing still until you see "engaged" -- if it is already walking, the moving target
means the ramp may never converge and the motors will just crawl after it.

This needs the hardware's own joint_state_broadcaster kept off /joint_states --
`use_local_topics: true` plus the /bench namespace moves it to
/bench/joint_state_broadcaster/joint_states. Without that, the sim's 6 joints and the
hardware's 2 interleave on one topic and this node CANNOT tell them apart: both carry
left_hip_pitch and left_knee, so the name check below passes and it would silently
mirror the hardware onto itself. With no hardware state arriving, the node refuses to
publish rather than guessing where the shafts are.

Every published command is logged to `log_path` (default
/home/nate/legs_ws/logs/mirror_log.csv) with, per joint, the simulated angle, the command
actually sent, and the motor's measured angle. sim->cmd shows what the clamp and the
ramp did; cmd->motor shows how well the motor tracked. Plot it with plot_mirror.py.
Set log_path to "" to disable.

Setting ramp_rate to 0.0 disables the ramp and engages immediately -- which means the
first command is a step to the sim's current angle. Only do that knowing where the
shafts already are.
"""

import csv
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class SimMirror(Node):
    def __init__(self):
        super().__init__("sim_mirror")

        # Order here must match the joint order in the hardware's ros2_control block.
        self.joints = list(
            self.declare_parameter("joints", ["left_hip_pitch", "left_knee"])
            .get_parameter_value()
            .string_array_value
        )
        sim_topic = self.declare_parameter("sim_topic", "/joint_states").value
        hw_topic = self.declare_parameter(
            "hw_topic", "/bench/joint_state_broadcaster/joint_states"
        ).value
        command_topic = self.declare_parameter(
            "command_topic", "/bench/position_controller/commands"
        ).value
        self.rate = float(self.declare_parameter("rate", 100.0).value)
        self.ramp_rate = float(self.declare_parameter("ramp_rate", 0.5).value)
        self.engage_tol = float(self.declare_parameter("engage_tol", 0.02).value)
        self.limit = float(self.declare_parameter("limit", 1.57).value)
        self.stale_after = float(self.declare_parameter("stale_after", 0.5).value)

        log_path = self.declare_parameter(
            "log_path", "/home/nate/legs_ws/logs/mirror_log.csv"
        ).value

        self.sim_pos = None        # latest simulated positions, in self.joints order
        self.hw_pos = None         # latest measured motor positions, same order
        self.out = None            # last command published
        self.engaged = False       # True once the ramp has converged
        self.last_sim_stamp = None # wall clock of the last usable sim message

        # One row per published command, so the time base matches what was actually sent.
        self.log = None
        self.log_file = None
        self.log_t0 = None
        self.log_rows = 0
        if log_path:
            self.log_file = open(log_path, "w", newline="")
            self.log = csv.writer(self.log_file)
            header = ["time", "engaged"]
            for j in self.joints:
                header += [f"{j}_sim", f"{j}_cmd", f"{j}_motor"]
            self.log.writerow(header)
            self.get_logger().info(f"logging to {log_path}")

        self.create_subscription(JointState, sim_topic, self._on_sim, 10)
        self.create_subscription(JointState, hw_topic, self._on_hw, 10)
        self.pub = self.create_publisher(Float64MultiArray, command_topic, 10)
        self.timer = self.create_timer(1.0 / self.rate, self._tick)

        self.get_logger().info(
            f"mirroring {self.joints} from {sim_topic} -> {command_topic} "
            f"at {self.rate:g} Hz (ramp {self.ramp_rate:g} rad/s)"
        )

    def _extract(self, msg):
        """Positions for self.joints, or None if this message doesn't carry them all."""
        index = {name: i for i, name in enumerate(msg.name)}
        try:
            return [msg.position[index[j]] for j in self.joints]
        except (KeyError, IndexError):
            return None

    def _on_sim(self, msg):
        values = self._extract(msg)
        if values is None:
            # The hardware's broadcaster publishing on the same topic lands here.
            self.get_logger().warn(
                f"{self.joints} not all present in a message on the sim topic "
                "-- is the hardware's joint_state_broadcaster remapped?",
                throttle_duration_sec=5.0,
            )
            return
        self.sim_pos = values
        self.last_sim_stamp = self.get_clock().now()

    def _on_hw(self, msg):
        values = self._extract(msg)
        if values is not None:
            self.hw_pos = values

    def _tick(self):
        if self.sim_pos is None:
            self.get_logger().warn(
                "waiting for simulated joint states...", throttle_duration_sec=5.0
            )
            return

        # Sim stopped publishing: hold. Not publishing leaves the forward command
        # controller on its last value, so the motors hold position.
        age = (self.get_clock().now() - self.last_sim_stamp).nanoseconds * 1e-9
        if age > self.stale_after:
            self.get_logger().warn(
                f"simulated joint states stale by {age:.2f} s -- holding",
                throttle_duration_sec=2.0,
            )
            return

        if self.out is None:
            # Start from where the shafts actually are.
            if self.ramp_rate > 0.0:
                if self.hw_pos is None:
                    self.get_logger().warn(
                        "waiting for hardware joint states before publishing "
                        "(set ramp_rate:=0.0 to skip, which steps straight to the sim angle)",
                        throttle_duration_sec=5.0,
                    )
                    return
                self.out = list(self.hw_pos)
            else:
                self.out = list(self.sim_pos)
                self.engaged = True
                self.get_logger().warn("ramp disabled -- engaging with a step")

        step = math.inf if self.engaged else self.ramp_rate / self.rate
        error = 0.0
        for i in range(len(self.joints)):
            target = max(-self.limit, min(self.limit, self.sim_pos[i]))
            delta = target - self.out[i]
            error = max(error, abs(delta))
            if abs(delta) > step:
                delta = step if delta > 0.0 else -step
            self.out[i] += delta

        if not self.engaged and error < self.engage_tol:
            self.engaged = True
            self.get_logger().info("engaged -- tracking the sim directly")

        self.pub.publish(Float64MultiArray(data=self.out))
        self._log_row()

    def _log_row(self):
        if self.log is None:
            return
        now = self.get_clock().now()
        if self.log_t0 is None:
            self.log_t0 = now
        row = [f"{(now - self.log_t0).nanoseconds * 1e-9:.6f}", int(self.engaged)]
        for i, _ in enumerate(self.joints):
            # hw_pos is None only when the ramp is disabled and no hardware state has
            # arrived yet; NaN keeps the column aligned rather than dropping the row.
            motor = float("nan") if self.hw_pos is None else self.hw_pos[i]
            row += [f"{self.sim_pos[i]:.6f}", f"{self.out[i]:.6f}", f"{motor:.6f}"]
        self.log.writerow(row)
        self.log_rows += 1
        if self.log_rows % 100 == 0:
            self.log_file.flush()

    def close_log(self):
        if self.log_file is not None:
            self.log_file.flush()
            self.log_file.close()
            self.log_file = None
            self.get_logger().info(f"wrote {self.log_rows} log rows")


def main():
    rclpy.init()
    node = SimMirror()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_log()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
