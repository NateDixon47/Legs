#!/usr/bin/env python3
"""Type a target angle, watch the motor go there, log commanded vs. measured.

Interactive step-response tool for the bench rig. No trajectory, no sim, no sweep: you
give it a number, it holds that number on the command topic, and it logs every cycle so
the whole transient is captured, not just the endpoint.

Built because the feedback channel itself is under suspicion (as of 2026-12-02 the
`velocity` state interface was publishing what looks like temperature in Celsius, and the
logged position did not match what the motor visibly did). A single commanded step with a
shaft you can watch is the simplest case where "what the log says" and "what the motor
did" can be compared by eye, so it is the right instrument for checking the feedback path
before trusting any computed error again. That is also why all THREE state interfaces are
logged, not just position: if velocity or effort carry implausible values while position
looks right, the problem is in a specific field rather than the whole frame.

Commands, one per line:
    0.5            absolute target in radians (one value per joint, comma or space split)
    d 0.1          delta: move the target by this much, which is the safe way to step
    d -0.1
    h              hold: re-target wherever the shaft actually is right now
    s              print the current target, measured angle and error
    ! 5.0          confirm a jump that exceeded max_step
    q              quit (the motor holds its last target; it is NOT de-energized)

SAFE START: nothing is published until the hardware's joint_state_broadcaster has been
heard from, and the initial target is the MEASURED angle, so starting this node never
moves the shaft. A new target further than `max_step` from the current one is refused
until re-entered with a leading "!", which is there because a mistyped absolute angle is
the easy way to make this rig do something violent.

Usage, with the component active and both controllers switched on:

    ros2 run legs_description goto_position.py --ros-args \\
        -p joints:="[left_hip_pitch]" -p log_path:=/home/nate/legs_ws/logs/goto_log.csv

Log columns: time, step, t_since_cmd, then per joint
    <j>_cmd, <j>_motor, <j>_motor_vel, <j>_motor_eff
`step` increments on every accepted target, so each step response can be sliced out, and
`t_since_cmd` is seconds since that target was issued. Set log_path to "" to disable (via
the CLI that is -p log_path:="''", since -p log_path:= will not parse).
"""

import csv
import select
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class GotoPosition(Node):
    def __init__(self):
        super().__init__("goto_position")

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

        # Refuse a target further than this from the current one until it is confirmed.
        self.max_step = float(self.declare_parameter("max_step", 0.5).value)
        # Absolute backstop on any published angle, confirmed or not.
        self.limit = float(self.declare_parameter("limit", 6.5).value)

        log_path = self.declare_parameter(
            "log_path", "/home/nate/legs_ws/logs/goto_log.csv"
        ).value

        self.hw_pos = None       # latest measured positions, in self.joints order
        self.hw_vel = None
        self.hw_eff = None
        self.target = None       # what we are publishing
        self.step = 0            # increments on every accepted target
        self.step_t0 = None      # when the current target was issued
        self.pending = None      # a target awaiting "!" confirmation
        self.stopping = False

        self.log = None
        self.log_file = None
        self.log_t0 = None
        self.log_rows = 0
        if log_path:
            self.log_file = open(log_path, "w", newline="")
            self.log = csv.writer(self.log_file)
            header = ["time", "step", "t_since_cmd"]
            for j in self.joints:
                header += [f"{j}_cmd", f"{j}_motor", f"{j}_motor_vel", f"{j}_motor_eff"]
            self.log.writerow(header)

        self.create_subscription(JointState, hw_topic, self._on_hw, 10)
        self.pub = self.create_publisher(Float64MultiArray, command_topic, 10)
        self.timer = self.create_timer(1.0 / self.rate, self._tick)

        print(f"\ngoto_position: {len(self.joints)} joint(s) {self.joints}")
        print(f"  publishing to {command_topic} at {self.rate:g} Hz")
        print(f"  logging to {log_path}" if log_path else "  logging disabled")
        print(f"  max_step {self.max_step:g} rad, limit +/-{self.limit:g} rad")
        print("  commands: <angle> | d <delta> | h | s | ! <angle> | q\n")

    # ---------------------------------------------------------------- input

    def _drain_stdin(self):
        """Read whatever complete lines are waiting, without ever blocking.

        Deliberately not a reader thread: a thread parked in input() still holds the
        stdin buffer lock when the interpreter finalizes, which turns a clean quit into
        "Fatal Python error: _enter_buffered_busy" and a non-zero exit. select() keeps
        everything on the timer, and at 100 Hz it is just as responsive.
        """
        lines = []
        while True:
            try:
                ready, _, _ = select.select([sys.stdin], [], [], 0)
            except (OSError, ValueError):
                return lines           # stdin closed or not selectable
            if not ready:
                return lines
            line = sys.stdin.readline()
            if line == "":             # EOF: pipe closed or Ctrl-D
                self.stopping = True
                return lines
            lines.append(line)

    def _parse(self, line):
        """-> (kind, values) or (None, message). Never touches node state."""
        line = line.strip()
        if not line:
            return None, None
        head = line.split()[0].lower()

        if head in ("q", "quit", "exit"):
            return "quit", None
        if head in ("h", "hold"):
            return "hold", None
        if head in ("s", "status"):
            return "status", None

        confirm = head == "!"
        if confirm or head == "d":
            rest = line[len(head):]
        else:
            rest = line

        parts = [p for p in rest.replace(",", " ").split() if p]
        try:
            values = [float(p) for p in parts]
        except ValueError:
            return None, f"could not read numbers from {line!r}"

        if len(values) == 1 and len(self.joints) > 1:
            values = values * len(self.joints)   # one number applies to every joint
        if len(values) != len(self.joints):
            return None, (f"got {len(values)} value(s) for {len(self.joints)} joint(s)")

        if head == "d":
            return "delta", values
        return "confirmed" if confirm else "absolute", values

    def _apply(self, line):
        kind, values = self._parse(line)
        if kind is None:
            if values:
                print(f"  ? {values}")
            return

        if kind == "quit":
            self.stopping = True
            return
        if kind == "status":
            self._print_status()
            return
        if self.target is None:
            print("  not publishing yet; waiting for hardware joint states")
            return

        if kind == "hold":
            if self.hw_pos is None:
                print("  no measured position to hold")
                return
            new = list(self.hw_pos)
        elif kind == "delta":
            new = [self.target[i] + values[i] for i in range(len(self.joints))]
        else:
            new = list(values)

        jump = max(abs(new[i] - self.target[i]) for i in range(len(self.joints)))
        if kind not in ("confirmed", "hold") and jump > self.max_step:
            self.pending = new
            fmt = " ".join(f"{v:.4f}" for v in new)
            print(f"  REFUSED: {jump:.3f} rad jump exceeds max_step {self.max_step:g}. "
                  f"Re-enter as '! {fmt}' to confirm, or step there with 'd'.")
            return

        clamped = False
        for i, v in enumerate(new):
            if abs(v) > self.limit:
                new[i] = self.limit if v > 0.0 else -self.limit
                clamped = True
        if clamped:
            print(f"  clamped to the +/-{self.limit:g} rad backstop")

        self.target = new
        self.step += 1
        self.step_t0 = self.get_clock().now()
        print(f"  step {self.step}: target "
              f"{' '.join(f'{v:.4f}' for v in self.target)} rad")

    def _print_status(self):
        if self.target is None or self.hw_pos is None:
            print("  no data yet")
            return
        for i, j in enumerate(self.joints):
            err = self.hw_pos[i] - self.target[i]
            vel = "n/a" if not self.hw_vel else f"{self.hw_vel[i]:.4f}"
            eff = "n/a" if not self.hw_eff else f"{self.hw_eff[i]:.4f}"
            print(f"  {j}: target {self.target[i]:.4f}  measured {self.hw_pos[i]:.4f}  "
                  f"error {err:+.4f} rad  (vel {vel}, eff {eff})")

    # ---------------------------------------------------------------- ROS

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
        self.hw_eff = self._extract(msg, "effort")

    def _tick(self):
        # Read input first, but SEED THE TARGET BEFORE APPLYING IT: a command typed
        # while we were still waiting for the first hardware message used to be parsed
        # against target == None and silently dropped.
        lines = self._drain_stdin()

        if self.target is None:
            if self.hw_pos is None:
                if lines:
                    print("  waiting for hardware joint states; command ignored")
                self.get_logger().warn(
                    "waiting for hardware joint states; is the component active and "
                    "joint_state_broadcaster switched on?",
                    throttle_duration_sec=5.0,
                )
                return
            # Start by commanding exactly where the shaft already is.
            self.target = list(self.hw_pos)
            self.step_t0 = self.get_clock().now()
            print(f"  holding measured start "
                  f"{' '.join(f'{v:.4f}' for v in self.target)} rad; type a target")

        for line in lines:
            self._apply(line)

        if self.stopping:
            raise SystemExit

        self.pub.publish(Float64MultiArray(data=self.target))
        self._log_row()

    def _log_row(self):
        if self.log is None:
            return
        now = self.get_clock().now()
        if self.log_t0 is None:
            self.log_t0 = now
        since = (now - self.step_t0).nanoseconds * 1e-9 if self.step_t0 else 0.0
        row = [f"{(now - self.log_t0).nanoseconds * 1e-9:.6f}", self.step, f"{since:.6f}"]
        for i, _ in enumerate(self.joints):
            # NaN rather than a dropped row, so the columns stay aligned when a field is
            # missing. An all-NaN velocity or effort column is itself a finding.
            mot = float("nan") if self.hw_pos is None else self.hw_pos[i]
            vel = float("nan") if not self.hw_vel else self.hw_vel[i]
            eff = float("nan") if not self.hw_eff else self.hw_eff[i]
            row += [f"{self.target[i]:.6f}", f"{mot:.6f}", f"{vel:.6f}", f"{eff:.6f}"]
        self.log.writerow(row)
        self.log_rows += 1
        if self.log_rows % 100 == 0:
            self.log_file.flush()

    def close_log(self):
        if self.log_file is not None:
            self.log_file.flush()
            self.log_file.close()
            self.log_file = None
            print(f"  wrote {self.log_rows} log rows")


def main():
    rclpy.init()
    node = GotoPosition()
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
