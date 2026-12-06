#!/usr/bin/env python3
"""Measure the round-trip latency of the CAN bridge: publish, motor replies, time it.

This is the one term in the delay budget that has never been measured. The sine sweeps
showed a constant ~25 ms of lag between a commanded angle and the angle reported back,
flat across a 6x frequency range, which means it is transport delay rather than a
bandwidth limit. About 5 ms of that is the controller_manager's update period and about
5 ms is sine_probe.py's own 100 Hz logging, leaving ~15 ms unaccounted for somewhere in
DDS, the serial bridge, and the motor's internal feedback filtering.

Knowing how that 15 ms splits matters because the two halves need different fixes:

  * delay on the way OUT (setpoint reaching the shaft) is corrected by leading the
    command, which the WBC can do because it already plans its trajectory forward;
  * delay on the way BACK (the shaft's true state reaching us) is a stale-sensor
    problem, and belongs in the state estimator as a forward prediction.

Leading the command by the full measured lag would zero out the lag that sine_probe.py
reports while leaving the motor physically EARLY by the feedback delay -- the plot would
look perfect and the robot would be wrong. So the split has to be measured, not assumed.

This script bounds it from below. A READ_PARAMETER request and its reply traverse
host -> DDS -> bridge -> serial -> motor -> serial -> bridge -> DDS -> host, which is
the same path a motion command and its feedback take, minus the motor's control-loop
and filtering work. Whatever is left over after subtracting this round trip from the
15 ms is the motor's own processing, and that part is almost all feedback delay.

NOTHING HERE MOVES THE MOTOR. A parameter read cannot command motion, and the motor is
left in whatever state it was already in. Run it with the bridge alone -- no
controller_manager, no controllers, no enable:

    ros2 launch legs_description bench_rs2.launch.py bridge:=true
    ros2 run legs_description ping_bridge.py

Reading the output:

  * median is the number to use for compensation.
  * the spread between median and p99 is jitter, and jitter CANNOT be compensated --
    a lead constant only corrects the fixed part, so the tail has to fit inside the
    control loop's stability margin.
  * `stale` counts replies that arrived after their trial's timeout and were drained at
    the start of a later trial. It must be 0 for the timings to be trustworthy; a
    nonzero count means some samples may be matched to the wrong request.

Parameters:
    can_tx_topic  topic the bridge subscribes to  (default /to_can_bus)
    can_rx_topic  topic the bridge publishes on   (default /from_can_bus)
    motor_id      CAN id of the motor             (default 1)
    host_id       our own id, must match the URDF (default 253)
    index         parameter to read               (default 0x7005, RUN_MODE)
    count         number of pings                 (default 1000)
    rate_hz       how fast to ping                (default 50.0)
    timeout_ms    give up on a reply after this   (default 100.0)
    settle_ms     listen for late replies after
                  each trial, counting them stale (default 5.0)
    qos_depth     depth of both queues            (default 10)
    log_path      CSV of every sample, "" to skip (default "")
"""

import csv
import math
import time

import rclpy
from can_msgs.msg import Frame
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# From robstride_driver/src/protocol.hpp. Type codes live in bits 28..24 of the 29-bit
# extended id; READ_PARAMETER is 17 and the motor answers with the same type code.
TYPE_READ_PARAMETER = 17
INDEX_RUN_MODE = 0x7005


def base_id(type_code, data_area_2, destination):
    """The driver's base_id(): (type & 0x1f) << 24 | data_area_2 << 8 | destination."""
    return ((type_code & 0x1F) << 24) | ((data_area_2 & 0xFFFF) << 8) | (destination & 0xFF)


class PingBridge(Node):

    def __init__(self):
        super().__init__("ping_bridge")

        self.declare_parameter("can_tx_topic", "/to_can_bus")
        self.declare_parameter("can_rx_topic", "/from_can_bus")
        self.declare_parameter("motor_id", 1)
        self.declare_parameter("host_id", 253)
        self.declare_parameter("index", INDEX_RUN_MODE)
        self.declare_parameter("count", 1000)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("timeout_ms", 100.0)
        self.declare_parameter("settle_ms", 5.0)
        self.declare_parameter("qos_depth", 10)
        self.declare_parameter("log_path", "")

        g = self.get_parameter
        tx_topic = g("can_tx_topic").value
        rx_topic = g("can_rx_topic").value
        self.motor_id = int(g("motor_id").value)
        self.host_id = int(g("host_id").value)
        self.index = int(g("index").value)
        self.count = int(g("count").value)
        self.period = 1.0 / float(g("rate_hz").value)
        self.timeout = float(g("timeout_ms").value) / 1000.0
        self.settle = float(g("settle_ms").value) / 1000.0
        self.log_path = g("log_path").value
        depth = int(g("qos_depth").value)

        # The bridge hardcodes reliable + volatile on BOTH of its endpoints (see
        # can_transport.cpp in the driver, which the bridge was written to match). A
        # best-effort publisher against a reliable subscriber delivers nothing at all,
        # with no error anywhere, so these settings are not optional.
        qos = QoSProfile(
            depth=depth,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.tx_topic = tx_topic
        self.rx_topic = rx_topic
        self.pub = self.create_publisher(Frame, tx_topic, qos)
        self.sub = self.create_subscription(Frame, rx_topic, self.on_rx, qos)

        # Request goes to the motor, so destination is the motor and data_area_2 is us.
        self.request_id = base_id(TYPE_READ_PARAMETER, self.host_id, self.motor_id)
        # The reply comes back with those two swapped: the motor is the source and we
        # are the destination. decode_parameter_response() in protocol.cpp checks
        # (id & 0xff) == host_id and ((id >> 8) & 0xff) == motor_id.
        self.reply_id = base_id(TYPE_READ_PARAMETER, self.motor_id, self.host_id)

        self.t_sent = None
        self.result = None
        self.value = None
        self.stale = 0

        self.get_logger().info(
            f"tx {tx_topic} id {self.request_id} (0x{self.request_id:08X})  ->  "
            f"rx {rx_topic} id {self.reply_id} (0x{self.reply_id:08X})"
        )

    def make_request(self):
        msg = Frame()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.id = self.request_id
        msg.is_extended = True
        msg.is_rtr = False
        msg.is_error = False
        msg.dlc = 8
        data = [0] * 8
        data[0] = self.index & 0xFF
        data[1] = (self.index >> 8) & 0xFF
        # A list, not bytes: the field is uint8[8] and rclpy feeds it to numpy.array(),
        # which rejects a bytes object outright.
        msg.data = data
        return msg

    def on_rx(self, msg):
        # Timestamp FIRST, before any filtering, so the number never includes our own
        # bookkeeping. This runs inside spin_once() on the main thread.
        t = time.perf_counter()

        if not msg.is_extended or msg.id != self.reply_id:
            return
        # int() on every byte: msg.data is a numpy uint8 array, and shifting a uint8
        # left by 8 does not widen the way a Python int does.
        if (int(msg.data[0]) | (int(msg.data[1]) << 8)) != self.index:
            return

        if self.t_sent is None:
            # A reply to a request we already timed out on. Counted, never timed: if we
            # matched it to the request now in flight the latency would read far too low.
            self.stale += 1
            return

        self.result = t - self.t_sent
        self.value = (
            int(msg.data[4])
            | (int(msg.data[5]) << 8)
            | (int(msg.data[6]) << 16)
            | (int(msg.data[7]) << 24)
        )

    def drain(self):
        """Clear anything already queued, so a trial never matches an earlier reply."""
        self.t_sent = None
        for _ in range(50):
            rclpy.spin_once(self, timeout_sec=0.0)

    def peers(self):
        """Is something listening to our requests, and is something sending replies?"""
        return (
            self.count_subscribers(self.tx_topic) > 0,
            self.count_publishers(self.rx_topic) > 0,
        )

    def wait_for_bridge(self, timeout_s=10.0):
        """The bridge must be up before we start, or every ping just times out."""
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline:
            if self.peers() == (True, True):
                # Discovery matching the endpoints is not the same as them being ready
                # to carry traffic; a short settle avoids losing the first few pings.
                time.sleep(0.2)
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    def run(self):
        if not self.wait_for_bridge():
            tx_ok, rx_ok = self.peers()
            self.get_logger().error(
                "No bridge on those topics. Is can_bridge_node running?  "
                f"{self.tx_topic}: {'subscriber found' if tx_ok else 'NOBODY LISTENING'}  "
                f"{self.rx_topic}: {'publisher found' if rx_ok else 'NOBODY PUBLISHING'}"
            )
            return 1

        samples = []
        timeouts = 0
        rows = []
        next_t = time.perf_counter()

        for i in range(self.count):
            self.drain()
            self.result = None

            self.t_sent = time.perf_counter()
            self.pub.publish(self.make_request())

            deadline = self.t_sent + self.timeout
            while self.result is None and time.perf_counter() < deadline:
                rclpy.spin_once(self, timeout_sec=0.001)

            if self.result is None:
                timeouts += 1
                rows.append((i, "", ""))
            else:
                samples.append(self.result)
                rows.append((i, f"{self.result * 1000.0:.4f}", self.value))

            # Absorb a late or duplicate reply into the trial it belongs to. Without
            # this, one arriving a few ms after the deadline would still be in flight
            # when the next request goes out, get matched to it, and report a round trip
            # far shorter than the truth -- the failure that showed up on the bench when
            # two things were answering the same request. Anything caught here is
            # counted as stale rather than timed, so a contaminated run is visible
            # instead of quietly producing good-looking numbers.
            self.t_sent = None
            settle_end = time.perf_counter() + self.settle
            while time.perf_counter() < settle_end:
                rclpy.spin_once(self, timeout_sec=0.001)

            if (i + 1) % 200 == 0:
                self.get_logger().info(
                    f"{i + 1}/{self.count}   {len(samples)} ok, {timeouts} timed out"
                )

            next_t += self.period
            sleep = next_t - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)
            else:
                # Falling behind the requested rate: reset the schedule rather than
                # trying to catch up, which would burst and distort the measurement.
                next_t = time.perf_counter()

        self.report(samples, timeouts)
        if self.log_path:
            self.write_log(rows)
        return 0

    def report(self, samples, timeouts):
        n = len(samples)
        print()
        print(f"pings {self.count}   replies {n}   timed out {timeouts}   stale {self.stale}")

        if n == 0:
            print("No replies. The bridge is up but the motor is not answering -- check")
            print("power, the CAN id, and that host_id matches the URDF.")
            return

        ms = sorted(s * 1000.0 for s in samples)

        def pct(p):
            if len(ms) == 1:
                return ms[0]
            k = p / 100.0 * (len(ms) - 1)
            lo = int(math.floor(k))
            hi = min(lo + 1, len(ms) - 1)
            return ms[lo] + (ms[hi] - ms[lo]) * (k - lo)

        mean = sum(ms) / n
        sd = math.sqrt(sum((x - mean) ** 2 for x in ms) / n) if n > 1 else 0.0

        print()
        print("  round trip, milliseconds")
        print(f"    min      {ms[0]:7.3f}")
        print(f"    p50      {pct(50):7.3f}      <- use this one for compensation")
        print(f"    mean     {mean:7.3f}")
        print(f"    p90      {pct(90):7.3f}")
        print(f"    p99      {pct(99):7.3f}      <- jitter; cannot be compensated")
        print(f"    max      {ms[-1]:7.3f}")
        print(f"    stddev   {sd:7.3f}")
        print()
        print(f"  parameter 0x{self.index:04X} read back as {self.value}")

        if self.stale:
            print()
            print(f"  WARNING: {self.stale} stale replies were drained. Some timings may")
            print("  be unreliable; raise timeout_ms or lower rate_hz and re-run.")

    def write_log(self, rows):
        with open(self.log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["ping", "rtt_ms", "value"])
            w.writerows(rows)
        print(f"\n  wrote {self.log_path}")


def main():
    rclpy.init()
    node = PingBridge()
    rc = 1
    try:
        rc = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
