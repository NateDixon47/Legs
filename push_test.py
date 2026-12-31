#!/usr/bin/env python3
"""Apply a single push to the robot in the MuJoCo sim.

Needs external_wrench_plugin enabled in
legs_description/config/mujoco_ros2_control_plugins.yaml.

    python3 push_test.py 50 y              # 50 N along +y for 0.1 s
    python3 push_test.py 50 -y             # same push the other way
    python3 push_test.py 80 x --duration 0.2
    python3 push_test.py 40 1,1,0          # diagonal, direction is normalised

What the robot feels is the impulse, force * duration, so 50 N for 0.1 s
injects about 0.39 m/s of base velocity on a 12.7 kg robot. Changing
--duration changes the severity even at the same force.
"""

import argparse
import math
import re
import sys

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point

from mujoco_ros2_control_msgs.msg import ExternalWrench, ExternalWrenchArray
from mujoco_ros2_control_msgs.srv import ApplyExternalWrench

SERVICE = "/external_wrench_plugin/apply_wrench"
BODY = "base"           # the floating base, as named in bipedal.xml

# Whole-robot centre of mass in the base body frame at the nominal standing
# pose, from mj_forward on scene.xml. The base origin sits 61 mm below it and
# 56 mm ahead of it, so a push at the origin also rolls or pitches the robot.
# This shifts as the legs swing; it is a good constant, not an exact one.
COM_IN_BASE = (-0.056, 0.000, 0.061)

AXES = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}


def direction(text):
    """Accept x, -y, +z or a free vector like 1,1,0. Returns a unit vector."""
    t = text.strip().lower()

    if "," in t:
        # Free vector: each component carries its own sign.
        try:
            v = [float(p) for p in t.split(",")]
        except ValueError:
            raise argparse.ArgumentTypeError(f"bad direction {text!r}")
        if len(v) != 3:
            raise argparse.ArgumentTypeError("vector direction needs 3 numbers")
    else:
        # Named axis, optionally signed.
        sign = 1.0
        if t[:1] in ("+", "-"):
            sign = -1.0 if t[0] == "-" else 1.0
            t = t[1:]
        if t not in AXES:
            raise argparse.ArgumentTypeError(f"bad direction {text!r}")
        v = [sign * c for c in AXES[t]]

    n = math.sqrt(sum(c * c for c in v))
    if n == 0.0:
        raise argparse.ArgumentTypeError("direction cannot be zero")
    return [c / n + 0.0 for c in v]   # + 0.0 avoids printing -0.0


def point(text):
    """Parse an x,y,z application point in the body frame."""
    try:
        v = [float(p) for p in text.strip().split(",")]
    except ValueError:
        raise argparse.ArgumentTypeError(f"bad point {text!r}")
    if len(v) != 3:
        raise argparse.ArgumentTypeError("point needs 3 numbers: x,y,z")
    return v


def protect_signs(argv):
    """Stop argparse reading a signed direction like -y as an option flag.

    A leading space is enough to make it a positional again, and direction()
    strips whitespace before parsing.
    """
    pattern = re.compile(r"[+-](?:[xyz]|[\d.,+-]+)")
    return [" " + a if pattern.fullmatch(a) else a for a in argv]


def seconds(value):
    d = Duration()
    d.sec = int(value)
    d.nanosec = int(round((value - d.sec) * 1e9))
    return d


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("force", type=float, help="push magnitude in newtons")
    ap.add_argument("direction", type=direction,
                    help="x, y, z (optionally signed) or a vector like 1,1,0, "
                         "in the world frame")
    ap.add_argument("--duration", type=float, default=0.1,
                    help="how long the push is held, seconds (default 0.1)")
    ap.add_argument("--ramp", type=float, default=0.0,
                    help="linear ramp-down window at the end, seconds")
    ap.add_argument("--at", type=point, default=[0.0, 0.0, 0.0],
                    metavar="X,Y,Z",
                    help="where the force is applied, in the body frame, "
                         "metres from the body origin (default 0,0,0)")
    ap.add_argument("--com", action="store_true",
                    help=f"apply at the robot centre of mass, {COM_IN_BASE}, "
                         "so the push translates without adding a moment")
    ap.add_argument("--body", default=BODY, help=f"MJCF body to push (default {BODY})")
    ap.add_argument("--service", default=SERVICE, help="apply_wrench service name")
    args = ap.parse_args(protect_signs(sys.argv[1:]))

    if args.ramp > args.duration:
        ap.error("--ramp must be <= --duration")
    at = list(COM_IN_BASE) if args.com else args.at

    fx, fy, fz = (args.force * c for c in args.direction)

    rclpy.init()
    node = rclpy.create_node("push_test")
    client = node.create_client(ApplyExternalWrench, args.service)

    try:
        if not client.wait_for_service(timeout_sec=10.0):
            print(f"No service at {args.service}.\n"
                  f"Is the sim running with external_wrench_plugin enabled?",
                  file=sys.stderr)
            return 1

        wrench = ExternalWrench()
        wrench.wrench.header.frame_id = args.body   # plugin keys off this
        wrench.wrench.header.stamp = node.get_clock().now().to_msg()
        wrench.wrench.wrench.force.x = fx
        wrench.wrench.wrench.force.y = fy
        wrench.wrench.wrench.force.z = fz
        wrench.application_point = Point(x=at[0], y=at[1], z=at[2])
        wrench.duration = seconds(args.duration)
        wrench.ramp_down_duration = seconds(args.ramp)

        req = ApplyExternalWrench.Request()
        req.wrenches = ExternalWrenchArray()
        req.wrenches.external_wrenches = [wrench]

        print(f"pushing {args.body} at "
              f"({at[0]:+.3f}, {at[1]:+.3f}, {at[2]:+.3f}) m: "
              f"[{fx:.1f}, {fy:.1f}, {fz:.1f}] N for {args.duration:.2f} s "
              f"({args.force * args.duration:.2f} N*s)")

        # The service does not return until the wrench expires.
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut,
                                         timeout_sec=args.duration + 10.0)
        if not fut.done():
            print("service did not return", file=sys.stderr)
            return 1

        res = fut.result()
        print(res.message if res.message else ("ok" if res.success else "failed"))
        return 0 if res.success else 1

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
