#!/usr/bin/env python3
"""Bring up one bench RS03 motor through the vendored robstride_ros2 stack.

No MuJoCo and no sim time: this talks to a real motor on /dev/ttyUSB0.

This replaces bench_2motor.launch.py, which drove the retired robstride_hardware plugin.
Three things are structurally different and all three have bitten before:

  1. A TRANSPORT NODE IS NOW REQUIRED. robstride_ros2_control's driver opens no CAN
     device; it exchanges can_msgs/Frame on /to_can_bus and /from_can_bus. This file
     starts robstride_can_bridge to carry those to the serial adapter. On a machine with
     a real SocketCAN adapter you would run ros2_socketcan instead and pass bridge:=false.
  2. THE COMPONENT IS NAMED robstride_system, not RobstrideSystem.
  3. The bridge is deliberately NOT in the /bench namespace. The driver creates its own
     un-namespaced node for the CAN topics, so both ends use absolute names and a
     namespaced bridge would quietly fail to connect.

Launching this file does NOT energize the motor. The hardware component starts
UNCONFIGURED (see bench_1motor_rs2_controllers.yaml) and the controllers are loaded
inactive, because a controller cannot claim interfaces from a component that is not
configured.

Everything except the bridge lives under the /bench namespace, so every ros2 control call
needs -c /bench/controller_manager. Otherwise it talks to the simulator's manager, which
is also called /controller_manager:

  export CM="-c /bench/controller_manager"
  ros2 control list_hardware_components $CM     # plugin loaded? still unconfigured?

  # Opens the CAN transport and waits for the bridge on BOTH topics, giving up after
  # startup_connection_timeout_ms (3000). Motor stays de-energized; the shaft stays free.
  ros2 control set_hardware_component_state $CM robstride_system inactive

  # THE MOTOR ENERGIZES HERE. Clears faults, writes the 0x7028 watchdog and run mode 0,
  # confirms both by read-back, then enables and confirms a motion command.
  ros2 control set_hardware_component_state $CM robstride_system active

  ros2 control switch_controllers $CM --activate joint_state_broadcaster position_controller

Read the state back. joint_states carries position, velocity and effort only; temperature
and fault are hardware interfaces with no place on a JointState message, and temperature
is worth reading directly because it is the field the retired stack conflated with
velocity:

  ros2 control list_hardware_interfaces $CM
  ros2 topic echo /bench/joint_state_broadcaster/joint_states --once

Then command a small move, starting from the measured angle rather than zero. Use -r 2
rather than --once: a single publish is regularly lost to DDS discovery. The driver
REJECTS a command outside command_position_min/max (+/-1.0 rad) instead of clamping it:

  ros2 topic pub /bench/position_controller/commands std_msgs/msg/Float64MultiArray \
    "data: [<current_angle>]" -r 2

Shutting down, in this order: Ctrl-C the commander, then deactivate the CONTROLLERS, then
the component, then Ctrl-C this launch. Controllers first because deactivating a hardware
component does not deactivate the controllers claiming it, so an active
ForwardCommandController keeps writing its last buffered command every cycle.

  ros2 control switch_controllers $CM --deactivate position_controller joint_state_broadcaster
  ros2 control set_hardware_component_state $CM robstride_system inactive

Ctrl-C on this launch is the emergency stop. The driver's shutdown path sends zero then
stop commands to each motor, repeated shutdown_stop_repetitions times, but that path has
NOT yet been exercised on hardware under this stack: keep the bench power switch in reach.

The velocity and effort controllers are declared in the YAML but deliberately not spawned
here. Only one command controller may be active per joint; the driver refuses the switch
otherwise. Load one explicitly when you want it:

  ros2 run controller_manager spawner velocity_controller --inactive $CM \
    --param-file <share>/config/bench_1motor_rs2_controllers.yaml

Effort is the point of this migration, but treat it as dangerous until proven: no
command_effort_min/max is set, so its range is the full +/-60 Nm, and a torque command on
a loose bench motor accelerates it with nothing to push against.

Before launching: nothing else may hold the port. The bridge opens it exclusively, so the
old robstride_hardware process, the RobStride GUI and any stray can_bridge_node must all
be closed. brltty must not have grabbed the CH340, and your user needs to be in the
dialout group.
"""

import os

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue, ParameterFile
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    pkg = FindPackageShare("legs_description")

    port = LaunchConfiguration("port")
    bridge = LaunchConfiguration("bridge")

    # Only the single-motor rig exists under this stack so far. A 2motor variant needs a
    # second <joint> block in the URDF and a second entry in each controller's joints
    # list; add a rig argument here the way bench_2motor.launch.py does when it does.
    urdf_name = "bench_1motor_rs2.urdf"
    cfg_name = "bench_1motor_rs2_controllers.yaml"

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([pkg, "urdf", urdf_name]),
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content.perform(context), value_type=str
        )
    }

    controllers = PathJoinSubstitution([pkg, "config", cfg_name])

    return [
        # FIRST, and NOT namespaced. The component's on_configure waits for this node to
        # be present on both CAN topics before it will configure, and that wait is
        # bounded. Starting it here means it is always up by the time you run
        # set_hardware_component_state ... inactive by hand.
        #
        # Its own startup is not instant either: SerialTransport::connect() sends the
        # adapter's AT mode command and then sleeps 500 ms before reporting the port open.
        Node(
            package="robstride_can_bridge",
            executable="can_bridge_node",
            name="robstride_can_bridge",
            condition=IfCondition(bridge),
            emulate_tty=True,
            output="both",
            parameters=[{"port": port}],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace="bench",
            output="both",
            parameters=[robot_description],
        ),
        # The plain controller_manager node, not mujoco_ros2_control's.
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            # Namespaced because bringup.launch.py's MuJoCo node is ALSO called
            # /controller_manager, and so are its controllers. Without this the two
            # managers share node names and service calls land on whichever answers.
            namespace="bench",
            emulate_tty=True,
            output="both",
            parameters=[ParameterFile(controllers)],
            # On Humble the controller_manager reads the URDF from /robot_description;
            # relative here so it resolves to /bench/robot_description.
            remappings=(
                [("~/robot_description", "robot_description")]
                if os.environ.get("ROS_DISTRO") == "humble"
                else []
            ),
        ),
        # Loaded and configured, but left inactive: the hardware component is
        # UNCONFIGURED at startup, so its interfaces are not available to claim yet.
        # position only, on purpose. See the docstring for velocity and effort.
        Node(
            package="controller_manager",
            executable="spawner",
            namespace="bench",
            arguments=[
                "joint_state_broadcaster",
                "position_controller",
                "--inactive",
                "--controller-manager",
                "/bench/controller_manager",
                "--param-file",
                controllers,
            ],
            output="both",
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port",
                default_value="/dev/ttyUSB0",
                description="Serial device of the RobStride USB-CAN adapter",
            ),
            DeclareLaunchArgument(
                "bridge",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Start robstride_can_bridge. Set false when running the bridge by "
                    "hand in its own terminal, or when using ros2_socketcan instead"
                ),
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
