#!/usr/bin/env python3
"""Bring up the two bench RS03 motors through robstride_hardware.

No MuJoCo and no sim time: this talks to real motors on /dev/ttyUSB0.

Launching this file does NOT energize the motors. The hardware component starts
UNCONFIGURED (see bench_controllers.yaml) and the controllers are loaded inactive,
because a controller cannot claim interfaces from a component that is not configured.
Bring it up by hand:

Everything here lives under the /bench namespace, so every ros2 control call needs
-c /bench/controller_manager -- otherwise it talks to the simulator's manager, which is
also called /controller_manager:

  export CM="-c /bench/controller_manager"
  ros2 control list_hardware_components $CM        # plugin loaded? still unconfigured?
  ros2 control set_hardware_component_state $CM RobstrideSystem inactive   # link up, motors OFF
  ros2 control set_hardware_component_state $CM RobstrideSystem active     # motors enable HERE
  ros2 control switch_controllers $CM --activate joint_state_broadcaster position_controller
  ros2 topic echo /bench/joint_state_broadcaster/joint_states --once

Then command a small move, starting from those measured angles rather than zero
(radians, in URDF joint order):

  ros2 topic pub /bench/position_controller/commands std_msgs/msg/Float64MultiArray \
    "data: [<current_hip>, <current_knee>]"

Before launching: nothing else may hold the port (close the RobStride GUI), brltty
must not have grabbed the CH340, and your user needs to be in the dialout group.
"""

import os

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import DeclareLaunchArgument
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

    # rig:=2motor (normal) or rig:=1motor (diagnostic, one motor only -- see
    # urdf/bench_1motor.urdf for why). Selects the URDF and the controller config
    # together; they must agree on the joint list.
    rig = LaunchConfiguration("rig").perform(context)
    urdf_name = "bench_1motor.urdf" if rig == "1motor" else "bench_2motor.urdf"
    cfg_name = (
        "bench_1motor_controllers.yaml" if rig == "1motor" else "bench_controllers.yaml"
    )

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
                "rig",
                default_value="2motor",
                choices=["1motor", "2motor"],
                description="1motor runs the single-motor diagnostic rig",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
