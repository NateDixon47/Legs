#!/usr/bin/env python3
"""Bring up the two bench RS03 motors through robstride_hardware.

No MuJoCo and no sim time: this talks to real motors on /dev/ttyUSB0.

Launching this file does NOT energize the motors. The hardware component starts
UNCONFIGURED (see bench_controllers.yaml) and the controllers are loaded inactive,
because a controller cannot claim interfaces from a component that is not configured.
Bring it up by hand:

  ros2 control list_hardware_components           # plugin loaded? still unconfigured?
  ros2 control set_hardware_component_state RobstrideSystem inactive   # motors enable HERE
  ros2 control set_hardware_component_state RobstrideSystem active
  ros2 control switch_controllers --activate joint_state_broadcaster position_controller
  ros2 topic echo /joint_states --once            # read where the shafts actually are

Then command a small move, starting from those measured angles rather than zero
(radians, in URDF joint order):

  ros2 topic pub /position_controller/commands std_msgs/msg/Float64MultiArray \
    "data: [<current_hip>, <current_knee>]"

Before launching: nothing else may hold the port (close the RobStride GUI), brltty
must not have grabbed the CH340, and your user needs to be in the dialout group.
"""

import os

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue, ParameterFile
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    pkg = FindPackageShare("legs_description")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([pkg, "urdf", "bench_2motor.urdf"]),
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content.perform(context), value_type=str
        )
    }

    controllers = PathJoinSubstitution([pkg, "config", "bench_controllers.yaml"])

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="both",
            parameters=[robot_description],
        ),
        # The plain controller_manager node, not mujoco_ros2_control's.
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            emulate_tty=True,
            output="both",
            parameters=[ParameterFile(controllers)],
            # On Humble the controller_manager reads the URDF from /robot_description.
            remappings=(
                [("~/robot_description", "/robot_description")]
                if os.environ.get("ROS_DISTRO") == "humble"
                else []
            ),
        ),
        # Loaded and configured, but left inactive: the hardware component is
        # UNCONFIGURED at startup, so its interfaces are not available to claim yet.
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "position_controller",
                "--inactive",
                "--param-file",
                controllers,
            ],
            output="both",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
