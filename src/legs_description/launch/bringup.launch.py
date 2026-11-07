#!/usr/bin/env python3
"""Bring up the bipedal robot in MuJoCo via ros2_control.

  robot_state_publisher  -> /robot_description, /tf
  mujoco ros2_control_node (loads scene.xml + robot_description, steps MuJoCo)
  spawners: joint_state_broadcaster, position_controller

Control the legs (joint angles in rad):
  ros2 topic pub /position_controller/commands std_msgs/msg/Float64MultiArray \
    "data: [0.0, 0.5, 1.0, 0.0, 0.5, 1.0]"
"""

import os
import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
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

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([pkg, "urdf", "legs_feet.urdf"]),
            " headless:=",
            LaunchConfiguration("headless"),
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content.perform(context), value_type=str
        )
    }

    controllers = PathJoinSubstitution([pkg, "config", "controllers.yaml"])
    mujoco_plugins = PathJoinSubstitution([pkg, "config", "mujoco_ros2_control_plugins.yaml"])
    rviz_config = PathJoinSubstitution([pkg, "rviz", "bipedal.rviz"])

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="both",
            parameters=[robot_description, {"use_sim_time": True}],
        ),
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            emulate_tty=True,
            output="both",
            parameters=[
                {"use_sim_time": True},
                ParameterFile(controllers),
                ParameterFile(mujoco_plugins),
            ],
            # On Humble the controller_manager reads the URDF from /robot_description.
            remappings=(
                [("~/robot_description", "/robot_description")]
                if os.environ.get("ROS_DISTRO") == "humble"
                else []
            ),
        ),

    ]

    # Spawn all controllers in a single sequential call. Two parallel spawners
    # race on the controller-switch and trip a STRICT-switch abort.
    nodes.append(
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "imu_sensor_broadcaster",
                "effort_controller",
                "--param-file",
                controllers,
            ],
            output="both",
        )
    )

    # RViz (optional). Shows the robot from /robot_description; the legs animate
    # from /joint_states and the base from the odom->base_link TF below, so the
    # whole robot moves/falls in RViz exactly like MuJoCo.
    if LaunchConfiguration("rviz").perform(context) == "true":
        nodes.append(
            # Convert MuJoCo's floating-base odometry into the odom->base_link TF
            # (applying the 120-deg base-frame rotation) so RViz can place the base.
            Node(
                package="legs_description",
                executable="odom_to_tf.py",
                parameters=[{"use_sim_time": True}],
                output="both",
            )
        )
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config.perform(context)],
                parameters=[{"use_sim_time": True}],
                output="both",
            )
        )

    # Capture-point walking pipeline (always on):
    #   cp_node   -> /step      (planar foothold, stance-relative)
    #   traj_node -> /foot_pos, /swing_vel, /stance  (owns the gait state)
    #   wbc_node  -> /effort_controller/commands
    #
    # `inverse_dynamics` (resolved-acceleration ID) and `controller_node` (task-space
    # impedance) are the earlier controllers. Swap the executable name below to run one
    # of them instead -- all three consume the same topics. Run exactly one.
    mjcf_path = PathJoinSubstitution([pkg, "mujoco", "scene.xml"]).perform(context)
    nodes.append(
        Node(
            package="legs_control",
            executable="wbc_node",
            parameters=[{"use_sim_time": True, "mjcf_path": mjcf_path}],
            output="both",
        )
    )
    nodes.append(
        Node(
            package="legs_control",
            executable="traj_node",
            parameters=[{"use_sim_time": True, "mjcf_path": mjcf_path}],
            output="both",
        )
    )
    nodes.append(
        Node(
            package="footstep_planner",
            executable="cp_node",
            parameters=[{"use_sim_time": True, "mjcf_path": mjcf_path}],
            output="both",
        )
    )

    # Optional rosbag recording (record:=true). Timestamped output dir so each run
    # gets a fresh bag (ros2 bag record errors if the dir already exists). Ctrl-C the
    # launch to finalize the bag cleanly. Includes /clock so playback with --clock works
    # and /tf(+static)+/robot_description so RViz replays with no robot_state_publisher.
    if LaunchConfiguration("record").perform(context) == "true":
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        nodes.append(
            ExecuteProcess(
                cmd=[
                    "ros2", "bag", "record",
                    "-o", os.path.expanduser(f"~/legs_ws/bags/run_new"),
                    "/tf", "/tf_static", "/joint_states", "/clock", "/robot_description",
                    "/simulator/floating_base_state",
                    "/capture_point", "/left_foot", "/foot_pos", "/stance",
                ],
                output="screen",
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run MuJoCo without the Simulate window",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Also launch RViz to visualize the robot",
            ),
            DeclareLaunchArgument(
                "record",
                default_value="false",
                description="Record a timestamped rosbag of the run to ~/legs_ws/bags/",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
