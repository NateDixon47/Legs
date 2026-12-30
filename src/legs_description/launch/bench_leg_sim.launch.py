#!/usr/bin/env python3
"""Simulated leg test stand: one leg following a task-space path in POSITION mode.

The sim-only rehearsal of the physical bench. Nothing here touches hardware.

  robot_state_publisher  -> /robot_description, /tf
  mujoco ros2_control_node (scene_bench.xml: base welded, no floor)
  spawners: joint_state_broadcaster, position_controller
  leg_bench_node         -> /position_controller/commands

Differences from bringup.launch.py, which is the walking robot:

  * scene_bench.xml instead of scene.xml, so the base is welded to the world and
    there is no ground plane. The freejoint stays, so nq/nv and the odometry
    publisher are unchanged.
  * control_mode:=position, so the 6 joints export a position command interface.
    bipedal.xml's actuators are still torque motors; the MuJoCo plugin runs its
    own per-joint PID over the position command (gains in bench_leg_pids.yaml),
    which is the same architecture as the RS03's internal loop in run mode 0.
  * wbc_node, traj_node and cp_node are NOT launched. This test has no dynamics,
    no QP and no gait state machine: the leg is a 3-joint arm driven by the
    analytic IK in utilities/leg.cpp.

DO NOT run this at the same time as bringup.launch.py. Both create a
/controller_manager and a /joint_state_broadcaster and both publish /joint_states,
so service calls land on whichever answers first and the two sets of joint states
interleave on one topic.

Run it:

  colcon build --packages-select legs_description legs_control
  source install/setup.bash
  ros2 launch legs_description bench_leg_sim.launch.py

scene_bench.xml, bench_leg_pids.yaml and bench_leg_controllers.yaml are NEW files,
and --symlink-install symlinks per FILE, so that build is required the first time
even though editing an existing file is not.

The leg starts limp at the singularity (knee ~= 0, fully extended). leg_bench_node
handles that itself: it ramps in JOINT space to the home pose before evaluating any
IK, so there is no manual pre-positioning step. Watch its log for

  "home reached; foot at (...) in the Leg frame"

then "starting line trajectory". A run is cycles*period plus the ramp, hold and
settle; with the defaults that is about 30 s. It writes leg_bench_log.csv in the
working directory, with the commanded foot position and the FK of the measured
angles side by side.

Useful overrides:

  shape:=circle            sagittal circle instead of a vertical sinusoid
  amplitude:=0.02          metres; clamped to the node's max_amplitude (0.06)
  period:=2.0              seconds per cycle
  side:=left               test the left leg instead
  headless:=true           no MuJoCo Simulate window
"""

import ast
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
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

    # control_mode:=position is what switches legs_feet.urdf's 6 command interfaces
    # from effort to position; mjcf:=scene_bench.xml is what welds the base and
    # removes the floor. Both are xacro args, so the walking configuration is
    # reached by simply not passing them.
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([pkg, "urdf", "legs_feet.urdf"]),
            " headless:=",
            LaunchConfiguration("headless"),
            " mjcf:=scene_bench.xml",
            " control_mode:=position",
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content.perform(context), value_type=str
        )
    }

    controllers = PathJoinSubstitution([pkg, "config", "bench_leg_controllers.yaml"])

    side = LaunchConfiguration("side").perform(context)

    # Parsed here rather than passed through as a parameter. A launch argument is
    # always a string, and handing "[1.0, 0.0, 0.0]" to the node as a double_array
    # needs a type the launch system will not infer; parsing it into a real Python
    # list of floats is both shorter and impossible to get silently wrong.
    def axis(name):
        raw = LaunchConfiguration(name).perform(context)
        v = [float(x) for x in ast.literal_eval(raw)]
        if len(v) != 3:
            raise RuntimeError(f"{name} needs 3 numbers, got {raw}")
        return v

    traj_axis = axis("traj_axis")
    traj_axis2 = axis("traj_axis2")

    # The command vector covers all six joints: a joint whose command interface is
    # never claimed is left uncontrolled by the plugin, so the untested leg would
    # hang limp and swing. leg_bench_node holds it at `home` instead. Order here
    # must match position_controller's joints list in the yaml.
    joints = [
        "left_hip_yaw", "left_hip_pitch", "left_knee",
        "right_hip_yaw", "right_hip_pitch", "right_knee",
    ]
    # Home pose, same order. Chosen by sweeping Leg::IK: it gives +/-134 mm of
    # symmetric vertical range, against only +/-62 mm from bipedal.xml's keyframe
    # pose, and keeps the knee well clear of its singularity at 0.
    home = [0.125, 0.9, 1.60, -0.125, -0.9, 1.60]

    return [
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
            ],
            # On Humble the controller_manager reads the URDF from /robot_description.
            remappings=(
                [("~/robot_description", "/robot_description")]
                if os.environ.get("ROS_DISTRO") == "humble"
                else []
            ),
        ),
        # One sequential spawner: two parallel ones race the controller switch and
        # trip a STRICT-switch abort, the same reason bringup.launch.py uses one.
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "position_controller",
                "--param-file",
                controllers.perform(context),
            ],
            output="both",
        ),
        Node(
            package="legs_control",
            executable="leg_bench_node",
            emulate_tty=True,
            output="both",
            parameters=[
                {
                    "use_sim_time": True,
                    "side": side,
                    "joints": joints,
                    "home": home,
                    "shape": LaunchConfiguration("shape"),
                    "traj_axis": traj_axis,
                    "traj_axis2": traj_axis2,
                    # value_type=float is NOT optional. A launch argument arrives as
                    # a string and the launch system infers its type, so
                    # amplitude:=0.04 becomes a double but period:=2 becomes an
                    # INTEGER, and the node -- which declared a double -- aborts with
                    # InvalidParameterTypeException before it publishes anything.
                    "amplitude": ParameterValue(LaunchConfiguration("amplitude"), value_type=float),
                    "period": ParameterValue(LaunchConfiguration("period"), value_type=float),
                    "cycles": ParameterValue(LaunchConfiguration("cycles"), value_type=float),
                    # Matches controller_manager's update_rate in the yaml, so the
                    # reference is not a staircase relative to the loop reading it.
                    "rate": 500.0,
                    "log_path": LaunchConfiguration("log_path"),
                }
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run MuJoCo without the Simulate window",
            ),
            DeclareLaunchArgument(
                "side",
                default_value="right",
                choices=["left", "right"],
                description="Which leg is on the stand (the physical rig is the right leg)",
            ),
            DeclareLaunchArgument(
                "shape",
                default_value="line",
                choices=["line", "circle"],
                description="line = vertical sinusoid (start here); circle = sagittal circle",
            ),
            # Leg-frame axes, NOT MuJoCo: x is lateral, y is vertical, z is fore-aft.
            # traj_axis alone drives shape:=line; shape:=circle sweeps the plane
            # spanned by traj_axis and traj_axis2.
            #   vertical (default)        traj_axis:='[0.0, 1.0, 0.0]'
            #   lateral, exercises yaw    traj_axis:='[1.0, 0.0, 0.0]'
            #   fore-aft                  traj_axis:='[0.0, 0.0, 1.0]'
            DeclareLaunchArgument(
                "traj_axis",
                default_value="[0.0, 1.0, 0.0]",
                description="Leg-frame axis the line sinusoid runs along "
                            "(x lateral, y vertical, z fore-aft)",
            ),
            DeclareLaunchArgument(
                "traj_axis2",
                default_value="[0.0, 0.0, 1.0]",
                description="Second Leg-frame axis, used only by shape:=circle",
            ),
            DeclareLaunchArgument(
                "amplitude",
                default_value="0.04",
                description="Metres. Clamped to the node's max_amplitude (0.06); "
                            "the IK has no solution past about 0.13 from this home",
            ),
            DeclareLaunchArgument(
                "period",
                default_value="4.0",
                description="Seconds per cycle",
            ),
            DeclareLaunchArgument(
                "cycles",
                default_value="5.0",
                description="How many cycles to run before settling",
            ),
            DeclareLaunchArgument(
                "log_path",
                default_value="logs/leg_bench_log.csv",
                description='CSV output path; "" disables logging',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
