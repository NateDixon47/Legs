#!/usr/bin/env python3
"""Simulated single-motor pendulum rig, driven by gravity feedforward + PD in TORQUE mode.

The sim rehearsal for the physical pendulum test rig. Nothing here touches hardware.

  robot_state_publisher  -> /robot_description, /tf
  mujoco ros2_control_node (pendulum.xml, with the MuJoCo Simulate window)
  spawners: joint_state_broadcaster, effort_controller
  pendulum_node          -> /effort_controller/commands

Run it:

  colcon build --packages-select legs_description legs_control
  source install/setup.bash
  ros2 launch legs_description pendulum_sim.launch.py

It writes pendulum_log.csv in the working directory. Plot it with:

  python3 src/legs_description/scripts/plot_pendulum.py pendulum_log.csv

The log splits the torque into its terms (tau_ff, tau_p, tau_d, tau_coul) rather than only
logging the total, which is what answers "is the feedforward carrying the load, or is the
PD covering for it?".

Then command a target angle, in radians from plumb:

  ros2 topic pub -1 /pendulum/q_des std_msgs/msg/Float64 "{data: 0.5}"     # 28.6 deg
  ros2 topic pub -1 /pendulum/q_des std_msgs/msg/Float64 "{data: -0.8}"
  ros2 topic pub -1 /pendulum/q_des std_msgs/msg/Float64 "{data: 0.0}"     # back to plumb

pendulum_node ramps toward the target at `slew` rad/s rather than stepping to it. A step
demands infinite acceleration, saturates the clamp, and then what you are watching is the
clamp rather than the loop -- that mistake invalidated a whole gain sweep on the leg.

DEFAULT GAINS ARE kp 30 / kd 3, measured 2026-12-15: zero clamping over a 0.6 Hz sine,
5.9 mrad tracking, 2.43 Nm peak. They are chosen for IDENTIFICATION, where saturation-free
data matters and tracking accuracy does not.

kp 100 was the default for one day and is NOT safe here: it clamped 81% of a 0.6 Hz sine
run. Its closed-loop resonance, sqrt(kp/I) = 4.2 Hz, sits exactly where 25 ms of delay has
eaten the phase margin, so it saturates and the saturation sustains itself. Note also that
the kp 100 "verified stable" claim came from a sim that had a COLLISION BUG (the arm was
grinding inside the motor housing geom, absorbing ~1.3 Nm); every gain conclusion from
before 2026-12-15 was taken against that broken plant and should be re-checked.
kp 200 was the default until 2026-12-14 and it OSCILLATES once the delay is in -- it had
been chosen against a delay-free sim, which is exactly the trap the realism knobs exist to
close. Treat any gain set derived without delay as unvalidated.

Gains are launch arguments, so a sweep is just a relaunch:

  ros2 launch legs_description pendulum_sim.launch.py kp:=400.0 kd:=8.0
  ros2 launch legs_description pendulum_sim.launch.py slew:=3.0      faster, harder test
  ros2 launch legs_description pendulum_sim.launch.py headless:=true no viewer

WHAT THIS SIM MODELS, as of 2026-12-14 (it modelled none of it before):

  * 20 ms of injected transport delay plus the 5 ms control period = the rig's measured
    25.3 ms. This is what bounds kd: kd_crit = pi*I/(2T), about 8.8 for this arm
    (it was 9.4 before the arm was measured; I fell 0.15001 -> 0.141591).
  * Encoder quantization at 0.000384 rad/LSB.
  * The motor's own velocity-estimate noise, 0.077 rad/s.
  * 200 Hz control, matching the rig rather than the leg sim's 500.

Each is a launch argument, so you can measure what it costs by switching it off:

  sim_delay_ms:=0.0    watch a kd that was fine become fine for the WRONG reason
  vel_noise:=0.0       see how much of the roughness was kd amplifying noise
  enc_lsb:=0.0

WHAT IT STILL DOES NOT HAVE:

  * Friction is pendulum.xml's `frictionloss` and `damping`, both PLACEHOLDERS. The arm
    itself is now measured but its friction is not. Friction buys ~2.5x of kd margin and
    it DRIFTS as the motor warms, so a gain set leaning on it is not trustworthy.
  * armature (rotor inertia) in pendulum.xml is 0.0 and certainly wrong. Measure it from
    the free-swing period: I_total = m*g*r*(T_swing/2pi)^2, predicted 1.2798 s at SMALL
    amplitude -- the period grows +7.3% by 60 deg, and since I goes as T^2 that is a 15%
    error in I, three times the armature being hunted. See pendulum.xml.
  * The arm's own inertia is a UNIFORM-BOX assumption worth up to 5% of I_total, and the
    free swing returns I_arm + I_actuator as one lump. Take I_arm from Onshape mass
    properties about the mounting axis before believing any identified armature.
  * No cogging torque (ripple fixed in ANGLE, ~2 deg period) and no current-loop lag
    (measured torque overshot commanded by 54% on transients on the leg).
  * The plugin's own internal timing is not covered by sim_delay_ms, which only delays
    the host path. scripts/pendulum_sim.py models the whole chain explicitly and stays
    the more faithful of the two for stability boundaries.
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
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

    headless = LaunchConfiguration("headless").perform(context).lower() in ("true", "1")
    # Headless has no play button, so the physics thread would sit paused, /clock would
    # never tick, and the controller switch would time out after 5 s. Pace it at real time
    # instead. With the viewer up, -1.0 hands pacing to the UI so pause/step work.
    sim_speed = LaunchConfiguration("sim_speed").perform(context)
    if sim_speed == "auto":
        sim_speed = "1.0" if headless else "-1.0"

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([pkg, "urdf", "pendulum_sim.urdf"]),
            " headless:=",
            LaunchConfiguration("headless"),
            " mjcf:=pendulum.xml",
            " control_mode:=effort",
            " sim_speed:=",
            sim_speed,
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content.perform(context), value_type=str
        )
    }

    controllers = PathJoinSubstitution([pkg, "config", "pendulum_controllers.yaml"])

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
            remappings=(
                [("~/robot_description", "/robot_description")]
                if os.environ.get("ROS_DISTRO") == "humble"
                else []
            ),
        ),
        # One sequential spawner: two parallel ones race the controller switch and trip a
        # STRICT-switch abort, the same reason bench_leg_sim.launch.py uses one.
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "effort_controller",
                "--param-file",
                controllers.perform(context),
            ],
            output="both",
        ),
        Node(
            package="legs_control",
            executable="pendulum_node",
            emulate_tty=True,
            output="both",
            parameters=[
                {
                    "use_sim_time": True,
                    "joint": "arm_joint",
                    "state_topic": "/joint_states",
                    "effort_topic": "/effort_controller/commands",
                    # value_type=float is NOT optional: a launch argument arrives as a
                    # string, so kp:=400.0 infers double but kp:=400 infers INTEGER, and
                    # the node -- which declared a double -- aborts before it publishes.
                    "kp": ParameterValue(LaunchConfiguration("kp"), value_type=float),
                    "kd": ParameterValue(LaunchConfiguration("kd"), value_type=float),
                    "mgr": ParameterValue(LaunchConfiguration("mgr"), value_type=float),
                    "slew": ParameterValue(LaunchConfiguration("slew"), value_type=float),
                    "effort_limit": ParameterValue(
                        LaunchConfiguration("effort_limit"), value_type=float),
                    "q_des": ParameterValue(LaunchConfiguration("q_des"), value_type=float),
                    # Matches controller_manager's update_rate, so the reference is not a
                    # staircase relative to the loop reading it. 200 Hz is the REAL rig's
                    # rate; the control period is part of the delay budget that bounds kd,
                    # so running the sim faster would quietly make it optimistic.
                    "rate": 200.0,
                    # Sim realism. These are OFF in the node by default (hardware already
                    # has them) and turned ON here, which is what makes this sim worth
                    # tuning against. Zero any of them to see what it was costing you.
                    "log_path": LaunchConfiguration("log_path"),
                    "sim_delay_ms": ParameterValue(
                        LaunchConfiguration("sim_delay_ms"), value_type=float),
                    "enc_lsb": ParameterValue(
                        LaunchConfiguration("enc_lsb"), value_type=float),
                    "vel_noise": ParameterValue(
                        LaunchConfiguration("vel_noise"), value_type=float),
                    # Safety layer. The position band is the one that matters: in pure
                    # effort mode the hardware enforces NO position limit at all (the
                    # driver gates its check on claimed.position), so these are the only
                    # limits that bind during a torque run.
                    "q_min": ParameterValue(LaunchConfiguration("q_min"), value_type=float),
                    "q_max": ParameterValue(LaunchConfiguration("q_max"), value_type=float),
                    "q_soft_margin": ParameterValue(
                        LaunchConfiguration("q_soft_margin"), value_type=float),
                    "vel_limit": ParameterValue(
                        LaunchConfiguration("vel_limit"), value_type=float),
                    "tau_rate_limit": ParameterValue(
                        LaunchConfiguration("tau_rate_limit"), value_type=float),
                    "feedback_timeout_ms": ParameterValue(
                        LaunchConfiguration("feedback_timeout_ms"), value_type=float),
                    "inertia": ParameterValue(
                        LaunchConfiguration("inertia"), value_type=float),
                    # Experiment modes.
                    "mode": LaunchConfiguration("mode"),
                    "traj_amplitude": ParameterValue(
                        LaunchConfiguration("traj_amplitude"), value_type=float),
                    "traj_frequency": ParameterValue(
                        LaunchConfiguration("traj_frequency"), value_type=float),
                    "traj_center": ParameterValue(
                        LaunchConfiguration("traj_center"), value_type=float),
                    "traj_duration": ParameterValue(
                        LaunchConfiguration("traj_duration"), value_type=float),
                    "traj_ramp": ParameterValue(
                        LaunchConfiguration("traj_ramp"), value_type=float),
                    "chirp_f0": ParameterValue(
                        LaunchConfiguration("chirp_f0"), value_type=float),
                    "chirp_f1": ParameterValue(
                        LaunchConfiguration("chirp_f1"), value_type=float),
                    "torque_rate": ParameterValue(
                        LaunchConfiguration("torque_rate"), value_type=float),
                    "torque_hold": ParameterValue(
                        LaunchConfiguration("torque_hold"), value_type=float),
                }
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless", default_value="false",
                description="Run MuJoCo without the Simulate window",
            ),
            DeclareLaunchArgument(
                "sim_speed", default_value="auto",
                description="MuJoCo sim_speed_factor. auto = 1.0 headless (no play "
                            "button exists), -1.0 with the viewer (UI controls pacing)",
            ),
            DeclareLaunchArgument(
                "kp", default_value="30.0",
                description="Position gain, Nm/rad. 100 is VERIFIED stable in this sim "
                            "with the delay in (0.05 deg error, no saturation); 200 "
                            "OSCILLATES. The leg wanted 30, its inertia being 5x smaller",
            ),
            DeclareLaunchArgument(
                "kd", default_value="3.0",
                description="Damping gain, Nm/(rad/s). On HARDWARE this is bounded by "
                            "delay: kd_crit = pi*I/(2T) is about 8.8 here",
            ),
            DeclareLaunchArgument(
                "mgr", default_value="3.4126",
                description="m*g*r for the gravity feedforward, Nm. MEASURED 2026-12-14: "
                            "0.339 kg arm + 0.626 kg payload at 437.3 mm, CoM 0.36049 m. "
                            "Drop to 2.070 for one weight, 0.727 for the bare arm",
            ),
            DeclareLaunchArgument(
                "slew", default_value="1.0",
                description="Reference ramp rate, rad/s; <=0 steps straight to the target",
            ),
            DeclareLaunchArgument(
                "mode", default_value="hold",
                description="hold | sine | chirp | torque | idle. sine is the "
                            "identification excitation; chirp is for finding resonance "
                            "ONLY, never for identification; torque is open loop "
                            "(breakaway friction, plant response); idle commands exactly "
                            "zero torque for free-swing logging",
            ),
            DeclareLaunchArgument(
                "traj_amplitude", default_value="0.20",
                description="Sine amplitude, rad. Peak inertial torque is I*A*w^2, so "
                            "this has to come DOWN as frequency goes up -- the envelope "
                            "that fits a 6 Nm clamp is roughly A*w^2 <= 15 rad/s^2",
            ),
            DeclareLaunchArgument(
                "traj_frequency", default_value="0.50",
                description="Sine frequency, Hz. HIGH frequency is where inertia is "
                            "identifiable: a 0.1 Nm error in mgr corrupts I by 42%% at "
                            "0.2 Hz but only 0.4%% at 2 Hz",
            ),
            DeclareLaunchArgument(
                "traj_center", default_value="0.0",
                description="Sine center angle, rad",
            ),
            DeclareLaunchArgument(
                "traj_duration", default_value="30.0",
                description="Run length including both ramps, s; <=0 runs forever",
            ),
            DeclareLaunchArgument(
                "traj_ramp", default_value="3.0",
                description="Quintic ramp in/out of the amplitude envelope, s",
            ),
            DeclareLaunchArgument(
                "chirp_f0", default_value="0.2",
                description="Chirp start frequency, Hz (resonance finding only)",
            ),
            DeclareLaunchArgument(
                "chirp_f1", default_value="3.0",
                description="Chirp end frequency, Hz (resonance finding only)",
            ),
            DeclareLaunchArgument(
                "torque_rate", default_value="0.2",
                description="Open-loop torque ramp rate, Nm/s. SLOW is the point: "
                            "breakaway is a millisecond event and the loop is 5 ms, so "
                            "the ramp has to be slow enough that the torque barely "
                            "changes across the transition",
            ),
            DeclareLaunchArgument(
                "torque_hold", default_value="2.0",
                description="Open-loop torque ceiling, Nm. Sign sets the direction",
            ),
            DeclareLaunchArgument(
                "inertia", default_value="0.141591",
                description="Total output inertia, kg m^2, used ONLY to size the "
                            "stopping-distance barrier. Underestimating is the unsafe "
                            "direction; the measured geometry value excludes the rotor "
                            "and is therefore already conservative",
            ),
            DeclareLaunchArgument(
                "q_min", default_value="-2.0",
                description="Hard position band, rad. THE ONLY POSITION LIMIT THAT BINDS "
                            "in effort mode -- the URDF's command_position bound is inert "
                            "because the driver gates it on claimed.position",
            ),
            DeclareLaunchArgument(
                "q_max", default_value="2.0",
                description="Hard position band, rad. Leaving it latches a fault",
            ),
            DeclareLaunchArgument(
                "q_soft_margin", default_value="0.15",
                description="How far inside the hard band the barrier starts pushing back",
            ),
            DeclareLaunchArgument(
                "vel_limit", default_value="8.0",
                description="Braking starts above this, rad/s. 8.0 is set by the RIG, not "
                            "the motor: a free swing from 120 deg peaks at 8.5 rad/s",
            ),
            DeclareLaunchArgument(
                "tau_rate_limit", default_value="500.0",
                description="Nm/s on the published torque. High on purpose -- it catches a "
                            "genuine discontinuity without reshaping normal operation. "
                            "Lowering it to smooth a control problem would hide that "
                            "problem in the identification data itself",
            ),
            DeclareLaunchArgument(
                "feedback_timeout_ms", default_value="100.0",
                description="No JointState for this long latches a fault",
            ),
            DeclareLaunchArgument(
                "effort_limit", default_value="6.0",
                description="Torque clamp, Nm. Peak gravity alone is 3.18 Nm, so this "
                            "leaves 2.8 Nm for the PD term",
            ),
            DeclareLaunchArgument(
                "log_path", default_value="logs/pendulum_log.csv",
                description='CSV output path, written to the working directory; "" '
                            "disables. Plot it with scripts/plot_pendulum.py",
            ),
            DeclareLaunchArgument(
                "sim_delay_ms", default_value="20.0",
                description="Transport delay injected into the control loop, ms. 20 plus "
                            "the 5 ms control period = the rig's measured 25.3 ms. THE "
                            "most important realism knob: it sets kd_crit = pi*I/(2T). "
                            "Set 0.0 to see how much the delay is costing you",
            ),
            DeclareLaunchArgument(
                "enc_lsb", default_value="0.000384",
                description="Encoder resolution in rad, quantizing the position the loop "
                            "sees. 0.000384 is the RS03's. 0.0 disables",
            ),
            DeclareLaunchArgument(
                "vel_noise", default_value="0.077",
                description="Stddev of the velocity the motor reports, rad/s. Measured "
                            "0.077; this is the motor's own estimate noise, not wire "
                            "quantization. 0.0 disables",
            ),
            DeclareLaunchArgument(
                "q_des", default_value="0.0",
                description="Initial target angle in radians from plumb; change it live "
                            "on /pendulum/q_des",
            ),
            # ----------------------------------------------------------------
            # DDS DOMAIN ISOLATION. This rig publishes /robot_description and
            # /effort_controller/commands -- the same topic NAMES the walking sim uses.
            # Leaving both on domain 0 is not a theoretical clash, it cost a debugging
            # session on 2026-12-15 twice over:
            #
            #   1. robot_state_publisher latches /robot_description (transient local),
            #      so a leftover pendulum RSP serves pendulum_sim.urdf to the NEXT
            #      controller_manager that starts. bringup.launch.py took it, printed
            #      "ResourceManager has already loaded an urdf file", refused the real
            #      robot, and came up as a one-joint pendulum.
            #   2. pendulum_node publishes a 1-element array to
            #      /effort_controller/commands. The walking sim's effort_controller has
            #      6 interfaces, so forward_command_controller returned ERROR on every
            #      tick -- and its explanation is ERROR_THROTTLEd to 1 Hz, so a short
            #      log shows only controller_manager complaining with no reason given.
            #
            # Discovery is partitioned by domain, so domain 7 simply cannot see domain 0.
            # That is a stronger guarantee than remembering to kill stale launches.
            #
            # THE COST: ros2 CLI commands default to domain 0 and will NOT see this rig.
            # Every topic pub / topic echo / ros2 control call needs the same domain in
            # its own terminal. Pass domain_id:=0 to opt back into the shared domain.
            DeclareLaunchArgument(
                "domain_id", default_value="7",
                description="ROS_DOMAIN_ID for every node this launch starts. Keeps the "
                            "rig off the walking sim's domain 0, where the topic names "
                            "collide. Your own ros2 CLI terminals need it too: "
                            "export ROS_DOMAIN_ID=7. Pass 0 to share domain 0 again",
            ),
            SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("domain_id")),
            LogInfo(msg=["pendulum rig is on ROS_DOMAIN_ID=",
                         LaunchConfiguration("domain_id"),
                         " -- run 'export ROS_DOMAIN_ID=",
                         LaunchConfiguration("domain_id"),
                         "' in any terminal you use ros2 topic/control from, "
                         "or it will see nothing"]),
            OpaqueFunction(function=launch_setup),
        ]
    )
