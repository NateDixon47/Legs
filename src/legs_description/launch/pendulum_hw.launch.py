#!/usr/bin/env python3
"""Bring up the physical single-motor pendulum rig for effort-mode testing.

Real motor on a real serial port. No MuJoCo, no sim time. This is the hardware twin of
pendulum_sim.launch.py and runs the SAME pendulum_node binary, which is the whole point:
the node's sim-realism parameters (sim_delay_ms, enc_lsb, vel_noise) default to zero and
are deliberately NOT set here, because on hardware those effects are already real and
injecting them again would double-count them.

LAUNCHING THIS DOES NOT ENERGIZE THE MOTOR. The hardware component starts UNCONFIGURED
(bench_1motor_rs2_controllers.yaml) and the controllers are loaded inactive. Energizing is
three deliberate manual steps, below.

  # The rig runs on ROS_DOMAIN_ID=7 so its topic NAMES cannot collide with the walking
  # sim's (see the DDS DOMAIN ISOLATION note at the bottom of this file). The ros2 CLI
  # defaults to domain 0, so WITHOUT this export every command below reports that the
  # controller manager is not available and the rig looks dead when it is running fine.
  export ROS_DOMAIN_ID=7
  export CM="-c /bench/controller_manager"

  # 1. Opens the CAN transport and waits for the bridge on both topics. Motor stays
  #    de-energized and the shaft stays FREE.
  ros2 control set_hardware_component_state $CM robstride_system inactive

  # 2. THE MOTOR ENERGIZES HERE.
  ros2 control set_hardware_component_state $CM robstride_system active

  # 3. pendulum_node has been publishing zero-ish torque since launch, which is required,
  #    not incidental: the effort command seeds to ZERO on claim (driver.cpp:450), unlike
  #    position which seeds from feedback. Stream BEFORE switching, never after.
  ros2 control switch_controllers $CM --activate joint_state_broadcaster effort_controller

SHUTDOWN, IN THIS ORDER. Controllers first: deactivating a hardware component does not
deactivate the controllers claiming it, and an active ForwardCommandController keeps
writing its last buffered command every cycle.

  ros2 control switch_controllers $CM --deactivate effort_controller joint_state_broadcaster
  ros2 control set_hardware_component_state $CM robstride_system inactive
  # then Ctrl-C this launch

Ctrl-C on the launch also calls pendulum_node's safe_stop(), which commands zero torque
five times before the context closes. That is a backstop, not the procedure. Keep the
bench power switch in reach.

THE POSITION BAND IS ENFORCED ONLY BY THIS NODE. In pure effort mode the driver forces the
transmitted position to 0.0 with kp = 0 and skips its range check entirely
(driver.cpp:266, :286), so bench_1motor_rs2.urdf's command_position_min/max is INERT. The
q_min/q_max arguments here are the only thing keeping the arm inside its band. They default
to -2.20 / +0.45 rad, asymmetric because the rig is: hand-measured hard stops are +0.733 rad
(+42 deg) into the table and -4.189 rad (-240 deg) the free way. Pass q_max:=0.70 for
free-swing drops, which coast to +0.62 and would otherwise trip on every release.

RUNNING THE EXPERIMENTS

  mode:=idle      FREE SWING. Commands exactly zero torque, with kp and kd both zero on
                  the wire (the driver only sends gains when position or velocity is
                  claimed), so the shaft is as free as an energized motor gets. This is
                  the ONLY calibration-free measurement on the rig: the period gives
                  I_total, the resting angle gives Coulomb friction as mgr*sin(theta_rest),
                  and the decay rate cross-checks it. Predicted period 1.2798 s at SMALL
                  amplitude -- it grows +7.3% by 60 deg, and since I goes as T^2 that is a
                  15% error, three times the armature being hunted. Fit period per cycle
                  against amplitude; do not time one big swing.

  mode:=torque    OPEN LOOP, no feedforward and no PD. A slow ramp (torque_rate 0.2 Nm/s)
                  measures BREAKAWAY friction: the node prints the torque at first motion.
                  A constant torque_hold measures the plant's torque-to-acceleration
                  response with no controller in the path. That test is what found a
                  1.3 Nm modelling error in the sim, so run it early.

  mode:=hold      Track a target published on /pendulum/q_des.
  mode:=sine      The identification excitation. Inertia is identifiable at HIGH frequency
                  and friction at LOW amplitude; they are not the same run.
  mode:=chirp     Resonance finding only. Never identify from a sweep.

FIRST POWERED RUN SHOULD BE mode:=idle, then mode:=torque with a small torque_hold. Do not
start with a position hold: kp against an unmeasured resting offset is a step input.

Before launching: nothing else may hold the serial port. The bridge opens it exclusively,
so the RobStride GUI and any stray can_bridge_node must be closed, brltty must not have
grabbed the CH340, and your user must be in the dialout group.
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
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

    # The 1-motor diagnostic rig. Its joint is called left_hip_pitch, which is a LABEL for
    # whichever motor is plugged in rather than a claim about the robot; the pendulum arm
    # is bolted to it. Set can_id in the URDF to the id actually on the bus.
    urdf = PathJoinSubstitution([pkg, "urdf", "bench_1motor_rs2.urdf"])
    controllers = PathJoinSubstitution(
        [pkg, "config", "bench_1motor_rs2_controllers.yaml"]
    )

    robot_description = {
        "robot_description": ParameterValue(
            Command(
                [PathJoinSubstitution([FindExecutable(name="xacro")]), " ", urdf]
            ).perform(context),
            value_type=str,
        )
    }

    def f(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    return [
        # FIRST, and NOT namespaced. The driver creates its own un-namespaced node for the
        # CAN topics, so both ends use absolute names; a namespaced bridge connects to
        # nothing and neither side says why. Its own startup is not instant either:
        # SerialTransport::connect() sends the adapter's AT mode command then sleeps 500 ms.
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
        # The plain controller_manager, not mujoco_ros2_control's. Namespaced because the
        # sim's manager is ALSO called /controller_manager, and without this every
        # `ros2 control` call lands on whichever answers first.
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace="bench",
            emulate_tty=True,
            output="both",
            parameters=[ParameterFile(controllers)],
            remappings=(
                [("~/robot_description", "robot_description")]
                if os.environ.get("ROS_DISTRO") == "humble"
                else []
            ),
        ),
        # Loaded, configured, INACTIVE. A controller cannot claim interfaces from a
        # component that is still unconfigured, and the component is held unconfigured so
        # that launching does not energize the motor.
        Node(
            package="controller_manager",
            executable="spawner",
            namespace="bench",
            arguments=[
                "joint_state_broadcaster",
                "effort_controller",
                "--inactive",
                "--controller-manager",
                "/bench/controller_manager",
                "--param-file",
                controllers,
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
                    # FALSE. There is no /clock here and nothing publishes one; left true
                    # the node's timers never fire and it sits silent forever.
                    "use_sim_time": False,
                    # Not arm_joint. That is the MuJoCo model's name; the hardware URDF
                    # calls it left_hip_pitch, and a mismatch means the node waits on the
                    # state topic forever while printing "waiting for '<joint>'".
                    "joint": "left_hip_pitch",
                    # use_local_topics: true in the broadcaster config, so the state lands
                    # here and NOT on /joint_states. That separation is deliberate: it
                    # keeps the bench rig's joints from interleaving with the sim's.
                    "state_topic": "/bench/joint_state_broadcaster/joint_states",
                    "effort_topic": "/bench/effort_controller/commands",
                    # Matches update_rate in the controller config. The control period is
                    # part of the delay budget that bounds kd, so these must agree.
                    "rate": 200.0,
                    #
                    # sim_delay_ms, enc_lsb and vel_noise are DELIBERATELY ABSENT. They
                    # default to 0.0 in the node and must stay there on hardware, where
                    # all three effects are already present in the real signal path.
                    #
                    "mode": LaunchConfiguration("mode"),
                    "kp": f("kp"),
                    "kd": f("kd"),
                    "mgr": f("mgr"),
                    "effort_limit": f("effort_limit"),
                    "q_des": f("q_des"),
                    "slew": f("slew"),
                    "inertia": f("inertia"),
                    "q_min": f("q_min"),
                    "q_max": f("q_max"),
                    "log_path": LaunchConfiguration("log_path"),
                    "traj_amplitude": f("traj_amplitude"),
                    "traj_frequency": f("traj_frequency"),
                    "traj_center": f("traj_center"),
                    "traj_duration": f("traj_duration"),
                    "traj_ramp": f("traj_ramp"),
                    "torque_rate": f("torque_rate"),
                    "torque_hold": f("torque_hold"),
                }
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode", default_value="idle",
                description="idle | torque | hold | sine | chirp. DEFAULTS TO idle, which "
                            "commands exactly zero torque -- the safe thing to have "
                            "happen if you activate the controller without thinking",
            ),
            DeclareLaunchArgument(
                "port",
                # NOT /dev/ttyUSB0: the kernel hands those out in attach order, so a
                # replug or USB hiccup silently points the bridge at a device that is not
                # there. That failed quietly on 2026-12-06 with "tx 0 rejected 0" and no
                # log line anywhere saying the port was wrong.
                default_value="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
                description="Serial device of the RobStride USB-CAN adapter",
            ),
            DeclareLaunchArgument(
                "bridge", default_value="true", choices=["true", "false"],
                description="Start robstride_can_bridge; false to run it by hand",
            ),
            # ---- controller ------------------------------------------------------
            DeclareLaunchArgument(
                "kp", default_value="30.0",
                description="kp 100 clamped 81% of a 0.6 Hz sine in sim because its "
                            "resonance sqrt(kp/I) = 4.2 Hz lands where 25 ms of delay "
                            "has spent the phase margin. 30 measured clean",
            ),
            DeclareLaunchArgument(
                "kd", default_value="3.0",
                description="Bounded by DELAY, not noise: kd_crit = pi*I/(2T) is about "
                            "8.8 at T = 25.3 ms. Friction buys ~2.5x more margin but it "
                            "DRIFTS as the motor warms, so do not lean on it",
            ),
            DeclareLaunchArgument(
                "mgr", default_value="3.4126",
                description="MEASURED 2026-12-14: 0.965 kg at a 0.36049 m CoM radius. "
                            "2.070 for one weight, 0.727 for the bare arm",
            ),
            DeclareLaunchArgument(
                "effort_limit", default_value="4.0",
                description="Node clamp, Nm. Starts BELOW the sim's 6.0 for the first "
                            "powered runs. Must stay strictly under the URDF's +/-7.0: "
                            "the driver REJECTS an out-of-range effort rather than "
                            "clamping, and a rejection kills the stream and drops the arm",
            ),
            DeclareLaunchArgument(
                "q_des", default_value="0.0",
                description="Hold-mode target, rad. Check the resting angle first",
            ),
            DeclareLaunchArgument(
                "slew", default_value="1.0",
                description="Hold-mode reference ramp, rad/s; <=0 steps",
            ),
            # ---- safety ----------------------------------------------------------
            DeclareLaunchArgument(
                "q_min", default_value="-2.20",
                description="THE ONLY POSITION LIMIT THAT BINDS in effort mode. The "
                            "URDF's command_position bound is inert because the driver "
                            "gates its check on claimed.position. -2.20 rad (-126 deg) "
                            "is set by the experiment, not the mechanism: it allows the "
                            "-60/-90/-120 deg hold triplet. The free-side hard stop is "
                            "much further out at -4.189 rad, but the node refuses any "
                            "band past -pi, where the arm goes over centre and gravity "
                            "stops helping the barrier stop it",
            ),
            DeclareLaunchArgument(
                "q_max", default_value="0.45",
                description="As q_min, and ASYMMETRIC because the rig is: the table-side "
                            "hard stop is +0.733 rad (+42 deg), measured by hand. 0.45 "
                            "trips at 0.50 and leaves 0.233 rad to the stop, which is "
                            "exactly one stopping distance at the 3.115 rad/s the free "
                            "swing reached. FOR FREE-SWING DROPS pass q_max:=0.70: a drop "
                            "from -60 deg coasts to +0.62 and would otherwise trip every "
                            "time, and at zero commanded torque the guard is inert anyway",
            ),
            DeclareLaunchArgument(
                "inertia", default_value="0.24",
                description="Total output inertia, kg m^2, used ONLY to size the "
                            "stopping-distance barrier. Underestimating is the unsafe "
                            "direction. 0.24 is MEASURED from four free-swing drops on "
                            "2026-12-15 (damping-corrected T0 1.59-1.66 s), not the "
                            "0.141591 geometry figure, which excludes the rotor and "
                            "claims 28.2 rad/s^2 of braking where this claims 16.7. No "
                            "CoM position makes the geometry fit the period, so the "
                            "excess is real. Provisional until the payload sweep",
            ),
            # ---- experiment ------------------------------------------------------
            DeclareLaunchArgument(
                "log_path", default_value="logs/pendulum_hw.csv",
                description="CSV for the offline pipeline; empty disables logging",
            ),
            DeclareLaunchArgument("traj_amplitude", default_value="0.20",
                                  description="Sine amplitude, rad"),
            DeclareLaunchArgument("traj_frequency", default_value="0.50",
                                  description="Sine frequency, Hz"),
            DeclareLaunchArgument("traj_center", default_value="0.0",
                                  description="Sine center angle, rad"),
            DeclareLaunchArgument("traj_duration", default_value="30.0",
                                  description="Run length including both ramps, s"),
            DeclareLaunchArgument("traj_ramp", default_value="3.0",
                                  description="Quintic ramp in/out, s"),
            DeclareLaunchArgument(
                "torque_rate", default_value="0.2",
                description="Open-loop ramp rate, Nm/s. SLOW is the point: breakaway is "
                            "a millisecond event and the loop is 5 ms, so the torque must "
                            "barely change across the transition",
            ),
            DeclareLaunchArgument(
                "torque_hold", default_value="1.0",
                description="Open-loop torque ceiling, Nm. Sign sets direction",
            ),
            # ----------------------------------------------------------------
            # DDS DOMAIN ISOLATION. This rig publishes /robot_description and streams to
            # an effort_controller -- the same topic NAMES the walking sim uses. Leaving
            # both on domain 0 is not a theoretical clash, it cost a debugging session on
            # 2026-12-15 twice over:
            #
            #   1. robot_state_publisher latches /robot_description (transient local), so
            #      a leftover pendulum RSP serves the pendulum URDF to the NEXT
            #      controller_manager that starts. bringup.launch.py took it, printed
            #      "ResourceManager has already loaded an urdf file", refused the real
            #      robot, and came up as a one-joint pendulum.
            #   2. pendulum_node publishes a 1-element array. The walking sim's
            #      effort_controller has 6 interfaces, so forward_command_controller
            #      returned ERROR on every tick -- and its explanation is ERROR_THROTTLEd
            #      to 1 Hz, so a short log shows only controller_manager complaining with
            #      no reason given.
            #
            # On HARDWARE there is a third reason, and it is the serious one: a stray
            # command from the wrong graph reaching this motor is a torque nobody
            # intended. Domain isolation is the cheapest way to make that impossible.
            #
            # THE COST, and it bites immediately here: the ros2 CLI defaults to domain 0,
            # so the three-step energize sequence in the docstring will report "controller
            # manager not available" until you export the same domain in that terminal.
            # That failure looks exactly like a dead launch. Pass domain_id:=0 to opt back
            # into the shared domain.
            DeclareLaunchArgument(
                "domain_id", default_value="7",
                description="ROS_DOMAIN_ID for every node this launch starts. Keeps the "
                            "rig off the walking sim's domain 0, where the topic names "
                            "collide. Your own ros2 CLI terminals need it too: "
                            "export ROS_DOMAIN_ID=7. Pass 0 to share domain 0 again",
            ),
            SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("domain_id")),
            LogInfo(msg=["pendulum HARDWARE rig is on ROS_DOMAIN_ID=",
                         LaunchConfiguration("domain_id"),
                         ". Before the energize sequence, run 'export ROS_DOMAIN_ID=",
                         LaunchConfiguration("domain_id"),
                         "' in that terminal or 'ros2 control' will say the controller "
                         "manager is not available"]),
            OpaqueFunction(function=launch_setup),
        ]
    )
