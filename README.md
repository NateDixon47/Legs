# Legs — Custom Bipedal Robot

Legs is a 6-DoF bipedal robot designed and built from scratch — mechanics, actuator integration and control software — taking the LimX Dynamics TRON 1 as conceptual inspiration. The project explores model-based locomotion through capture-point footstep planning, task-space trajectory generation, and optimization-based whole-body control, with the goal of transferring dynamic walking from simulation to physical hardware. The robot was first taught to walk with reinforcement learning; this model-based stack is the alternative to that approach, and the two are compared [below](#earlier-approach-learned-locomotion).

The whole-body controller walks at speeds up to 1.6 m/s in simulation. The clip below steps through 0.5, 1.0 and 1.5 m/s. The target speed is a single number published on `/desired_vel`. The capture-point planner turns it into new foothold placements on the fly, and nothing else is rescheduled. The nominal 0.2 s swing duration and the QP task weights stay fixed, so the robot absorbs the speed change by lengthening its stride rather than by stepping faster.

<p align="center">
  <img src="docs/media/walking.gif" width="75%" alt="Dynamic walking in MuJoCo">
  <br><em>Walking at 0.5, 1.0 and 1.5 m/s under the whole-body QP</em>
</p>

Torso height is a task inside the same QP rather than a separate controller, so it can be retargeted while the robot is moving. The clip below tracks a new height command, without breaking stride. The QP drives the vertical base acceleration toward the setpoint with near-critical damping and resolves it against the contact and torque constraints in the same solve, so the legs compress and extend underneath a gait that never pauses.

<p align="center">
  <img src="docs/media/height_change.gif" width="75%" alt="Base-height tracking in MuJoCo">
  <br><em>Tracking a new torso-height command without breaking stride</em>
</p>

The same controller rejects disturbances without a separate recovery mode. Pushes are applied in simulation as a timed force on the floating base, and the robot absorbs them mid-stride: it consistently survives 80 N from the front and 50 N from the side held for 100 ms. Nothing is scheduled in response — the capture point moves, the footstep planner picks a different foothold, and the QP tracks the new swing trajectory.

<p align="center">
  <img src="docs/media/push.gif" width="75%" alt="Recovering from pushes while walking in MuJoCo">
  <br><em>Rejecting lateral and frontal pushes without breaking stride</em>
</p>


## Overview

- Custom mechanical design with three actuated joints per leg and point feet.
- Capture-point footstep planning and task-space swing-foot trajectories.
- QP-based whole-body control implemented in C++ using Eigen and OSQP.
- One ROS 2 control stack driving both MuJoCo simulation and the physical actuators.

### Key results

| Metric | Result |
|---|---:|
| Simulated walking speed | Up to 1.6 m/s |
| Whole-body QP solve time | ~73 µs |
| Physical single-leg foot tracking error (position mode) | 1.4 mm RMS |
| Single-leg control loop rate | 200 Hz |

## Robot Design

Every structural part of this robot is an original design, not an off-the-shelf platform or a
vendor reference model. The torso, hips, femurs, tibias and feet were modelled from scratch
around the RobStride actuators, and the link geometry and mass distribution were revised
against bench measurements rather than trusted from CAD — a correction that mattered, since
the identified actuator inertia came out roughly 1.5x the CAD estimate. The mesh set in
[`legs_description/meshes`](src/legs_description/meshes/final_stl) still carries that
iteration history, from `tibia_longer` through `foot_v4` to `body_v3`.

The TRON 1 informed the concept — a compact 6-DoF biped walking on point feet — but none of
the geometry. Six quasi-direct-drive actuators give each leg a hip yaw, hip pitch and knee
joint, and the mechanical and software design targets torque-controlled locomotion throughout.

| Component | Specification |
|---|---|
| Actuated degrees of freedom | 6 (3 per leg: hip yaw, hip pitch, knee) |
| Actuators | RobStride RS03, CAN bus |
| Foot configuration | Point feet, no ankle actuation |
| Software | ROS 2 Humble, `ros2_control`, Eigen, OSQP |
| Simulation | MuJoCo |

### Mechanical Design

Legs is a custom 6-DoF bipedal robot inspired by the TRON 1 platform. Each leg features three actuated joints (hip yaw, hip pitch, and knee pitch), driven by RobStride 03 quasi-direct-drive actuators.

The mechanical architecture incorporates a belt-driven knee transmission, allowing the knee actuator to be mounted proximally to reduce distal leg inertia. The structural components were designed in SolidWorks and fabricated primarily through 3D printing, enabling rapid prototyping and iterative design improvements.

The robot features a modular mechanical architecture, point-contact feet, and a central enclosure housing the onboard computing, power distribution, and control electronics. The design prioritizes low limb inertia, ease of assembly, and accessibility for hardware testing and maintenance.

<p align="center">
  <img src="docs/media/legs_cad_exploded.png" width="62%" alt="Exploded CAD view of the right leg">
  <br><em>Exploded view of the right leg: hip-pitch actuator, femur shells, knee pivot and point foot</em>
</p>

## System Architecture

![Model-based control architecture](docs/media/architecture.svg)

Four ROS 2 nodes run in sequence, each answering one question, with measured state fed back to all three planning and control stages. Underneath them, `ros2_control` presents the same interface whether the robot is simulated or physical, so the entire stack above swaps between MuJoCo and hardware without modification.

| Node | Question it answers |
|---|---|
| State estimation | Where am I? Base attitude from a complementary filter |
| Footstep planner | Where should I step? Capture-point foothold selection |
| Trajectory generator | How does the foot get there? Swing trajectories, stance transitions, contact detection |
| Whole-body controller | What torques achieve that? Joint torques from a QP |

## Model-Based Locomotion

### Footstep Planning and Trajectory Generation

The footstep planner uses the Linear Inverted Pendulum Model (LIPM) and capture-point dynamics to choose footholds that keep the robot balanced while moving. The trajectory generator turns each foothold into a task-space swing-foot trajectory for the controller to track.

Implementation: [Footstep planner](src/footstep_planner/src/cp.cpp) · [Trajectory generator](src/legs_control/src/traj_node.cpp)

### Whole-Body Control

The whole-body controller formulates locomotion as a quadratic program over generalized accelerations and stance-foot contact forces. Weighted task objectives coordinate swing-foot tracking, base posture, and height control, subject to the floating-base dynamics, a no-slip condition at the stance foot, and actuator torque limits. Joint torques are recovered from the actuated equations of motion after OSQP solves the QP.

Implementation: [Whole-body controller](src/legs_control/src/wbc.cpp) · [Controller header](src/legs_control/include/legs_control/wbc.hpp)

## Earlier Approach: Learned Locomotion

<p align="center">
  <img src="docs/media/rl_walking.gif" width="75%" alt="PPO locomotion policy in Isaac Lab">
  <br><em>An earlier PPO policy for the same robot, trained in NVIDIA Isaac Lab</em>
</p>

Before any of the above existed, this robot learned to walk by reinforcement learning. A PPO
policy was trained in NVIDIA Isaac Lab against a velocity command, using an asymmetric
actor-critic — the critic sees privileged state the policy does not — and a contact-schedule
gait reward. It walks, and it took far less engineering to reach a gait than the whole-body QP
did. That work lives in a separate Isaac Lab project.

The model-based controller here is the alternative to that approach rather than its successor.
A learned policy is opaque: when it limps or drifts there is no term to inspect, only a reward
to re-weight and another several hours of training. The QP is assembled from quantities that
can be measured and checked individually — the mass matrix, the contact Jacobian, the capture
point, each task weight — which is what makes it tractable to debug on real hardware, where a
retraining loop is not an option. The learned policy reached a working gait sooner; the
model-based stack is the one that can be reasoned about when it fails.

## Hardware Integration and Experimental Validation

### Single-Leg Trajectory Tracking

A physical leg was tested in joint position-control mode to validate task-space trajectory tracking and the actuator communication stack, following a ±40 mm vertical sinusoid at 0.25 Hz on a 200 Hz control loop.

| Metric | Measured result |
|---|---:|
| RMS dynamic tracking error | 1.404 mm |
| Maximum dynamic tracking error | 2.444 mm |
| Static RMS error | 0.950 mm |
| Measured tracking lag | 35 ms |

Most of the dynamic error is accounted for by that 35 ms of lag, which sets the baseline for ongoing torque-control work.

### Actuator System Identification

A single-actuator pendulum rig was used to estimate friction and inertia for the torque feedforward model. The identified effective inertia came out roughly 1.5× the CAD estimate — a reminder that a model good enough for simulation is not automatically good enough for torque control.

### CAN Communication

A custom serial-to-CAN bridge connects the RobStride USB adapter to ROS 2 CAN messages. Testing revealed dropped replies when frames were sent too close together; pacing them about 1.5 ms apart restored near-complete delivery.

## Development Status

| Capability | Status |
|---|---|
| Model-based dynamic walking in MuJoCo | Demonstrated |
| Physical actuator communication and position control | Demonstrated |
| Physical single-leg task-space tracking | Demonstrated |
| Actuator system identification | Demonstrated |
| Joint torque-control validation | In progress |
| Full-body physical balancing and walking | Planned |

## Repository Structure

| Package | Description |
|---|---|
| `legs_control` | Whole-body control, inverse dynamics, trajectories, and test nodes |
| `legs_description` | URDF and MJCF models, launch files, controller configuration |
| `legs_dynamics` | Rigid-body dynamics, Jacobians, and center-of-mass calculations |
| `footstep_planner` | Capture-point foothold selection |
| `state_estimation` | Base attitude estimation |
| `utilities` | Kinematics, transforms, and shared robot state |
| `robstride_can_bridge` | Serial-to-CAN message transport |

## Getting Started

<details>
<summary>Build and run the simulation</summary>

Requires ROS 2 Humble, MuJoCo, Eigen, and OSQP.

```bash
git clone git@github.com:NateDixon47/Legs.git legs_ws
cd legs_ws

git clone https://github.com/ros-controls/mujoco_ros2_control.git src/mujoco_ros2_control
git clone https://github.com/s2015-turtle/robstride_ros2.git src/robstride_ros2

rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
ros2 launch legs_description bringup.launch.py
```

Optional launch arguments: `headless`, `rviz`, and `record` (all default to `false`). Each node writes a CSV log, and the `plot_*.py` scripts plot them.

</details>

## Dependencies and License

Simulation and actuator integration use the third-party [mujoco_ros2_control](https://github.com/ros-controls/mujoco_ros2_control) and [robstride_ros2](https://github.com/s2015-turtle/robstride_ros2) packages.

MIT — see [LICENSE](LICENSE).
