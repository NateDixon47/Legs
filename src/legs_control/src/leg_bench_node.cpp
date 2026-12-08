#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "utilities/leg.hpp"

using namespace std::chrono_literals;

// Leg test-stand bench: drive ONE leg's foot along a task-space path in POSITION
// mode, through the analytic IK in utilities/leg.cpp.
//
// This is the position-mode counterpart to wbc_node: no dynamics, no QP, no torques.
// The leg is treated as a 3-joint arm, which is what it is once the base is clamped.
// The point is to test the LEG, using a loop whose behaviour is already characterised
// (the bench runs at kp 400 / kd 2 measured 25 ms lag, gain 1.001, 0.0076 rad RMS at
// 0.25 Hz), so that anything unexpected is the new mechanics and not the controller.
//
//   sim       bench_leg_sim.launch.py -> /position_controller/commands
//   hardware  the same node, joints:=<the 3 real ones>, command_topic:=/bench/...
//
// ---------------------------------------------------------------------------
// THREE THINGS THAT WILL BITE, all verified against the code they come from
// ---------------------------------------------------------------------------
//
// 1. Leg::FK/IK DO NOT USE THE MUJOCO FRAME. They are a cyclic permutation of it:
//
//        p_leg = (p_mujoco.y, p_mujoco.z, p_mujoco.x)
//
//    measured by comparing Leg(Right).FK(-0.125,-0.6,1.15) = (-0.05975, -0.49838,
//    -0.05635) against the right_foot site at the same angles, (-0.05635, -0.05975,
//    -0.49838) in base coordinates. So in the LEG frame:
//
//        x = lateral      y = VERTICAL, +y is up      z = fore-aft
//
//    which is what trajectory_generator.hpp's comment means by "the vertical axis is
//    Y (the foot hangs in -Y)". Everything in this node is in the Leg frame, so no
//    conversion happens anywhere; if you ever compare against RobotModel::footPose()
//    or /foot_pos from traj_node, those are MuJoCo WORLD frame and need both the
//    permutation and the base offset.
//
// 2. elbow_up MUST BE false FOR THE RIGHT LEG. Leg::IK(p, true) returns nullopt at
//    the home pose; Leg::IK(p, false) round-trips to the commanded angles exactly.
//    A wrong branch here is silent: IK returns no solution and this node simply
//    stops updating its command, so the leg holds still and looks like a dead topic.
//    Hence ik_fail_count below, and the throttled warning.
//
// 3. THE LEG POWERS ON AT A SINGULARITY. Left limp with the base clamped, it hangs
//    at knee ~= 0, i.e. fully extended, where the 3x3 foot Jacobian is rank
//    deficient and the IK branch is ill defined. That is why this node starts in
//    PHASE_HOME and does a JOINT-SPACE ramp to the home pose before any IK is ever
//    evaluated. Do not shortcut it by starting in PHASE_TRAJ.
//
// ---------------------------------------------------------------------------
// WORKSPACE: where the amplitude limit comes from
// ---------------------------------------------------------------------------
// Sweeping Leg::IK along a vertical line and a sagittal circle, the usable
// symmetric amplitude about a home pose is set by the leg straightening out
// downwards (y_min ~= -0.561 in the Leg frame for every home, since that is simply
// full extension from the hip), NOT by the joint limits:
//
//     home (yaw,pitch,knee)     home y     symmetric +/-A
//     (-0.125,-0.600,1.150)    -0.4984        62.5 mm     <- bipedal.xml keyframe
//     (-0.125,-0.800,1.450)    -0.4545       107.5 mm
//     (-0.125,-0.900,1.600)    -0.4280       134.5 mm     <- the default below
//     (-0.125,-1.000,1.750)    -0.3989       163.5 mm
//
// So the keyframe pose is a poor bench home: it sits 62 mm above full extension.
// The default home here is more retracted, which both triples the usable range and
// keeps the knee further from its singularity. At 40 mm the worst-case Jacobian
// condition number over a full circle is about 8, against 5.6 at rest.
//
// amplitude is clamped to max_amplitude (default 0.06 m) on the way in, because a
// typo in a ros2 param is otherwise the whole safety story for a real leg.
//
// ---------------------------------------------------------------------------
// mode:=sweep - FRICTION AND GRAVITY IDENTIFICATION
// ---------------------------------------------------------------------------
// The default mode:=traj is everything described above. mode:=sweep is a second,
// much simpler motion that exists for one measurement: separating gravity from
// friction, per joint, WITHOUT leaving position mode.
//
// It drives ONE joint out and back at a constant velocity, every other joint held
// at home, and no IK is evaluated at any point. Constant velocity is the whole
// idea: with qddot = 0 the inertial term M*qddot vanishes, so the motor's reported
// effort is gravity plus friction and nothing else. Friction opposes motion, so it
// changes sign with direction while gravity does not, and visiting the same angle
// in both directions gives two equations for the two unknowns:
//
//     gravity(q)  = ( tau_out(q) + tau_back(q) ) / 2
//     friction    = ( tau_out(q) - tau_back(q) ) / 2
//
// The hysteresis between the two directions IS the friction. The gravity half is a
// MEASUREMENT, independent of the model, so comparing it against MuJoCo's
// qfrc_bias over the same angles is a direct test of the mass properties.
//
// Run each joint at two or three sweep_rate values: Coulomb friction is
// speed-independent while viscous friction grows with speed, so the spread across
// speeds separates those two in turn. Discard a margin either side of each
// reversal before fitting - the velocity is not constant there, and stiction has
// not broken loose yet.
//
// Why this is worth doing before any torque work: the leg holds its own pose
// unpowered, so static friction at the hip pitch is at least the 2.73 Nm the model
// gives for gravity there, while peak torque across the four validated sim bench
// runs was 2.86 Nm. The unmodelled term is the size of the whole signal, and
// wbc_node's tau = M*qddot + h contains no friction at all.
//
// NOTE this measures mass x torque-sensing-scale as a PRODUCT: the effort field is
// the motor's own current-derived estimate, whose absolute accuracy is unknown, so
// a disagreement with qfrc_bias does not say which of the two is wrong. Breaking
// that ambiguity needs a known machined mass on a known arm, i.e. the pendulum rig.
//
//   ros2 run legs_control leg_bench_node --ros-args -p mode:=sweep
//     -p sweep_joint:=right_knee -p sweep_to:=0.90 -p sweep_rate:=0.1 -p cycles:=3.0
//     ... plus the same joints/home/topics/rate as a traj run
class LegBenchNode : public rclcpp::Node {
 public:
    LegBenchNode() : Node("leg_bench_node"), leg_(legs::Side::Right) {
        // --- which leg, and which joints the command vector carries ---------
        const std::string side = declare_parameter<std::string>("side", "right");
        if (side != "right" && side != "left") {
            RCLCPP_FATAL(get_logger(), "side must be 'right' or 'left', got '%s'", side.c_str());
            throw std::runtime_error("bad side parameter");
        }
        side_ = (side == "right") ? legs::Side::Right : legs::Side::Left;
        leg_ = legs::Leg(side_);
        // Leg::IK's branch flag. false is correct for the right leg (see note 2);
        // exposed because the left leg's mirrored params may want the other branch.
        elbow_up_ = declare_parameter<bool>("elbow_up", false);

        // The command vector this node publishes, in order. In sim that is all six
        // joints (an unclaimed joint is left uncontrolled by the MuJoCo plugin, so
        // the other leg would hang limp and swing); on hardware it is just the three
        // real motors, in the order of the hardware's ros2_control block.
        joints_ = declare_parameter<std::vector<std::string>>(
            "joints", std::vector<std::string>{"left_hip_yaw", "left_hip_pitch", "left_knee",
                                               "right_hip_yaw", "right_hip_pitch", "right_knee"});
        // Hold pose for EVERY entry of joints_, same length and order. The three
        // belonging to `side` are the IK home; the rest are held here for the whole
        // run, which is what the physical stand does with the leg that is not built.
        home_ = declare_parameter<std::vector<double>>(
            "home", std::vector<double>{0.125, 0.9, 1.60, -0.125, -0.9, 1.60});
        if (home_.size() != joints_.size()) {
            RCLCPP_FATAL(get_logger(), "home has %zu entries but joints has %zu",
                         home_.size(), joints_.size());
            throw std::runtime_error("home/joints length mismatch");
        }

        // Index of this leg's three joints within joints_, resolved by name so the
        // command order is whatever the controller was configured with.
        const std::string p = (side_ == legs::Side::Right) ? "right_" : "left_";
        for (const auto& suffix : {"hip_yaw", "hip_pitch", "knee"}) {
            const std::string name = p + suffix;
            auto it = std::find(joints_.begin(), joints_.end(), name);
            if (it == joints_.end()) {
                RCLCPP_FATAL(get_logger(), "joint '%s' is not in the joints parameter", name.c_str());
                throw std::runtime_error("missing leg joint");
            }
            leg_idx_.push_back(static_cast<size_t>(std::distance(joints_.begin(), it)));
        }

        // --- mode -----------------------------------------------------------
        // "traj"  the task-space path, through the IK. The default, and everything
        //         below under "trajectory" applies only to it.
        // "sweep" a joint-space constant-velocity out-and-back on ONE joint, for
        //         friction and gravity identification. See the header.
        mode_ = declare_parameter<std::string>("mode", "traj");
        if (mode_ != "traj" && mode_ != "sweep") {
            RCLCPP_FATAL(get_logger(), "mode must be 'traj' or 'sweep', got '%s'", mode_.c_str());
            throw std::runtime_error("bad mode parameter");
        }

        // --- sweep ----------------------------------------------------------
        // Only read when mode == sweep. cycles is reused as the number of complete
        // out-and-back cycles, so a sweep run needs no extra timing parameter.
        sweep_rate_ = declare_parameter<double>("sweep_rate", 0.1);
        sweep_to_   = declare_parameter<double>("sweep_to", 0.0);
        // The same safety role max_amplitude plays for the task-space path: a typo
        // in sweep_to is otherwise the whole safety story. This node does not know
        // the joint limits - they live in the URDF's command_position_min/max, and
        // the driver REJECTS an out-of-range command rather than clamping it, which
        // kills the command stream and drops the leg. So bound the travel here.
        sweep_max_travel_ = declare_parameter<double>("sweep_max_travel", 1.0);
        const std::string sweep_joint = declare_parameter<std::string>("sweep_joint", "");
        if (mode_ == "sweep") {
            auto it = std::find(joints_.begin(), joints_.end(), sweep_joint);
            if (it == joints_.end()) {
                RCLCPP_FATAL(get_logger(),
                             "mode:=sweep needs sweep_joint to name one of the joints "
                             "parameter's entries; got '%s'", sweep_joint.c_str());
                throw std::runtime_error("bad sweep_joint parameter");
            }
            sweep_idx_ = static_cast<size_t>(std::distance(joints_.begin(), it));
            // The sweep starts from the HOME angle, because PHASE_HOME has just
            // ramped there. Not from the measured angle: that one carries the droop.
            sweep_from_ = home_[sweep_idx_];
            double travel = sweep_to_ - sweep_from_;
            if (std::abs(travel) > std::abs(sweep_max_travel_)) {
                const double clamped = sweep_from_ +
                    ((travel > 0.0) ? std::abs(sweep_max_travel_) : -std::abs(sweep_max_travel_));
                RCLCPP_WARN(get_logger(),
                            "sweep_to %.4f is %.4f rad from home %.4f; clamped to %.4f by "
                            "sweep_max_travel %.4f", sweep_to_, travel, sweep_from_, clamped,
                            sweep_max_travel_);
                sweep_to_ = clamped;
                travel = sweep_to_ - sweep_from_;
            }
            if (sweep_rate_ <= 0.0 || std::abs(travel) < 1e-6) {
                RCLCPP_FATAL(get_logger(),
                             "mode:=sweep needs sweep_rate > 0 (got %.4f) and sweep_to "
                             "different from home (travel %.6f rad)", sweep_rate_, travel);
                throw std::runtime_error("degenerate sweep");
            }
            sweep_leg_time_ = std::abs(travel) / sweep_rate_;
        }

        // --- trajectory -----------------------------------------------------
        // "line"   a sinusoid along traj_axis. Start here: it is the task-space
        //          analogue of sine_probe.py, so the lag/gain/RMS analysis already
        //          written for the single motor applies unchanged at the foot.
        // "circle" a circle in the plane spanned by traj_axis and traj_axis2, which
        //          with the defaults is the sagittal (fore-aft, vertical) plane.
        shape_ = declare_parameter<std::string>("shape", "line");
        if (shape_ != "line" && shape_ != "circle") {
            RCLCPP_FATAL(get_logger(), "shape must be 'line' or 'circle', got '%s'", shape_.c_str());
            throw std::runtime_error("bad shape parameter");
        }
        // Leg-frame axes (note 1): y is vertical, z is fore-aft, x is lateral.
        auto a1 = declare_parameter<std::vector<double>>("traj_axis", std::vector<double>{0.0, 1.0, 0.0});
        auto a2 = declare_parameter<std::vector<double>>("traj_axis2", std::vector<double>{0.0, 0.0, 1.0});
        if (a1.size() != 3 || a2.size() != 3) {
            RCLCPP_FATAL(get_logger(), "traj_axis and traj_axis2 must have 3 entries");
            throw std::runtime_error("bad axis parameter");
        }
        axis1_ = Eigen::Vector3d(a1[0], a1[1], a1[2]).normalized();
        axis2_ = Eigen::Vector3d(a2[0], a2[1], a2[2]).normalized();

        max_amplitude_ = declare_parameter<double>("max_amplitude", 0.06);
        const double requested = declare_parameter<double>("amplitude", 0.04);
        amplitude_ = std::min(std::abs(requested), std::abs(max_amplitude_));
        if (amplitude_ < std::abs(requested)) {
            RCLCPP_WARN(get_logger(), "amplitude %.4f m clamped to max_amplitude %.4f m",
                        requested, amplitude_);
        }
        period_   = declare_parameter<double>("period", 4.0);
        cycles_   = declare_parameter<double>("cycles", 5.0);
        // Amplitude is ramped in over this many seconds of PHASE_TRAJ, so the first
        // command is continuous with the hold rather than a step onto the circle.
        fade_in_  = declare_parameter<double>("fade_in", 2.0);

        // --- timing ---------------------------------------------------------
        rate_        = declare_parameter<double>("rate", 500.0);
        home_rate_   = declare_parameter<double>("home_rate", 0.3);   // rad/s, joint space
        hold_time_   = declare_parameter<double>("hold_time", 2.0);
        settle_time_ = declare_parameter<double>("settle_time", 2.0);

        const std::string command_topic = declare_parameter<std::string>(
            "command_topic", "/position_controller/commands");
        const std::string state_topic = declare_parameter<std::string>(
            "state_topic", "/joint_states");
        const std::string log_path = declare_parameter<std::string>(
            "log_path", "leg_bench_log.csv");

        cmd_.assign(home_.size(), 0.0);

        pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(command_topic, 10);
        sub_ = create_subscription<sensor_msgs::msg::JointState>(
            state_topic, 10, std::bind(&LegBenchNode::on_state, this, std::placeholders::_1));

        if (!log_path.empty()) {
            log_.open(log_path);
            // Both the commanded foot position and the FK of the MEASURED angles, so
            // the foot-level error is in the file directly and does not have to be
            // reconstructed later. That is the number this whole test exists to get.
            // v_meas / tau_meas are the measured velocity and the motor's reported
            // effort, in Nm. They are what makes mode:=sweep analysable at all, and
            // they are cheap to carry on a traj run too: tau/kp is an independent
            // check on the position error, and v is how the velocity-channel noise
            // (+/- 0.2 rad/s measured, which kd multiplies into torque ripple) shows
            // up in the data rather than only in the sound of the leg.
            log_ << "time,phase,"
                 << "foot_des_x,foot_des_y,foot_des_z,"
                 << "foot_meas_x,foot_meas_y,foot_meas_z,"
                 << "q_cmd_yaw,q_cmd_pitch,q_cmd_knee,"
                 << "q_meas_yaw,q_meas_pitch,q_meas_knee,"
                 << "v_meas_yaw,v_meas_pitch,v_meas_knee,"
                 << "tau_meas_yaw,tau_meas_pitch,tau_meas_knee,"
                 << "ik_fail\n";
            RCLCPP_INFO(get_logger(), "logging to %s", log_path.c_str());
        }

        timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / rate_),
            std::bind(&LegBenchNode::tick, this));

        if (mode_ == "sweep") {
            RCLCPP_INFO(get_logger(),
                        "%s leg, SWEEP %s from %.4f to %.4f rad at %.3f rad/s, %.1f s one way, "
                        "%.1f cycles (%.1f s total) -> %s",
                        side.c_str(), sweep_joint.c_str(), sweep_from_, sweep_to_, sweep_rate_,
                        sweep_leg_time_, cycles_, cycles_ * 2.0 * sweep_leg_time_,
                        command_topic.c_str());
        } else {
            RCLCPP_INFO(get_logger(),
                        "%s leg, shape=%s amplitude=%.3f m period=%.2f s cycles=%.1f -> %s",
                        side.c_str(), shape_.c_str(), amplitude_, period_, cycles_,
                        command_topic.c_str());
        }
    }

    ~LegBenchNode() {
        if (log_.is_open()) log_.close();
    }

 private:
    enum Phase { PHASE_WAIT, PHASE_HOME, PHASE_HOLD, PHASE_TRAJ, PHASE_SETTLE, PHASE_DONE };

    static const char* phase_name(Phase p) {
        switch (p) {
            case PHASE_WAIT:   return "wait";
            case PHASE_HOME:   return "home";
            case PHASE_HOLD:   return "hold";
            case PHASE_TRAJ:   return "traj";
            case PHASE_SETTLE: return "settle";
            default:           return "done";
        }
    }

    void on_state(const sensor_msgs::msg::JointState& msg) {
        // Resolve by name every message: JointState guarantees no ordering, and on
        // hardware the broadcaster's order is not the ros2_control block's order.
        //
        // velocity and effort are OPTIONAL on a JointState. joint_state_broadcaster
        // publishes them only because the hardware exports those state interfaces,
        // and the three arrays are not guaranteed to be the same length, so each is
        // length-checked on its own rather than gating the loop on position alone.
        for (size_t i = 0; i < msg.name.size(); ++i) {
            if (i < msg.position.size()) measured_[msg.name[i]]     = msg.position[i];
            if (i < msg.velocity.size()) measured_vel_[msg.name[i]] = msg.velocity[i];
            if (i < msg.effort.size())   measured_eff_[msg.name[i]] = msg.effort[i];
        }
        if (!have_state_) {
            for (const auto& n : joints_) {
                if (measured_.find(n) == measured_.end()) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                         "waiting for joint '%s' in the state topic", n.c_str());
                    return;
                }
            }
            have_state_ = true;
        }
    }

    // This leg's three measured angles, in (yaw, pitch, knee) order.
    bool measured_leg(double& yaw, double& pitch, double& knee) const {
        auto get = [&](size_t k, double& out) {
            auto it = measured_.find(joints_[leg_idx_[k]]);
            if (it == measured_.end()) return false;
            out = it->second;
            return true;
        };
        return get(0, yaw) && get(1, pitch) && get(2, knee);
    }

    // Measured velocity or effort for this leg's joint k, NaN when the state topic
    // has not carried that field. Deliberately separate from measured_leg(): position
    // gates the phase machine and must be present, while these two are log-only and a
    // missing value must not stall the run.
    double measured_aux(const std::unordered_map<std::string, double>& m, size_t k) const {
        auto it = m.find(joints_[leg_idx_[k]]);
        return (it == m.end()) ? std::nan("") : it->second;
    }

    void tick() {
        if (phase_ == PHASE_DONE) return;

        if (phase_ == PHASE_WAIT) {
            if (!have_state_) return;
            // Start the command AT the measured pose, so activating this node cannot
            // step the leg anywhere. Everything after this is a ramp from here.
            for (size_t i = 0; i < joints_.size(); ++i) {
                auto it = measured_.find(joints_[i]);
                cmd_[i] = (it != measured_.end()) ? it->second : home_[i];
            }
            phase_ = PHASE_HOME;
            phase_t_ = 0.0;
            RCLCPP_INFO(get_logger(), "state acquired; ramping to home at %.2f rad/s", home_rate_);
        }

        const double dt = 1.0 / rate_;
        phase_t_ += dt;

        switch (phase_) {
            case PHASE_HOME: {
                // JOINT-space ramp, deliberately: at power-on the leg hangs at the
                // singularity (note 3), so no IK may be evaluated yet.
                const double step = home_rate_ * dt;
                double worst = 0.0;
                for (size_t i = 0; i < cmd_.size(); ++i) {
                    const double e = home_[i] - cmd_[i];
                    worst = std::max(worst, std::abs(e));
                    cmd_[i] += (std::abs(e) > step) ? ((e > 0.0) ? step : -step) : e;
                }
                if (worst < 1e-4) {
                    // Latch the home foot position from the HOME ANGLES, not from the
                    // measured ones. Under a P controller the leg sits a little below
                    // its target (1.04 deg of gravity droop at hip_pitch, p=150), and
                    // centring the path on the drooped pose would bake that error
                    // into every later comparison with the sim or the hardware.
                    centre_ = leg_.FK(home_[leg_idx_[0]], home_[leg_idx_[1]], home_[leg_idx_[2]]);
                    // Seed the logged desired position too. A phase transition takes
                    // effect before solve_to() runs on that same tick, so without this
                    // the first row labelled "traj" carries foot_des = (0,0,0) and
                    // corrupts any error metric computed over the traj rows.
                    foot_des_ = centre_;
                    phase_ = PHASE_HOLD;
                    phase_t_ = 0.0;
                    RCLCPP_INFO(get_logger(),
                                "home reached; foot at (%.5f, %.5f, %.5f) in the Leg frame; "
                                "holding %.1f s", centre_.x(), centre_.y(), centre_.z(), hold_time_);
                }
                break;
            }
            case PHASE_HOLD:
                if (phase_t_ >= hold_time_) {
                    phase_ = PHASE_TRAJ;
                    phase_t_ = 0.0;
                    RCLCPP_INFO(get_logger(), "starting %s trajectory", shape_.c_str());
                }
                break;

            case PHASE_TRAJ: {
                // A sweep cycle is out AND back, so twice the one-way time.
                const double total = (mode_ == "sweep") ? (cycles_ * 2.0 * sweep_leg_time_)
                                                        : (cycles_ * period_);
                if (phase_t_ >= total) {
                    phase_ = PHASE_SETTLE;
                    phase_t_ = 0.0;
                    RCLCPP_INFO(get_logger(),
                                "trajectory complete: %d IK failures, settling %.1f s",
                                ik_fail_count_, settle_time_);
                    break;
                }
                // Raised-cosine fade so position, velocity AND acceleration are all
                // continuous at the start. A linear ramp would step the acceleration.
                // Not used by the sweep: a triangle wave is already continuous in
                // position, and fading its velocity in would destroy the one property
                // the measurement depends on.
                double fade = 1.0;
                if (fade_in_ > 0.0 && phase_t_ < fade_in_) {
                    fade = 0.5 * (1.0 - std::cos(M_PI * phase_t_ / fade_in_));
                }
                if (mode_ == "sweep") {
                    sweep_step();
                    break;
                }
                const double w = 2.0 * M_PI / period_;
                const double a = amplitude_ * fade;
                Eigen::Vector3d target = centre_ + a * std::sin(w * phase_t_) * axis1_;
                if (shape_ == "circle") {
                    // cos()-1 on the second axis so the path leaves the centre rather
                    // than starting a radius away from it.
                    target += a * (std::cos(w * phase_t_) - 1.0) * axis2_;
                }
                solve_to(target);
                break;
            }
            case PHASE_SETTLE:
                if (phase_t_ >= settle_time_) {
                    phase_ = PHASE_DONE;
                    RCLCPP_INFO(get_logger(), "done; holding the last command. %d IK failures total.",
                                ik_fail_count_);
                }
                break;

            default:
                break;
        }

        publish_and_log();
    }

    // Run the IK and write the three joint entries. On failure the previous command
    // is left in place: the leg holds rather than jumping, and the failure is counted
    // and logged so a run that silently stopped tracking is visible in the CSV.
    void solve_to(const Eigen::Vector3d& target) {
        auto q = leg_.IK(target, elbow_up_);
        ik_failed_now_ = !q.has_value();
        if (!q) {
            ++ik_fail_count_;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "IK returned nullopt for (%.4f, %.4f, %.4f) in the Leg frame "
                                 "(unreachable or outside the joint limits); holding",
                                 target.x(), target.y(), target.z());
            return;
        }
        foot_des_ = target;
        cmd_[leg_idx_[0]] = q->hip_yaw;
        cmd_[leg_idx_[1]] = q->hip_pitch;
        cmd_[leg_idx_[2]] = q->knee_pitch;
    }

    // One tick of mode:=sweep. A triangle wave on a single joint at a constant speed
    // of sweep_rate_, every other joint left wherever PHASE_HOME put it, which is home.
    // Nothing here touches the IK, by design: the whole point is a motion that is valid
    // at a singularity and whose velocity is exactly constant between reversals.
    void sweep_step() {
        const double travel = sweep_to_ - sweep_from_;
        const double dir = (travel >= 0.0) ? 1.0 : -1.0;
        const double u = std::fmod(phase_t_, 2.0 * sweep_leg_time_);
        cmd_[sweep_idx_] = (u < sweep_leg_time_)
            ? sweep_from_ + dir * sweep_rate_ * u
            : sweep_to_   - dir * sweep_rate_ * (u - sweep_leg_time_);
        // Keep the task-space columns meaningful even though no IK ran: this is the
        // foot position the commanded angles correspond to, so foot_des vs foot_meas
        // still reads as a tracking error rather than as (0,0,0).
        foot_des_ = leg_.FK(cmd_[leg_idx_[0]], cmd_[leg_idx_[1]], cmd_[leg_idx_[2]]);
    }

    void publish_and_log() {
        std_msgs::msg::Float64MultiArray msg;
        msg.data = cmd_;
        pub_->publish(msg);

        if (!log_.is_open()) return;
        if (t0_ == 0.0) t0_ = now().seconds();

        double yaw = 0.0, pitch = 0.0, knee = 0.0;
        Eigen::Vector3d meas(std::nan(""), std::nan(""), std::nan(""));
        if (measured_leg(yaw, pitch, knee)) meas = leg_.FK(yaw, pitch, knee);

        log_ << std::fixed << std::setprecision(6)
             << (now().seconds() - t0_) << "," << phase_name(phase_) << ","
             << foot_des_.x() << "," << foot_des_.y() << "," << foot_des_.z() << ","
             << meas.x() << "," << meas.y() << "," << meas.z() << ","
             << cmd_[leg_idx_[0]] << "," << cmd_[leg_idx_[1]] << "," << cmd_[leg_idx_[2]] << ","
             << yaw << "," << pitch << "," << knee << ","
             << measured_aux(measured_vel_, 0) << "," << measured_aux(measured_vel_, 1) << ","
             << measured_aux(measured_vel_, 2) << ","
             << measured_aux(measured_eff_, 0) << "," << measured_aux(measured_eff_, 1) << ","
             << measured_aux(measured_eff_, 2) << ","
             << (ik_failed_now_ ? 1 : 0) << "\n";
    }

    legs::Leg leg_;
    legs::Side side_ = legs::Side::Right;
    bool elbow_up_ = false;

    std::vector<std::string> joints_;
    std::vector<double> home_;
    std::vector<size_t> leg_idx_;
    std::vector<double> cmd_;
    std::unordered_map<std::string, double> measured_;
    std::unordered_map<std::string, double> measured_vel_;
    std::unordered_map<std::string, double> measured_eff_;
    bool have_state_ = false;

    std::string mode_;
    // sweep_leg_time_ is the ONE-WAY duration, |sweep_to - sweep_from| / sweep_rate.
    size_t sweep_idx_ = 0;
    double sweep_rate_ = 0.1, sweep_to_ = 0.0, sweep_from_ = 0.0;
    double sweep_max_travel_ = 1.0, sweep_leg_time_ = 0.0;

    std::string shape_;
    Eigen::Vector3d axis1_{0.0, 1.0, 0.0};
    Eigen::Vector3d axis2_{0.0, 0.0, 1.0};
    Eigen::Vector3d centre_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d foot_des_ = Eigen::Vector3d::Zero();
    double amplitude_ = 0.0, max_amplitude_ = 0.06, period_ = 4.0, cycles_ = 5.0, fade_in_ = 2.0;
    double rate_ = 500.0, home_rate_ = 0.3, hold_time_ = 2.0, settle_time_ = 2.0;

    Phase phase_ = PHASE_WAIT;
    double phase_t_ = 0.0, t0_ = 0.0;
    int ik_fail_count_ = 0;
    bool ik_failed_now_ = false;

    std::ofstream log_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LegBenchNode>());
    rclcpp::shutdown();
    return 0;
}
