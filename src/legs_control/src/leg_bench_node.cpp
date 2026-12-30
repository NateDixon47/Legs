#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "legs_dynamics/robot_model.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "utilities/leg.hpp"

using namespace std::chrono_literals;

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
        // Leg::IK's branch flag. false is correct for the right leg;
        // exposed because the left leg's mirrored params may want the other branch.
        elbow_up_ = declare_parameter<bool>("elbow_up", false);

        // In sim all six joints: an unclaimed joint is left uncontrolled by the MuJoCo
        // plugin, so the other leg would hang limp. On hardware, just the three motors,
        // in the order of the hardware's ros2_control block.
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
        // "traj"  the task-space path, through the IK (the default)
        // "sweep" a joint-space constant-velocity out-and-back on ONE joint, for
        //         friction and gravity identification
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
        // A typo in sweep_to is otherwise the whole safety story. The driver REJECTS an
        // out-of-range command rather than clamping it, which kills the command stream
        // and drops the leg, so bound the travel here.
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
        // "line"   a sinusoid along traj_axis
        // "circle" a circle in the plane spanned by traj_axis and traj_axis2, which
        //          with the defaults is the sagittal plane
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
            "log_path", "logs/leg_bench_log.csv");

        // --- control mode (see the control_mode:=effort note) ----------------
        const std::string control_mode = declare_parameter<std::string>("control_mode", "position");
        if (control_mode != "position" && control_mode != "effort") {
            RCLCPP_FATAL(get_logger(), "control_mode must be 'position' or 'effort', got '%s'",
                         control_mode.c_str());
            throw std::runtime_error("bad control_mode parameter");
        }
        mode_effort_ = (control_mode == "effort");
        const std::string effort_topic = declare_parameter<std::string>(
            "effort_topic", "/effort_controller/commands");
        auto vec3 = [this](const std::string& name, const std::vector<double>& def) {
            const auto v = declare_parameter<std::vector<double>>(name, def);
            if (v.size() != 3) {
                RCLCPP_FATAL(get_logger(), "%s needs exactly 3 entries (yaw, pitch, knee), got %zu",
                             name.c_str(), v.size());
                throw std::runtime_error("bad gain parameter");
            }
            return std::array<double, 3>{{v[0], v[1], v[2]}};
        };
        // Sized against STICTION, not against a damping ratio: see note 3.
        kp_ = vec3("kp_joint", {30.0, 30.0, 30.0});
        kd_ = vec3("kd_joint", {0.5, 0.5, 0.5});
        // SLIDING Coulomb friction from mode:=sweep, deliberately not the larger
        // breakaway value: feeding forward the static figure overshoots once the joint
        // is moving and invites a limit cycle.
        coulomb_ = vec3("coulomb", {0.286, 0.297, 0.377});
        vel_tau_      = declare_parameter<double>("vel_filter_tau", 0.02);
        coulomb_eps_  = declare_parameter<double>("coulomb_vel_eps", 0.02);
        // 4.0 Nm covers the 2.86 Nm validated trajectory peak and the 1.53 Nm worst-case
        // gravity-plus-breakaway. The URDF backstop is 5.0 and the driver REJECTS rather
        // than clamps, so this clamp should always be the one that binds. Raise it only
        // for gain identification, with max_tracking_error ENABLED. See docs/notes.md.
        effort_limit_ = declare_parameter<double>("effort_limit", 4.0);
        // Tracking-error guard, in radians; <= 0 disables it. 0.15 rad is 8.6 deg, well
        // above the ~2 deg of stiction lag the PD normally carries and well below the
        // 22-42 deg excursions that produced the limit cycle.
        max_err_ = declare_parameter<double>("max_tracking_error", 0.15);

        // --- gravity model (log-only) ----------------------------------------
        // An empty mjcf_path resolves to the bench scene in legs_description, through
        // the ament index so both a --symlink-install and an installed tree work.
        std::string mjcf_path = declare_parameter<std::string>("mjcf_path", "");
        if (mjcf_path.empty()) {
            mjcf_path = ament_index_cpp::get_package_share_directory("legs_description")
                      + "/mujoco/scene_bench.xml";
        }
        // First dof index of this leg's three joints in the nv=12 gravity vector:
        // the free base takes 0..5, and RobotModel's joint order (kJointNames in
        // robot_model.cpp) is left yaw/pitch/knee then right yaw/pitch/knee.
        grav_dof0_ = (side_ == legs::Side::Right) ? 9 : 6;
        // NOT fatal on failure: this is a log column, and a hardware run in progress
        // matters more than it does.
        try {
            model_ = std::make_unique<dynamics::RobotModel>(mjcf_path);
            RCLCPP_INFO(get_logger(), "gravity model loaded (nv=%d), %s leg at dof %d..%d: %s",
                        model_->nv(), side.c_str(), grav_dof0_, grav_dof0_ + 2, mjcf_path.c_str());
        } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "gravity model NOT loaded, tau_grav_* will be NaN: %s",
                        e.what());
        }
        // In effort mode the gravity term is not a log column, it is the feedforward.
        // Without it the leg would be commanded kp*e alone, which at the home pose is
        // 0.36 Nm short on the hips - so refuse to start rather than run degraded.
        if (mode_effort_ && !model_) {
            RCLCPP_FATAL(get_logger(),
                         "control_mode:=effort needs the gravity model, which failed to load");
            throw std::runtime_error("no gravity model for effort mode");
        }
        if (mode_effort_) {
            pub_effort_ = create_publisher<std_msgs::msg::Float64MultiArray>(effort_topic, 10);
            RCLCPP_WARN(get_logger(),
                        "EFFORT MODE: kp (%.1f, %.1f, %.1f) kd (%.2f, %.2f, %.2f) "
                        "coulomb (%.3f, %.3f, %.3f) clamp +/-%.2f Nm -> %s. There is no "
                        "position loop under this; stream must be live BEFORE the switch.",
                        kp_[0], kp_[1], kp_[2], kd_[0], kd_[1], kd_[2],
                        coulomb_[0], coulomb_[1], coulomb_[2], effort_limit_,
                        effort_topic.c_str());
        }

        cmd_.assign(home_.size(), 0.0);
        prev_cmd_.assign(home_.size(), 0.0);

        pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(command_topic, 10);
        sub_ = create_subscription<sensor_msgs::msg::JointState>(
            state_topic, 10, std::bind(&LegBenchNode::on_state, this, std::placeholders::_1));

        if (!log_path.empty()) {
            log_.open(log_path);
            // Both the commanded foot position and the FK of the MEASURED angles, so the
            // foot-level error is in the file directly. tau_grav is MuJoCo's g(q) at the
            // measured angles, so tau_meas - tau_grav is a friction residual.
            log_ << "time,phase,"
                 << "foot_des_x,foot_des_y,foot_des_z,"
                 << "foot_meas_x,foot_meas_y,foot_meas_z,"
                 << "q_cmd_yaw,q_cmd_pitch,q_cmd_knee,"
                 << "q_meas_yaw,q_meas_pitch,q_meas_knee,"
                 << "v_meas_yaw,v_meas_pitch,v_meas_knee,"
                 << "tau_meas_yaw,tau_meas_pitch,tau_meas_knee,"
                 << "tau_grav_yaw,tau_grav_pitch,tau_grav_knee,"
                 << "tau_cmd_yaw,tau_cmd_pitch,tau_cmd_knee,"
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
        // Resolve by name: JointState guarantees no ordering, and on hardware the
        // broadcaster's order is not the ros2_control block's order. velocity and effort
        // are optional and are length-checked separately from position.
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

    // NaN when the state topic has not carried that field. Separate from measured_leg():
    // position gates the phase machine, while these two are log-only.
    double measured_aux(const std::unordered_map<std::string, double>& m, size_t k) const {
        auto it = m.find(joints_[leg_idx_[k]]);
        return (it == m.end()) ? std::nan("") : it->second;
    }

    // MuJoCo's g(q) for this leg's three joints, or NaN when no model loaded. Non-const
    // because setState mutates the model's own mjData. The other leg's angles stay zero
    // deliberately -- they cannot move these three numbers. See docs/notes.md.
    Eigen::Vector3d gravity_at(double yaw, double pitch, double knee) {
        if (!model_) return Eigen::Vector3d(std::nan(""), std::nan(""), std::nan(""));
        Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
        const int k = (side_ == legs::Side::Right) ? 3 : 0;
        q[k] = yaw;
        q[k + 1] = pitch;
        q[k + 2] = knee;
        model_->setState(Eigen::Isometry3d::Identity(), q);
        const Eigen::VectorXd g = model_->gravityForces();
        return Eigen::Vector3d(g[grav_dof0_], g[grav_dof0_ + 1], g[grav_dof0_ + 2]);
    }

    void tick() {
        if (phase_ == PHASE_DONE) {
            // EFFORT mode cannot simply stop -- that freezes the last torque open loop
            // with no PD left to correct drift -- so keep publishing the hold.
            if (mode_effort_) {
                publish_and_log();
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "effort hold is LIVE and this node is the only thing "
                                     "holding the leg");
            }
            return;
        }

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
                    // From the HOME ANGLES, not the measured ones: under a P controller
                    // the leg droops ~1 deg and that would bake into every comparison.
                    centre_ = leg_.FK(home_[leg_idx_[0]], home_[leg_idx_[1]], home_[leg_idx_[2]]);
                    // A phase transition takes effect before solve_to() runs on the same
                    // tick, so without this the first "traj" row carries foot_des = 0.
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
                // Raised-cosine fade so acceleration is continuous at the start. Not used
                // by the sweep: it would destroy the constant velocity it measures.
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
                    if (mode_effort_) {
                        // In position mode "done" means the node is finished and killing it
                        // is harmless. In effort mode killing it drops the leg, so say so
                        // here rather than printing something that invites a Ctrl-C.
                        RCLCPP_WARN(get_logger(),
                                    "trajectory done, %d IK failures. STILL STREAMING the "
                                    "gravity-compensation hold. Do NOT kill this node until "
                                    "AFTER switching back to position_controller - the effort "
                                    "command seeds to zero, so stopping the stream drops the "
                                    "leg limp.", ik_fail_count_);
                    } else {
                        RCLCPP_INFO(get_logger(),
                                    "done; holding the last command. %d IK failures total.",
                                    ik_fail_count_);
                    }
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

    // A triangle wave on a single joint at constant speed, every other joint left at home.
    // Nothing here touches the IK: the motion must stay valid at a singularity.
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

    // tau = g(q_meas) + coulomb*sign(qd_des) + kp*(q_des - q_meas) + kd*(qd_des - qd_filt)
    //
    // NaN when it cannot be computed, which the caller turns into "publish nothing"
    // rather than "publish zero". Gravity is evaluated at the MEASURED angles.
    Eigen::Vector3d effort_command(double dt, bool have,
                                   double yaw, double pitch, double knee,
                                   const Eigen::Vector3d& grav) {
        const Eigen::Vector3d nan3(std::nan(""), std::nan(""), std::nan(""));
        if (!have || !grav.allFinite()) return nan3;
        const double q_meas[3] = {yaw, pitch, knee};

        // TRACKING-ERROR GUARD. A saturated PD turns a large displacement into a
        // bang-bang limit cycle (measured 20-46 deg pk-pk at 2.0-2.6 Hz). Past
        // max_tracking_error this latches to GRAVITY + DAMPING: kp and the Coulomb term
        // are dropped, kd is KEPT -- dropping kd too let a joint coast ~50 deg, which is
        // worse than the limit cycle. Sticky on purpose. See docs/notes.md.
        if (max_err_ > 0.0 && !grav_only_) {
            for (int k = 0; k < 3; ++k) {
                const double e = cmd_[leg_idx_[static_cast<size_t>(k)]] - q_meas[k];
                if (std::abs(e) > max_err_) {
                    grav_only_ = true;
                    RCLCPP_ERROR(get_logger(),
                                 "TRACKING ERROR GUARD: '%s' is %.2f deg off target (limit "
                                 "%.2f deg). LATCHED to gravity + damping: the position term "
                                 "is off and the leg will NOT track, but damping still brakes "
                                 "it. Still streaming - do not kill this node until after "
                                 "switching back to position_controller. Restart to clear.",
                                 joints_[leg_idx_[static_cast<size_t>(k)]].c_str(),
                                 e * 180.0 / M_PI, max_err_ * 180.0 / M_PI);
                    break;
                }
            }
        }
        if (grav_only_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "gravity + damping hold is latched; the leg is braked "
                                 "but is not tracking");
        }

        Eigen::Vector3d tau;
        for (int k = 0; k < 3; ++k) {
            const size_t i = leg_idx_[static_cast<size_t>(k)];
            const double q_des  = cmd_[i];
            const double qd_des = have_prev_cmd_ ? (cmd_[i] - prev_cmd_[i]) / dt : 0.0;

            // One-pole low pass on the measured velocity. kd on the raw channel is not
            // usable: see note 4. A missing sample leaves the filter state alone rather
            // than poisoning it with NaN.
            const double v_raw = measured_aux(measured_vel_, static_cast<size_t>(k));
            if (std::isfinite(v_raw)) {
                const double a = dt / (vel_tau_ + dt);
                vel_filt_[static_cast<size_t>(k)] += a * (v_raw - vel_filt_[static_cast<size_t>(k)]);
            }

            // Once latched, the position and Coulomb terms are dropped and the damping
            // reference becomes zero velocity: the joint is asked only to stop.
            double t = grav[k]
                     + kd_[static_cast<size_t>(k)]
                       * ((grav_only_ ? 0.0 : qd_des) - vel_filt_[static_cast<size_t>(k)]);
            if (!grav_only_) {
                t += kp_[static_cast<size_t>(k)] * (q_des - q_meas[k]);

                // DESIRED velocity, never measured: see note 5.
                if (std::abs(qd_des) > coulomb_eps_) {
                    t += coulomb_[static_cast<size_t>(k)] * ((qd_des > 0.0) ? 1.0 : -1.0);
                }
            }

            // Clamp INSIDE the URDF bound: the driver rejects rather than clamps, and a
            // rejection kills the command stream. See note 6.
            tau[k] = std::max(-effort_limit_, std::min(effort_limit_, t));
        }
        return tau;
    }

    void publish_and_log() {
        const double dt = 1.0 / rate_;

        // Resolved once: the measured angles feed BOTH the logged FK and, in effort
        // mode, the gravity feedforward.
        double yaw = 0.0, pitch = 0.0, knee = 0.0;
        Eigen::Vector3d meas(std::nan(""), std::nan(""), std::nan(""));
        Eigen::Vector3d grav(std::nan(""), std::nan(""), std::nan(""));
        const bool have = measured_leg(yaw, pitch, knee);
        if (have) {
            meas = leg_.FK(yaw, pitch, knee);
            grav = gravity_at(yaw, pitch, knee);
        }

        Eigen::Vector3d tau_cmd(std::nan(""), std::nan(""), std::nan(""));
        if (mode_effort_) {
            tau_cmd = effort_command(dt, have, yaw, pitch, knee, grav);
            if (tau_cmd.allFinite()) {
                std_msgs::msg::Float64MultiArray msg;
                // Sized and ordered like joints_, same as the position command, so the
                // entries for any joint this node is not driving stay at zero.
                msg.data.assign(joints_.size(), 0.0);
                for (int k = 0; k < 3; ++k) {
                    msg.data[leg_idx_[static_cast<size_t>(k)]] = tau_cmd[k];
                }
                pub_effort_->publish(msg);
            } else {
                // Publishing nothing leaves the forward controller holding its last
                // command. A zero would be LIMP, with no position loop underneath.
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                     "effort command not finite (state or gravity missing); "
                                     "holding the previous command");
            }
        } else {
            std_msgs::msg::Float64MultiArray msg;
            msg.data = cmd_;
            pub_->publish(msg);
        }

        // Next tick's desired velocity is differenced from this command, so this must
        // happen after effort_command() has read the previous one.
        prev_cmd_ = cmd_;
        have_prev_cmd_ = true;

        if (!log_.is_open()) return;
        if (t0_ == 0.0) t0_ = now().seconds();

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
             << grav.x() << "," << grav.y() << "," << grav.z() << ","
             << tau_cmd.x() << "," << tau_cmd.y() << "," << tau_cmd.z() << ","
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

    // Effort mode (see the control_mode:=effort header note). vel_filt_ is the
    // low-passed measured velocity the kd term uses; prev_cmd_ is the previous tick's
    // command, differenced to get the desired velocity.
    bool mode_effort_ = false;
    std::array<double, 3> kp_{{30.0, 30.0, 30.0}};
    std::array<double, 3> kd_{{0.5, 0.5, 0.5}};
    std::array<double, 3> coulomb_{{0.286, 0.297, 0.377}};
    std::array<double, 3> vel_filt_{{0.0, 0.0, 0.0}};
    double vel_tau_ = 0.02, coulomb_eps_ = 0.02, effort_limit_ = 4.0;
    double max_err_ = 0.15;
    bool grav_only_ = false;
    std::vector<double> prev_cmd_;
    bool have_prev_cmd_ = false;

    // Gravity model: the log column in position mode, the feedforward in effort mode.
    // Null when the MJCF failed to load, so every use is guarded; grav_dof0_ is this
    // leg's first dof index in the nv=12 gravity vector, set once `side` is known.
    std::unique_ptr<dynamics::RobotModel> model_;
    int grav_dof0_ = 9;

    std::ofstream log_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_effort_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LegBenchNode>());
    rclcpp::shutdown();
    return 0;
}
