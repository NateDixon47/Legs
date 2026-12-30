// Gravity-feedforward + PD controller for the single-motor pendulum test rig.
//
//     tau = mgr*sin(q) + kp*(q_des - q_meas) + kd*(qd_des - qd_filt)
//         + coulomb*sign(qd_des),  clamped to +/-effort_limit
//
// The same control law leg_bench_node runs in control_mode:=effort, so results
// transfer. Modes: hold, sine, chirp, torque, idle. Safety band, barrier and fault
// behaviour are all parameters below.
//
// Measured rig constants, the delay/kd relationship and the safety-layer derivation
// are in docs/notes.md.
#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

// Quintic smoothstep and its first two derivatives with respect to x. Chosen over a
// raised cosine because s''(0) = s''(1) = 0, so the desired ACCELERATION is continuous at
// both ends of a ramp; a raised cosine steps the acceleration at the start of the ramp.
namespace
{
double smoothstep(double x)
{
    x = std::max(0.0, std::min(1.0, x));
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
}
double smoothstep_d(double x)
{
    if (x <= 0.0 || x >= 1.0) {return 0.0;}
    return 30.0 * x * x * (1.0 - x) * (1.0 - x);
}
double smoothstep_dd(double x)
{
    if (x <= 0.0 || x >= 1.0) {return 0.0;}
    return 60.0 * x * (1.0 - x) * (1.0 - 2.0 * x);
}
}  // namespace

class PendulumNode : public rclcpp::Node
{
public:
    enum class Mode {hold, sine, chirp, torque, idle};
    enum class Phase {waiting, approach, run, done};

    PendulumNode()
    : Node("pendulum_node")
    {
        joint_   = declare_parameter<std::string>("joint", "arm_joint");
        // kp 30 / kd 3.0 measured saturation-free; kp 100 clamps. See docs/notes.md.
        kp_      = declare_parameter<double>("kp", 30.0);
        kd_      = declare_parameter<double>("kd", 3.0);
        // m*g*r, MEASURED 2026-12-14: 0.339 kg arm + 0.626 kg payload with its centre at
        // 437.3 mm, giving 0.965 kg at a 0.36049 m CoM radius.
        mgr_     = declare_parameter<double>("mgr", 3.4126);
        coulomb_ = declare_parameter<double>("coulomb", 0.0);
        coulomb_eps_  = declare_parameter<double>("coulomb_vel_eps", 0.02);
        vel_tau_      = declare_parameter<double>("vel_filter_tau", 0.02);
        // On the FILTERED velocity: the raw signal's noise floor sits above 0.05 rad/s.
        breakaway_vel_ = declare_parameter<double>("breakaway_vel", 0.15);
        effort_limit_ = declare_parameter<double>("effort_limit", 6.0);
        rate_         = declare_parameter<double>("rate", 500.0);
        q_des_        = declare_parameter<double>("q_des", 0.0);
        // sim realism, all off by default -- see docs/notes.md
        sim_delay_ms_ = declare_parameter<double>("sim_delay_ms", 0.0);
        enc_lsb_      = declare_parameter<double>("enc_lsb", 0.0);
        vel_noise_    = declare_parameter<double>("vel_noise", 0.0);
        // Ramp the target rather than stepping it: a step asks for infinite acceleration
        // and just saturates the clamp, which measures the clamp and not the loop.
        slew_         = declare_parameter<double>("slew", 1.0);   // rad/s, <=0 disables

        // ---- experiment modes -- see docs/notes.md -------------------
        mode_str_      = declare_parameter<std::string>("mode", "hold");
        traj_amplitude_ = declare_parameter<double>("traj_amplitude", 0.20);
        traj_frequency_ = declare_parameter<double>("traj_frequency", 0.50);
        traj_center_    = declare_parameter<double>("traj_center", 0.0);
        traj_duration_  = declare_parameter<double>("traj_duration", 30.0);
        traj_ramp_      = declare_parameter<double>("traj_ramp", 3.0);
        approach_time_  = declare_parameter<double>("approach_time", 3.0);
        start_delay_    = declare_parameter<double>("start_delay", 2.0);
        chirp_f0_       = declare_parameter<double>("chirp_f0", 0.2);
        chirp_f1_       = declare_parameter<double>("chirp_f1", 3.0);
        torque_rate_    = declare_parameter<double>("torque_rate", 0.2);
        torque_hold_    = declare_parameter<double>("torque_hold", 2.0);

        if      (mode_str_ == "hold")   {mode_ = Mode::hold;}
        else if (mode_str_ == "sine")   {mode_ = Mode::sine;}
        else if (mode_str_ == "chirp")  {mode_ = Mode::chirp;}
        else if (mode_str_ == "torque") {mode_ = Mode::torque;}
        else if (mode_str_ == "idle")   {mode_ = Mode::idle;}
        else {
            RCLCPP_FATAL(get_logger(), "unknown mode '%s' "
                         "(hold|sine|chirp|torque|idle)", mode_str_.c_str());
            throw std::runtime_error("bad mode");
        }
        // The envelope needs room to ramp up and back down inside the run.
        if (mode_ == Mode::sine && traj_duration_ > 0.0 &&
            traj_duration_ < 2.0 * traj_ramp_) {
            RCLCPP_FATAL(get_logger(),
                         "traj_duration %.1f s cannot contain two %.1f s ramps",
                         traj_duration_, traj_ramp_);
            throw std::runtime_error("bad trajectory timing");
        }
        // A sine that cannot physically be produced is better caught here than halfway
        // through a run: peak inertial torque alone is I*A*w^2.
        if (mode_ == Mode::sine) {
            const double w = 2.0 * M_PI * traj_frequency_;
            const double tau_peak = inertia_ * traj_amplitude_ * w * w;
            RCLCPP_INFO(get_logger(),
                        "sine A %.3f rad at %.3f Hz: peak inertial torque %.2f Nm, "
                        "peak |v| %.2f rad/s, peak |a| %.1f rad/s^2",
                        traj_amplitude_, traj_frequency_, tau_peak,
                        traj_amplitude_ * w, traj_amplitude_ * w * w);
            if (tau_peak > 0.7 * effort_limit_) {
                RCLCPP_WARN(get_logger(),
                            "peak inertial torque %.2f Nm is over 70%% of the %.2f Nm "
                            "clamp BEFORE gravity and friction. Expect saturation, which "
                            "invalidates these samples for identification.",
                            tau_peak, effort_limit_);
            }
        }

        // ---- safety layer ----------------------------------------------------------
        // Asymmetric because the rig is: measured stops +0.733 and -4.189 rad. q_max is
        // sized to leave one stopping distance; q_min is set by the experiment. Widen
        // q_max to 0.70 for free-swing drops. See docs/notes.md.
        q_min_        = declare_parameter<double>("q_min", -2.20);
        q_max_        = declare_parameter<double>("q_max",  0.45);
        q_soft_margin_     = declare_parameter<double>("q_soft_margin", 0.10);
        q_trip_margin_     = declare_parameter<double>("q_trip_margin", 0.05);
        // Nm per rad/s of EXCESS speed over the stopping envelope, not per rad/s of
        // speed. 12.0 saturates the 6 Nm clamp at 0.5 rad/s of excess.
        barrier_kd_        = declare_parameter<double>("barrier_kd", 12.0);
        // Total rotational inertia at the output, including the reflected rotor.
        // MEASURED 0.24, against 0.1416 from geometry. An underestimate is the UNSAFE
        // direction -- it over-states available deceleration. See docs/notes.md.
        inertia_           = declare_parameter<double>("inertia", 0.24);
        // Sized against the rig, not the motor: a free swing from 120 deg peaks at 8.5.
        vel_limit_         = declare_parameter<double>("vel_limit", 8.0);
        vel_brake_k_       = declare_parameter<double>("vel_brake_k", 3.0);
        vel_trip_factor_   = declare_parameter<double>("vel_trip_factor", 1.5);
        tau_rate_limit_    = declare_parameter<double>("tau_rate_limit", 500.0);
        feedback_timeout_s_ =
            declare_parameter<double>("feedback_timeout_ms", 100.0) / 1000.0;
        safe_ramp_s_       = declare_parameter<double>("safe_ramp_s", 0.25);

        if (q_min_ >= q_max_) {
            RCLCPP_FATAL(get_logger(), "q_min %.3f must be below q_max %.3f", q_min_, q_max_);
            throw std::runtime_error("bad position band");
        }
        // OVER-CENTRE GUARD. The barrier's a_avail ignores gravity, which is conservative
        // only while |q| < pi. Past pi gravity drives the arm outward instead, so refuse
        // a band that reaches there rather than teach the barrier about it.
        constexpr double kPi = 3.14159265358979323846;
        if (q_min_ < -kPi || q_max_ > kPi) {
            RCLCPP_FATAL(get_logger(),
                         "position band [%.3f, %.3f] reaches past +/-pi, where gravity "
                         "stops assisting the stopping barrier and starts opposing it. "
                         "The barrier's a_avail = effort_limit/inertia would then be "
                         "optimistic rather than conservative.", q_min_, q_max_);
            throw std::runtime_error("position band crosses over centre");
        }
        // A margin wider than half the band would leave the taper permanently engaged on
        // both sides, which reads as "the controller is fighting itself" rather than as a
        // misconfiguration, so refuse it here instead.
        if (q_soft_margin_ > 0.5 * (q_max_ - q_min_)) {
            RCLCPP_FATAL(get_logger(), "q_soft_margin %.3f exceeds half the band %.3f",
                         q_soft_margin_, 0.5 * (q_max_ - q_min_));
            throw std::runtime_error("bad soft margin");
        }

        const std::string log_path =
            declare_parameter<std::string>("log_path", "");
        if (!log_path.empty()) {
            log_.open(log_path, std::ios::out | std::ios::trunc);
            if (!log_) {
                RCLCPP_ERROR(get_logger(), "cannot open log '%s'", log_path.c_str());
            } else {
                // Terms logged separately so the feedforward and the PD can be told
                // apart. q_meas is the true angle; q_seen is what the loop sees after
                // delay and quantization. See docs/notes.md for the column rationale.
                log_ << "time,q_des,qd_des,qdd_des,q_ref,q_meas,q_seen,err,"
                        "v_meas,v_filt,"
                        "tau_ff,tau_p,tau_d,tau_coul,tau_barrier,tau_brake,"
                        "tau_cmd,tau_meas,clamped,fb_age_ms,fb_fresh,gated,fault,phase\n";
                log_ << std::fixed << std::setprecision(6);
                RCLCPP_INFO(get_logger(), "logging to %s", log_path.c_str());
            }
        }

        const std::string state_topic =
            declare_parameter<std::string>("state_topic", "/joint_states");
        const std::string effort_topic =
            declare_parameter<std::string>("effort_topic", "/effort_controller/commands");

        pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(effort_topic, 10);
        sub_state_ = create_subscription<sensor_msgs::msg::JointState>(
            state_topic, rclcpp::SensorDataQoS(),
            std::bind(&PendulumNode::on_state, this, std::placeholders::_1));
        sub_des_ = create_subscription<std_msgs::msg::Float64>(
            "/pendulum/q_des", 10,
            [this](const std_msgs::msg::Float64::SharedPtr msg) {
                q_des_ = msg->data;
                RCLCPP_INFO(get_logger(), "target -> %.4f rad (%.2f deg)",
                            q_des_, q_des_ * 180.0 / M_PI);
            });

        sub_estop_ = create_subscription<std_msgs::msg::Bool>(
            "/pendulum/estop", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                if (msg->data) {
                    trip("estop requested on /pendulum/estop");
                } else if (fault_) {
                    // Clearing is allowed, but only if the condition is actually gone.
                    // A latch that cannot be cleared is its own hazard mid-experiment;
                    // one that clears into a live fault is worse.
                    const double age = now().seconds() - last_state_s_;
                    if (!have_state_ || age > feedback_timeout_s_) {
                        RCLCPP_ERROR(get_logger(),
                                     "refusing to clear: feedback is %.0f ms old", age * 1e3);
                    } else if (q_meas_ < q_min_ || q_meas_ > q_max_) {
                        RCLCPP_ERROR(get_logger(),
                                     "refusing to clear: q %.3f is outside [%.3f, %.3f]",
                                     q_meas_, q_min_, q_max_);
                    } else {
                        fault_ = false;
                        RCLCPP_WARN(get_logger(), "fault CLEARED; torque is live again");
                    }
                }
            });

        n_delay_ = static_cast<size_t>(
            std::lround((sim_delay_ms_ / 1000.0) * rate_));
        if (sim_delay_ms_ > 0.0 || enc_lsb_ > 0.0 || vel_noise_ > 0.0) {
            RCLCPP_WARN(get_logger(),
                        "SIM REALISM IS ON: delay %.1f ms (%zu ticks), enc_lsb %.6f rad, "
                        "vel_noise %.4f rad/s. These must be ZERO against real hardware, "
                        "where they are already present.",
                        sim_delay_ms_, n_delay_, enc_lsb_, vel_noise_);
        }

        t0_ = now().seconds();

        timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / rate_),
            std::bind(&PendulumNode::tick, this));

        RCLCPP_INFO(get_logger(),
                    "pendulum_node [mode %s]: kp %.1f kd %.2f mgr %.3f Nm "
                    "clamp +/-%.2f Nm at %.0f Hz\n"
                    "  set the target with:\n"
                    "    ros2 topic pub -1 /pendulum/q_des std_msgs/msg/Float64 \"{data: 0.5}\"",
                    mode_str_.c_str(), kp_, kd_, mgr_, effort_limit_, rate_);
    }

    ~PendulumNode() override
    {
        if (log_) {log_.flush(); log_.close();}
    }

    // Before rclcpp::shutdown(), and repeated: a single exit-time message is not reliable.
    void safe_stop()
    {
        if (!pub_) {return;}
        std_msgs::msg::Float64MultiArray msg;
        msg.data = {0.0};
        for (int i = 0; i < 5; ++i) {
            pub_->publish(msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        RCLCPP_INFO(get_logger(),
                    "safe_stop: commanded zero torque.\n"
                    "  REMINDER: deactivate the controller BEFORE killing the node --\n"
                    "  ForwardCommandController holds its last command, so a node that\n"
                    "  dies without this leaves the motor driving whatever it sent last.");
    }

private:
    void trip(const std::string & why)
    {
        if (fault_) {return;}            // first cause wins; later ones are consequences
        fault_ = true;
        RCLCPP_ERROR(get_logger(),
                     "*** FAULT LATCHED: %s *** ramping torque to zero over %.2f s. "
                     "Clear with: ros2 topic pub -1 /pendulum/estop std_msgs/msg/Bool "
                     "\"{data: false}\"", why.c_str(), safe_ramp_s_);
    }

    // Fills q_des_, qd_des and qdd_des for the active mode. Returns false for the
    // open-loop modes (torque, idle), which bypass the control law entirely.
    bool trajectory(double t, double & qd_des, double & qdd_des)
    {
        qd_des = 0.0;
        qdd_des = 0.0;
        if (mode_ == Mode::hold) {return true;}          // q_des_ comes from the topic
        if (mode_ == Mode::torque || mode_ == Mode::idle) {return false;}

        // --- phase machine ------------------------------------------------------
        // waiting: the effort command seeds to ZERO on claim, so the motor must see a
        // deliberate zero before any trajectory.
        if (phase_ == Phase::waiting) {
            if (t < start_delay_) {q_des_ = q_start_; return true;}
            phase_ = Phase::approach;
            t_phase_ = t;
            RCLCPP_INFO(get_logger(), "approaching center %.4f rad over %.1f s",
                        traj_center_, approach_time_);
        }

        // approach: smoothstep to traj_center, continuous to second order.
        if (phase_ == Phase::approach) {
            const double te = t - t_phase_;
            if (approach_time_ > 0.0 && te < approach_time_) {
                const double x = te / approach_time_;
                const double d = traj_center_ - q_start_;
                q_des_  = q_start_ + d * smoothstep(x);
                qd_des  = d * smoothstep_d(x) / approach_time_;
                qdd_des = d * smoothstep_dd(x) / (approach_time_ * approach_time_);
                return true;
            }
            phase_ = Phase::run;
            t_phase_ = t;
            RCLCPP_INFO(get_logger(), "*** TRAJECTORY RUNNING *** %s, %.1f s",
                        mode_str_.c_str(), traj_duration_);
        }

        if (phase_ == Phase::done) {
            q_des_ = traj_center_;
            return true;
        }

        const double te = t - t_phase_;
        if (traj_duration_ > 0.0 && te >= traj_duration_) {
            phase_ = Phase::done;
            q_des_ = traj_center_;
            RCLCPP_INFO(get_logger(),
                        "*** TRAJECTORY COMPLETE *** holding center; the run is over, "
                        "stop the node when ready");
            return true;
        }

        // --- envelope: ramp in, flat, ramp out ----------------------------------
        double env = 1.0, env_d = 0.0, env_dd = 0.0;
        if (traj_ramp_ > 0.0) {
            if (te < traj_ramp_) {
                const double x = te / traj_ramp_;
                env    = smoothstep(x);
                env_d  = smoothstep_d(x) / traj_ramp_;
                env_dd = smoothstep_dd(x) / (traj_ramp_ * traj_ramp_);
            } else if (traj_duration_ > 0.0 && te > traj_duration_ - traj_ramp_) {
                // Mirror image: x counts DOWN, so the chain rule flips the sign of the
                // first derivative but not the second.
                const double x = (traj_duration_ - te) / traj_ramp_;
                env    = smoothstep(x);
                env_d  = -smoothstep_d(x) / traj_ramp_;
                env_dd = smoothstep_dd(x) / (traj_ramp_ * traj_ramp_);
            }
        }

        // --- phase and instantaneous frequency ----------------------------------
        double phi, w, w_dot = 0.0;
        if (mode_ == Mode::chirp) {
            const double span = (traj_duration_ > 0.0) ? traj_duration_ : 1.0;
            const double k = (chirp_f1_ - chirp_f0_) / span;      // Hz per second
            phi   = 2.0 * M_PI * (chirp_f0_ * te + 0.5 * k * te * te);
            w     = 2.0 * M_PI * (chirp_f0_ + k * te);
            w_dot = 2.0 * M_PI * k;
        } else {
            w   = 2.0 * M_PI * traj_frequency_;
            phi = w * te;
        }

        const double sn = std::sin(phi), cs = std::cos(phi);
        const double A = traj_amplitude_;
        q_des_  = traj_center_ + A * env * sn;
        qd_des  = A * (env_d * sn + env * w * cs);
        qdd_des = A * (env_dd * sn + 2.0 * env_d * w * cs
                       - env * w * w * sn + env * w_dot * cs);
        return true;
    }

    void on_state(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        for (size_t i = 0; i < msg->name.size(); ++i) {
            if (msg->name[i] != joint_) {continue;}
            if (i < msg->position.size() && std::isfinite(msg->position[i])) {
                q_meas_ = msg->position[i];
                if (!have_state_) {
                    // Where the arm actually is when the loop wakes up. Trajectory modes
                    // approach traj_center FROM here, so a nonzero resting angle (or an
                    // uncalibrated offset) produces a smooth move rather than a lurch.
                    q_start_ = q_meas_;
                    q_ref_   = q_meas_;
                }
                have_state_ = true;
            }
            if (i < msg->velocity.size() && std::isfinite(msg->velocity[i])) {
                v_raw_ = msg->velocity[i];
            }
            // Commanded beside delivered -- the pair is what resolves apparent torque loss.
            if (i < msg->effort.size() && std::isfinite(msg->effort[i])) {
                tau_meas_ = msg->effort[i];
            }
            // Age is measured from ARRIVAL, not from the message stamp: the stamp is
            // written by the broadcaster, so a stamp-based age would miss exactly the
            // failure this is here to catch, which is the broadcaster going quiet.
            last_state_s_ = now().seconds();
            if (q_meas_ != prev_q_ || v_raw_ != prev_v_) {
                prev_q_ = q_meas_;
                prev_v_ = v_raw_;
                ++fresh_seq_;
            }
            return;
        }
    }

    void tick()
    {
        if (!have_state_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "waiting for '%s' on the state topic", joint_.c_str());
            return;
        }
        const double dt = 1.0 / rate_;
        const double t_now = now().seconds() - t0_;

        // ---- safety checks, before any control arithmetic --------------------------
        const double fb_age = now().seconds() - last_state_s_;
        if (feedback_timeout_s_ > 0.0 && fb_age > feedback_timeout_s_) {
            trip("feedback stale (" + std::to_string(static_cast<int>(fb_age * 1e3)) +
                 " ms old)");
        }
        // Outside the band by q_trip_margin: the taper legitimately parks the arm at q_max.
        if (q_meas_ < q_min_ - q_trip_margin_ || q_meas_ > q_max_ + q_trip_margin_) {
            trip("position " + std::to_string(q_meas_) + " rad left the band");
        }
        if (vel_limit_ > 0.0 && std::abs(v_raw_) > vel_limit_ * vel_trip_factor_) {
            trip("velocity " + std::to_string(v_raw_) + " rad/s over trip threshold");
        }
        const bool fb_fresh = (fresh_seq_ != last_fresh_seq_);
        last_fresh_seq_ = fresh_seq_;

        // ---- what the loop is allowed to see ---------------------------------------
        // Delay, quantize, then add velocity noise. All three default to zero, which
        // reduces to using the state directly.
        fb_.emplace_back(q_meas_, v_raw_);
        while (fb_.size() > n_delay_ + 1) {fb_.pop_front();}
        const double q_true = fb_.front().first;
        const double v_true = fb_.front().second;

        const double q_seen = (enc_lsb_ > 0.0)
            ? std::round(q_true / enc_lsb_) * enc_lsb_
            : q_true;
        const double v_seen = (vel_noise_ > 0.0)
            ? v_true + noise_(rng_) * vel_noise_
            : v_true;

        // ---- trajectory ------------------------------------------------------------
        double qd_des = 0.0, qdd_des = 0.0;
        const bool closed_loop = trajectory(t_now, qd_des, qdd_des);

        // The slew limiter only applies in hold mode. Every trajectory mode is already
        // continuous to second order by construction, and slewing it would both lag it
        // and corrupt the analytic qd/qdd the identification depends on.
        if (mode_ == Mode::hold && slew_ > 0.0) {
            const double step = slew_ * dt;
            const double gap  = q_des_ - q_ref_;
            if (std::abs(gap) <= step) {
                q_ref_ = q_des_;
            } else {
                q_ref_ += (gap > 0.0 ? step : -step);
                qd_des = (gap > 0.0 ? slew_ : -slew_);
            }
        } else {
            q_ref_ = q_des_;
        }

        const double a = dt / (vel_tau_ + dt);
        vel_filt_ += a * (v_seen - vel_filt_);

        // Split into named terms for the log; the sum is unchanged.
        //
        // q_ref_, NOT q_des_ -- q_ref_ is the target after the slew limiter. Reading
        // q_des_ here made the limiter dead code and every new target arrive as a step.
        //
        // Gravity is fed forward at the reference, not the measurement. See docs/notes.md.
        // double tau = mgr_ * std::sin(q_seen);           // the measured-angle variant
        const double tau_ff = mgr_ * std::sin(q_ref_);
        const double tau_p  = kp_ * (q_ref_ - q_seen);      // position term
        const double tau_d  = kd_ * (qd_des - vel_filt_);   // damping term
        const double tau_coul =
            (std::abs(qd_des) > coulomb_eps_ && coulomb_ > 0.0)
                ? coulomb_ * (qd_des > 0.0 ? 1.0 : -1.0)
                : 0.0;
        // ---- safety layer: stopping-distance barrier -------------------------------
        // DERIVED, not tuned: v_allow = sqrt(2 * a_avail * distance_remaining), with
        // a_avail = clamp / I. Below the envelope the barrier does nothing. A fixed
        // margin was tried first and cannot work -- see docs/notes.md.
        const double soft_hi = q_max_ - q_soft_margin_;
        const double soft_lo = q_min_ + q_soft_margin_;
        const double a_avail = effort_limit_ / std::max(1e-6, inertia_);
        const double v_allow_hi = std::sqrt(2.0 * a_avail * std::max(0.0, soft_hi - q_seen));
        const double v_allow_lo = std::sqrt(2.0 * a_avail * std::max(0.0, q_seen - soft_lo));

        double tau_barrier = 0.0;
        if (v_seen > v_allow_hi) {
            tau_barrier = -barrier_kd_ * (v_seen - v_allow_hi);
        } else if (-v_seen > v_allow_lo) {
            tau_barrier = +barrier_kd_ * (-v_seen - v_allow_lo);
        }

        double tau_brake = 0.0;
        if (vel_limit_ > 0.0 && std::abs(v_seen) > vel_limit_) {
            tau_brake = -vel_brake_k_ * (std::abs(v_seen) - vel_limit_)
                        * (v_seen > 0.0 ? 1.0 : -1.0);
        }

        // Outside the soft band the controller progressively loses permission to push
        // further out; without this the barrier just loses a tug of war with kp.
        //
        // The taper must be CONTINUOUS (an on/off gate chatters) and applied AFTER the
        // clamp (before it, the clamp swallows the scaling). Both were learned by
        // getting them wrong -- see docs/notes.md.
        double tau_ctrl = tau_ff + tau_p + tau_d + tau_coul;

        if (!closed_loop) {
            // OPEN LOOP. Nothing here reads measured state, which is the entire point:
            // a breakaway measurement must not have a controller reacting to the very
            // motion it is trying to detect.
            if (mode_ == Mode::idle) {
                tau_ctrl = 0.0;
            } else {
                const double sign = (torque_hold_ >= 0.0) ? 1.0 : -1.0;
                const double mag = std::min(
                    std::abs(torque_hold_),
                    torque_rate_ * std::max(0.0, t_now - start_delay_));
                tau_ctrl = sign * mag;
                // Breakaway (static) friction, 1.85-2.7x the sliding value. On vel_filt_,
                // NOT v_seen: the raw velocity noise floor would fire on the first tick.
                if (!breakaway_seen_ && std::abs(vel_filt_) > breakaway_vel_ && mag > 1e-6) {
                    breakaway_seen_ = true;
                    RCLCPP_WARN(get_logger(),
                                "*** BREAKAWAY at %.4f Nm *** (q %.4f rad). Static "
                                "friction = this minus the gravity term mgr*sin(q) = "
                                "%.4f Nm", tau_ctrl, q_seen,
                                std::abs(tau_ctrl) - std::abs(mgr_ * std::sin(q_seen)));
                }
            }
        }

        tau_ctrl = std::max(-effort_limit_, std::min(effort_limit_, tau_ctrl));

        // The envelope handles the moving case; this taper stops a standing arm creeping.
        double out_scale = 1.0;
        if (q_seen > soft_hi && tau_ctrl > 0.0) {
            out_scale = 1.0 - (q_seen - soft_hi) / q_soft_margin_;
        } else if (q_seen < soft_lo && tau_ctrl < 0.0) {
            out_scale = 1.0 - (soft_lo - q_seen) / q_soft_margin_;
        }
        out_scale = std::max(0.0, std::min(1.0, out_scale));
        const bool gated = (out_scale < 1.0);
        tau_ctrl *= out_scale;

        const double tau_raw = tau_ctrl + tau_barrier + tau_brake;
        double tau = std::max(-effort_limit_, std::min(effort_limit_, tau_raw));

        // ---- fault override, then the rate limit, both LAST -------------------------
        // The rate limit must apply to whatever is finally published, fault ramp
        // included, or a trip would itself be a torque discontinuity.
        if (fault_) {
            const double step = (safe_ramp_s_ > 0.0)
                ? effort_limit_ * dt / safe_ramp_s_
                : effort_limit_;
            tau = (tau_last_ > 0.0) ? std::max(0.0, tau_last_ - step)
                                    : std::min(0.0, tau_last_ + step);
        }
        if (tau_rate_limit_ > 0.0 && have_tau_last_) {
            const double max_step = tau_rate_limit_ * dt;
            tau = std::max(tau_last_ - max_step, std::min(tau_last_ + max_step, tau));
        }

        if (!std::isfinite(tau)) {
            // Publishing nothing leaves the forward controller holding its last command,
            // which is strictly safer than sending a zero (= limp).
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                                  "non-finite torque; holding last command");
            return;
        }

        tau_last_ = tau;
        have_tau_last_ = true;

        std_msgs::msg::Float64MultiArray msg;
        msg.data = {tau};
        pub_->publish(msg);

        if (log_) {
            log_ << t_now << ','
                 << q_des_ << ',' << qd_des << ',' << qdd_des << ','
                 << q_ref_ << ',' << q_meas_ << ',' << q_seen << ','
                 << (q_ref_ - q_seen) << ','
                 << v_seen << ',' << vel_filt_ << ','
                 << tau_ff << ',' << tau_p << ',' << tau_d << ',' << tau_coul << ','
                 << tau_barrier << ',' << tau_brake << ','
                 << tau << ',' << tau_meas_ << ','
                 << ((std::abs(std::abs(tau) - effort_limit_) < 1e-9) ? 1 : 0) << ','
                 << (fb_age * 1e3) << ',' << (fb_fresh ? 1 : 0) << ','
                 << (gated ? 1 : 0) << ',' << (fault_ ? 1 : 0) << ','
                 << static_cast<int>(phase_) << '\n';
            if (++since_flush_ >= 200) {log_.flush(); since_flush_ = 0;}
        }

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                             "q %+7.2f deg -> ref %+7.2f deg (target %+7.2f) | err %+6.2f deg"
                             " | tau %+6.3f Nm%s",
                             q_seen * 180.0 / M_PI, q_ref_ * 180.0 / M_PI,
                             q_des_ * 180.0 / M_PI,
                             (q_ref_ - q_seen) * 180.0 / M_PI, tau,
                             (std::abs(std::abs(tau) - effort_limit_) < 1e-9)
                                 ? "  *** AT CLAMP ***" : "");

        if (tau_barrier != 0.0 || tau_brake != 0.0 || gated) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 500,
                                 "SAFETY ACTIVE: barrier %+.3f Nm, brake %+.3f Nm, "
                                 "control x%.2f (q %+.3f, v %+.3f) -- these samples are "
                                 "NOT valid for identification", tau_barrier, tau_brake,
                                 out_scale, q_seen, v_seen);
        }
    }

    std::string joint_;
    double kp_{}, kd_{}, mgr_{}, coulomb_{}, coulomb_eps_{}, vel_tau_{}, effort_limit_{};
    double rate_{}, q_des_{}, slew_{};
    double sim_delay_ms_{}, enc_lsb_{}, vel_noise_{};
    double breakaway_vel_{};
    Mode mode_{Mode::hold};
    Phase phase_{Phase::waiting};
    std::string mode_str_;
    double traj_amplitude_{}, traj_frequency_{}, traj_center_{};
    double traj_duration_{}, traj_ramp_{}, approach_time_{}, start_delay_{};
    double chirp_f0_{}, chirp_f1_{}, torque_rate_{}, torque_hold_{};
    double t_phase_{0.0}, q_start_{0.0};
    bool breakaway_seen_{false};
    double q_min_{}, q_max_{}, q_soft_margin_{}, q_trip_margin_{};
    double barrier_kd_{}, inertia_{};
    double vel_limit_{}, vel_brake_k_{}, vel_trip_factor_{};
    double tau_rate_limit_{}, feedback_timeout_s_{}, safe_ramp_s_{};
    double tau_last_{0.0};
    bool have_tau_last_{false};
    bool fault_{false};
    double last_state_s_{0.0};
    double prev_q_{std::numeric_limits<double>::quiet_NaN()};
    double prev_v_{std::numeric_limits<double>::quiet_NaN()};
    uint64_t fresh_seq_{0}, last_fresh_seq_{0};
    double q_ref_{0.0}, q_meas_{0.0}, v_raw_{0.0}, vel_filt_{0.0};
    size_t n_delay_{0};
    std::deque<std::pair<double, double>> fb_;
    std::mt19937 rng_{1};
    std::ofstream log_;
    int since_flush_{0};
    double t0_{0.0};
    double tau_meas_{0.0};
    std::normal_distribution<double> noise_{0.0, 1.0};
    bool have_state_{false};

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_state_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_des_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_estop_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    {
        // Scoped so safe_stop() runs while the context is still valid. Publishing from
        // the destructor would be too late: shutdown() invalidates the context first.
        auto node = std::make_shared<PendulumNode>();
        rclcpp::spin(node);
        node->safe_stop();
    }
    rclcpp::shutdown();
    return 0;
}
