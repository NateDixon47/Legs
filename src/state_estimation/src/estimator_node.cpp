#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "state_estimation/attitude_filter.hpp"

namespace {
constexpr double kRadToDeg = 180.0 / M_PI;
}  // namespace

// Attitude estimation node: an adapter around estimation::StateEstimator.
//
// The filter does the maths and knows nothing about ROS. This node does everything the
// filter deliberately refuses to: message conversion, the clock, parameters, and the
// CSV. Nothing is published yet -- the deliverable for now is a measured error, and
// wiring the estimate into the control loop before that number exists means debugging
// the controller and the estimator at the same time.
//
// Ground truth rides inside the same message: msg.orientation is the MJCF framequat of
// the IMU site. It goes in the log for scoring and must NEVER reach the filter.
class EstimatorNode : public rclcpp::Node {
    public:
        EstimatorNode()
            : Node("estimator_node"),
              state_estimator_(declare_parameter<double>("Kp", 1.0),
                               declare_parameter<double>("Ki", 0.05),
                               declare_parameter<double>("accel_gate", 2.0)) {
            imu_subscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
                "/imu_sensor_broadcaster/imu", 10,
                std::bind(&EstimatorNode::imu_callback, this, std::placeholders::_1));

            log_file_.open("attitude_log.csv");
            log_file_ << "time," << "roll_est_deg," << "pitch_est_deg,"
                      << "roll_true_deg," << "pitch_true_deg,"
                      << "bias_x," << "bias_y," << "bias_z\n";
            log_file_ << std::fixed << std::setprecision(6);
        }

        ~EstimatorNode() {
            log_file_.close();
        }

    private:
        // Roll/pitch from a quaternion, read off the gravity direction rather than from
        // Euler angles. Used for the GROUND TRUTH column so it is extracted exactly the
        // way StateEstimator::rollPitch() extracts the estimate -- compare two different
        // conventions and the mismatch shows up as an error no tuning will remove.
        static Eigen::Vector2d rollPitchFromQuat(const Eigen::Quaterniond &q) {
            const Eigen::Vector3d g_b = q.conjugate() * Eigen::Vector3d::UnitZ();
            const double roll  = std::atan2(g_b.y(), g_b.z());
            const double pitch = -std::asin(std::clamp(g_b.x(), -1.0, 1.0));
            return Eigen::Vector2d(roll, pitch);
        }

        void imu_callback(const sensor_msgs::msg::Imu &msg) {
            // Adapter work: ROS types in, Eigen out.
            const Eigen::Vector3d gyro(msg.angular_velocity.x,
                                       msg.angular_velocity.y,
                                       msg.angular_velocity.z);
            const Eigen::Vector3d accel(msg.linear_acceleration.x,
                                        msg.linear_acceleration.y,
                                        msg.linear_acceleration.z);
            const double stamp = rclcpp::Time(msg.header.stamp).seconds();

            // First message, or still waiting for a usable accelerometer reading. There
            // is no previous stamp yet, so no dt and nothing to update. A failed attempt
            // leaves the filter uninitialised so the next message retries.
            if (!state_estimator_.initialized()) {
                if (!state_estimator_.initialize(accel)) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                        "accelerometer has no usable direction (|a| = %.3f); "
                        "waiting to initialise", accel.norm());
                }
                prev_stamp_ = stamp;
                return;
            }

            const double dt = stamp - prev_stamp_;

            // Stored UNCONDITIONALLY, which is what makes a sim reset self-healing: time
            // jumps backwards, one negative dt is discarded, and because the earlier
            // stamp is now stored the next sample is positive again. Store only on
            // success and we would compare against a future stamp forever, rejecting
            // every message from then on.
            prev_stamp_ = stamp;

            if (dt <= 0.0) {
                // Worth saying out loud: a filter silently doing nothing looks exactly
                // like a filter that is broken.
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                    "ignoring sample with dt = %.6f s", dt);
                return;
            }

            state_estimator_.update(gyro, accel, dt);

            const Eigen::Vector2d est = state_estimator_.rollPitch();
            const Eigen::Vector2d truth = rollPitchFromQuat(
                Eigen::Quaterniond(msg.orientation.w, msg.orientation.x,
                                   msg.orientation.y, msg.orientation.z));
            const Eigen::Vector3d bias = state_estimator_.bias();

            log_file_ << stamp << ","
                      << est.x()   * kRadToDeg << "," << est.y()   * kRadToDeg << ","
                      << truth.x() * kRadToDeg << "," << truth.y() * kRadToDeg << ","
                      << bias.x() << "," << bias.y() << "," << bias.z() << "\n";
        }

        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;
        estimation::StateEstimator state_estimator_;

        // Only meaningful once state_estimator_.initialized() is true, which is the one
        // flag gating every path that reads it.
        double prev_stamp_ = 0.0;

        std::ofstream log_file_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EstimatorNode>());
    rclcpp::shutdown();
    return 0;
}
