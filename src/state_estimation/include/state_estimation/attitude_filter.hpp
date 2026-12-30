#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace estimation {

// Attitude estimator: a complementary filter over an IMU's gyro and accelerometer.
//
// The gyro is integrated to advance the attitude; the accelerometer supplies an absolute
// gravity direction that corrects the drift. A gyro bias is estimated alongside, since a
// constant offset is what makes pure integration unusable (0.01 rad/s is 36 deg/minute).
//
// YAW IS NOT OBSERVABLE from this sensor set: the correction is a cross product of two
// gravity directions, so it has no component about the vertical. Yaw drifts without bound
// by construction. Callers must depend on roll and pitch only.
//
// Holds no clock and no ROS types, so it can be replayed over logged IMU samples.
class StateEstimator {
    public:
        // Kp pulls the attitude toward the accelerometer, Ki learns the gyro bias; both
        // are in rad/s per unit of error. accel_gate is a band in m/s^2 around gravity's
        // magnitude, outside which the accelerometer is ignored -- during a foot impact
        // it is measuring the impact, not gravity. Starting points: 1.0, 0.05, 2.0.
        StateEstimator(double Kp, double Ki, double accel_gate);

        // Sets the attitude to the rotation taking ez to the measured gravity direction,
        // with yaw zero. Starting from identity leaves a convergence transient that is
        // easily mistaken for a tuning problem. False if accel has no usable direction.
        bool initialize(const Eigen::Vector3d &accel);

        // One filter step. Does nothing unless initialize() has succeeded, and nothing
        // for dt <= 0: two messages can share a stamp, and sim time jumps backwards when
        // the MuJoCo reset service fires. A negative dt would integrate both the attitude
        // and the bias the wrong way.
        void update(const Eigen::Vector3d &gyro, const Eigen::Vector3d &accel, double dt);

        // --- results ---------------------------------------------------------------
        bool initialized() const { return initialized_; }

        // Body -> world, the same convention as RobotState::base_pose.
        Eigen::Matrix3d rotation() const { return orientation_.toRotationMatrix(); }
        const Eigen::Quaterniond &orientation() const { return orientation_; }

        // Estimated gyro bias, body frame. Worth logging: its convergence is one of the
        // two things that tell you whether the filter is working.
        const Eigen::Vector3d &bias() const { return bias_; }

        // (roll, pitch) in radians. Derived from the attitude on each call rather than
        // stored, so there is exactly one source of truth. Yaw is deliberately absent;
        // see the class comment.
        Eigen::Vector2d rollPitch() const;

    private:
        // configuration
        double Kp_;
        double Ki_;
        double accel_gate_;

        // state
        Eigen::Quaterniond orientation_ = Eigen::Quaterniond::Identity();
        Eigen::Vector3d bias_ = Eigen::Vector3d::Zero();
        bool initialized_ = false;

};

}  // namespace estimation
