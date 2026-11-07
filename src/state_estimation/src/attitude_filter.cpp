#include "state_estimation/attitude_filter.hpp"

#include <algorithm>
#include <cmath>

namespace estimation {

namespace {

// MuJoCo's default gravity magnitude; the gate below is measured against it.
constexpr double kGravity = 9.81;

// Gravity direction expressed in the body frame, g_b = R' * ez. This is what the
// accelerometer measures (once normalised) whenever the robot is not accelerating, and
// it is the quantity the filter drives into agreement.
Eigen::Vector3d gravityInBody(const Eigen::Quaterniond &q) {
    return q.conjugate() * Eigen::Vector3d::UnitZ();
}

}  // namespace

StateEstimator::StateEstimator(double Kp, double Ki, double accel_gate)
    : Kp_(Kp), Ki_(Ki), accel_gate_(accel_gate) {}

bool StateEstimator::initialize(const Eigen::Vector3d &accel) {
    const double norm = accel.norm();
    if (norm < 1e-6) {
        return false;   // no usable direction; leave the filter uninitialised
    }

    // We want an attitude whose predicted gravity direction already matches the measured
    // one: R' * ez = g_meas, equivalently R * g_meas = ez. FromTwoVectors returns the
    // shortest rotation carrying its first argument to its second, which is the tilt
    // alone and leaves yaw at zero -- the only honest choice, as nothing observes yaw.
    const Eigen::Vector3d g_meas = accel / norm;
    orientation_ = Eigen::Quaterniond::FromTwoVectors(g_meas, Eigen::Vector3d::UnitZ());
    orientation_.normalize();

    bias_.setZero();
    initialized_ = true;
    return true;
}

void StateEstimator::update(const Eigen::Vector3d &gyro, const Eigen::Vector3d &accel, double dt) {
    if (!initialized_ || dt <= 0.0) {
        return;
    }

    // --- correction term ------------------------------------------------------
    // e stays zero whenever the accelerometer is not believable, which degenerates the
    // step below into pure gyro integration. That is exactly the right behaviour during
    // a foot impact, when the accelerometer reports the impact rather than gravity.
    Eigen::Vector3d e = Eigen::Vector3d::Zero();
    const double a_norm = accel.norm();
    if (a_norm > 1e-6 && std::abs(a_norm - kGravity) < accel_gate_) {
        const Eigen::Vector3d g_meas = accel / a_norm;
        const Eigen::Vector3d g_pred = gravityInBody(orientation_);

        // MEASURED cross PREDICTED. The order is not arbitrary: this is the body-frame
        // rotation that carries g_pred towards g_meas. Reversed, the filter drives the
        // error the wrong way and diverges. The magnitude is sin(angle), so for small
        // errors e behaves like the tilt error itself.
        e = g_meas.cross(g_pred);
    }

    // --- corrected rate -------------------------------------------------------
    // The proportional term fixes the attitude now; the bias integrator at the bottom
    // removes the cause, so the same error stops recurring.
    const Eigen::Vector3d omega = gyro - bias_ + Kp_ * e;

    // --- integrate the attitude -----------------------------------------------
    // Multiplicative, not additive: a rotation is not a vector, so the update composes
    // instead of adding. Right-multiplication is what a BODY-frame rate requires, and
    // body frame is what MuJoCo's gyro reports in.
    const Eigen::Vector3d dtheta = omega * dt;
    const double angle = dtheta.norm();
    if (angle > 1e-12) {
        orientation_ = orientation_ * Eigen::Quaterniond(Eigen::AngleAxisd(angle, dtheta / angle));
        orientation_.normalize();   // integration walks the quaternion off unit length
    }

    // --- learn the gyro bias --------------------------------------------------
    // Moves only while e is non-zero, so a gated-out sample teaches it nothing.
    bias_ -= Ki_ * e * dt;
}

Eigen::Vector2d StateEstimator::rollPitch() const {
    // Read off the gravity direction rather than from Euler angles of R, so the result
    // cannot be contaminated by the unobservable yaw:
    //   g_b = ( -sin(pitch),  sin(roll)cos(pitch),  cos(roll)cos(pitch) )
    const Eigen::Vector3d g_b = gravityInBody(orientation_);
    const double roll  = std::atan2(g_b.y(), g_b.z());
    const double pitch = -std::asin(std::clamp(g_b.x(), -1.0, 1.0));
    return Eigen::Vector2d(roll, pitch);
}

}  // namespace estimation
