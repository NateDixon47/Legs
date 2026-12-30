#pragma once

#include <Eigen/Dense>
#include <array>
#include <vector>
#include <cmath>

// Returns {a0, a1, a2, a3} for the cubic q(t) = a0 + a1 t + a2 t^2 + a3 t^3
// satisfying q(0)=q0, q'(0)=v0, q(T)=qf, q'(T)=vf.
inline std::array<Eigen::Vector3d, 4> cubic_coeffs(
    const Eigen::Vector3d& q0, const Eigen::Vector3d& v0,
    const Eigen::Vector3d& qf, const Eigen::Vector3d& vf, double T) {
    Eigen::Vector3d a0 = q0;
    Eigen::Vector3d a1 = v0;
    Eigen::Vector3d a2 = (3 * (qf - q0) - (2 * v0 + vf) * T) / (T * T);
    Eigen::Vector3d a3 = (-2 * (qf - q0) + (v0 + vf) * T) / (T * T * T);
    return {a0, a1, a2, a3};
}

inline std::array<Eigen::Vector3d, 3> evaluate_q(double t,
    const Eigen::Vector3d& a0, const Eigen::Vector3d& a1,
    const Eigen::Vector3d& a2, const Eigen::Vector3d& a3) {
    Eigen::Vector3d q = a0 + a1 * t + a2 * t * t + a3 * t * t * t;
    Eigen::Vector3d q_dot = a1 + 2*a2*t + 3*a3*t*t;
    Eigen::Vector3d q_ddot = 2*a2 + 6*a3*t;
    return {q, q_dot, q_ddot};
}

