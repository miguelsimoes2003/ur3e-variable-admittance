// =============================================================================
// ur_kinematics.h -- UR3e Denavit-Hartenberg model and geometric Jacobian
//
// Used by control_utils::dls_joint_velocities() to turn the flange twist
// produced by the admittance controller into joint velocities for speedJ().
// The Jacobian ends at the tool FLANGE (no TCP offset); the tool offset is
// handled separately in control_utils::tcp_twist_to_flange().
// =============================================================================
#pragma once

#include <vector>
#include <Eigen/Dense>

namespace ur_kinematics {

// Standard DH parameters of the UR3e (Universal Robots nominal values) [m].
// alpha = {pi/2, 0, 0, pi/2, -pi/2, 0}, a1 = a4 = a5 = a6 = 0, d2 = d3 = 0.
extern const double d1, a2, a3, d4, d5, d6;

/// Homogeneous transform of one link with standard DH convention:
/// T = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha).
/// @param theta joint angle [rad]
/// @param d     link offset [m]
/// @param a     link length [m]
/// @param alpha link twist [rad]
Eigen::Matrix4d dh_matrix(double theta, double d, double a, double alpha);

/// 6x6 geometric Jacobian of the UR3e at the tool flange.
/// Maps joint velocities to the flange twist [v; w], both expressed in the
/// robot BASE frame:  [v; w] = J(q) * qd.
/// Column i = [z_{i-1} x (p_6 - p_{i-1}); z_{i-1}] (all joints revolute).
/// @param q joint angles [rad] (6 elements, as returned by getActualQ())
Eigen::Matrix<double, 6, 6> calculateJacobianUR(const std::vector<double>& q);

}  // namespace ur_kinematics
