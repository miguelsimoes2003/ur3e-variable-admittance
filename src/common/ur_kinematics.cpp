// =============================================================================
// ur_kinematics.cpp -- UR3e DH model and flange Jacobian (see ur_kinematics.h)
// =============================================================================
#define _USE_MATH_DEFINES
#include "ur_kinematics.h"

#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace ur_kinematics {

// UR3e nominal DH parameters [m] (Universal Robots, "DH parameters for
// calculations of kinematics and dynamics"). The robot's own calibration
// differs slightly; for velocity-level control this is not significant.
const double d1 = 0.15185;
const double a2 = -0.24355;
const double a3 = -0.2132;
const double d4 = 0.13105;
const double d5 = 0.08535;
const double d6 = 0.0921;

Eigen::Matrix4d dh_matrix(double theta, double d, double a, double alpha) {
    Eigen::Matrix4d T;
    T << cos(theta), -sin(theta) * cos(alpha),  sin(theta) * sin(alpha), a * cos(theta),
         sin(theta),  cos(theta) * cos(alpha), -cos(theta) * sin(alpha), a * sin(theta),
         0,           sin(alpha),               cos(alpha),               d,
         0,           0,                        0,                        1;
    return T;
}

Eigen::Matrix<double, 6, 6> calculateJacobianUR(const std::vector<double>& q) {
    // Forward kinematics, accumulating base -> frame i.
    Eigen::Matrix4d T01 = dh_matrix(q[0], d1, 0, M_PI / 2);
    Eigen::Matrix4d T02 = T01 * dh_matrix(q[1], 0, a2, 0);
    Eigen::Matrix4d T03 = T02 * dh_matrix(q[2], 0, a3, 0);
    Eigen::Matrix4d T04 = T03 * dh_matrix(q[3], d4, 0, M_PI / 2);
    Eigen::Matrix4d T05 = T04 * dh_matrix(q[4], d5, 0, -M_PI / 2);
    Eigen::Matrix4d T06 = T05 * dh_matrix(q[5], d6, 0, 0);

    // Joint axes z_i and origins p_i in the base frame.
    Eigen::Vector3d z0(0, 0, 1);                    Eigen::Vector3d p0(0, 0, 0);
    Eigen::Vector3d z1 = T01.block<3, 1>(0, 2);     Eigen::Vector3d p1 = T01.block<3, 1>(0, 3);
    Eigen::Vector3d z2 = T02.block<3, 1>(0, 2);     Eigen::Vector3d p2 = T02.block<3, 1>(0, 3);
    Eigen::Vector3d z3 = T03.block<3, 1>(0, 2);     Eigen::Vector3d p3 = T03.block<3, 1>(0, 3);
    Eigen::Vector3d z4 = T04.block<3, 1>(0, 2);     Eigen::Vector3d p4 = T04.block<3, 1>(0, 3);
    Eigen::Vector3d z5 = T05.block<3, 1>(0, 2);     Eigen::Vector3d p5 = T05.block<3, 1>(0, 3);
    Eigen::Vector3d p6 = T06.block<3, 1>(0, 3);    // flange origin

    // Revolute joints: linear part z x (p6 - p), angular part z.
    Eigen::Matrix<double, 6, 6> J;
    J.col(0) << z0.cross(p6 - p0), z0;
    J.col(1) << z1.cross(p6 - p1), z1;
    J.col(2) << z2.cross(p6 - p2), z2;
    J.col(3) << z3.cross(p6 - p3), z3;
    J.col(4) << z4.cross(p6 - p4), z4;
    J.col(5) << z5.cross(p6 - p5), z5;

    return J;
}

}  // namespace ur_kinematics
