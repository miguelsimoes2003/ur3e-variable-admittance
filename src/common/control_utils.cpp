// =============================================================================
// control_utils.cpp -- Implementation of the shared control-loop blocks.
// See include/control_utils.h for the documentation of each function.
//
// IMPORTANT: these bodies are the original inline code moved verbatim (only
// renamed variables). Do not "simplify" expressions here (e.g. reorder
// products, merge the inverse into a solve): that changes rounding and the
// refactor equivalence test in tests/ would no longer hold. If you want to
// change the numerics, do it on purpose and re-validate on the robot.
// =============================================================================
#define _USE_MATH_DEFINES
#include "control_utils.h"

#include <algorithm>
#include <cmath>
#include <Eigen/Geometry>

#include "ur_kinematics.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace control_utils {

bool allclose(const std::vector<double>& a, const std::vector<double>& b, double atol) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::abs(a[i] - b[i]) > atol) return false;
    }
    return true;
}

double lowpass_alpha(double fc_hz, double dt_s) {
    return 1.0 - std::exp(-2.0 * M_PI * fc_hz * dt_s);
}

std::vector<double> lowpass_update(const std::vector<double>& x, double alpha,
                                   std::vector<double>& state) {
    std::vector<double> y(x.size(), 0.0);
    for (size_t i = 0; i < x.size(); ++i) {
        y[i] = alpha * x[i] + (1.0 - alpha) * state[i];
        state[i] = y[i];
    }
    return y;
}

void apply_axis_deadzone(std::vector<double>& wrench, double force_thr, double torque_thr) {
    for (int i = 0; i < 6; ++i) {
        const double thr = (i < 3) ? force_thr : torque_thr;
        if (std::abs(wrench[i]) < thr) wrench[i] = 0.0;
    }
}

Eigen::Matrix3d rotation_from_pose(const std::vector<double>& pose) {
    Eigen::Vector3d rot_vec(pose[3], pose[4], pose[5]);
    double angle = rot_vec.norm();
    Eigen::Matrix3d R_base_tool = Eigen::Matrix3d::Identity();
    if (angle > 1e-6) R_base_tool = Eigen::AngleAxisd(angle, rot_vec / angle).toRotationMatrix();
    return R_base_tool;
}

Eigen::Vector3d tool_offset_in_base(const std::vector<double>& pose,
                                    const Eigen::Vector3d& r_tool_offset) {
    Eigen::Matrix3d R_base_tool = rotation_from_pose(pose);
    return R_base_tool * r_tool_offset;
}

std::vector<double> wrench_at_tcp(const std::vector<double>& wrench_flange,
                                  const Eigen::Vector3d& r_base) {
    Eigen::Vector3d f_sensor(wrench_flange[0], wrench_flange[1], wrench_flange[2]);
    Eigen::Vector3d tau_sensor(wrench_flange[3], wrench_flange[4], wrench_flange[5]);
    Eigen::Vector3d tau_tip = tau_sensor - r_base.cross(f_sensor);
    return {f_sensor.x(), f_sensor.y(), f_sensor.z(), tau_tip.x(), tau_tip.y(), tau_tip.z()};
}

Vector6d tcp_twist_to_flange(const std::vector<double>& twist_tip, const Eigen::Vector3d& r_base) {
    Eigen::Vector3d v_tcp(twist_tip[0], twist_tip[1], twist_tip[2]);
    Eigen::Vector3d w_tcp(twist_tip[3], twist_tip[4], twist_tip[5]);
    Eigen::Vector3d v_flange = v_tcp - w_tcp.cross(r_base);
    Vector6d out;
    out << v_flange.x(), v_flange.y(), v_flange.z(), w_tcp.x(), w_tcp.y(), w_tcp.z();
    return out;
}

Eigen::Vector3d orientation_error(const Eigen::Vector3d& o_current, const Eigen::Vector3d& o_ref) {
    double angle_c = o_current.norm();
    Eigen::Vector3d axis_c = (angle_c > 1e-6) ? Eigen::Vector3d(o_current / angle_c)
                                              : Eigen::Vector3d::UnitX();
    Eigen::AngleAxisd aa_current(angle_c, axis_c);

    double angle_r = o_ref.norm();
    Eigen::Vector3d axis_r = (angle_r > 1e-6) ? Eigen::Vector3d(o_ref / angle_r)
                                              : Eigen::Vector3d::UnitX();
    Eigen::AngleAxisd aa_ref(angle_r, axis_r);

    Eigen::Matrix3d R_err = aa_ref.toRotationMatrix() * aa_current.toRotationMatrix().transpose();
    Eigen::AngleAxisd aa_err(R_err);
    return aa_err.axis() * aa_err.angle();
}

void saturate_twist(Vector6d& twist, double max_lin, double max_ang) {
    for (int i = 0; i < 3; ++i) twist[i] = std::max(-max_lin, std::min(max_lin, twist[i]));
    for (int i = 3; i < 6; ++i) twist[i] = std::max(-max_ang, std::min(max_ang, twist[i]));
}

void saturate_wrench(std::vector<double>& wrench, double max_force, double max_torque) {
    for (int i = 0; i < 3; ++i) wrench[i] = std::max(-max_force, std::min(max_force, wrench[i]));
    for (int i = 3; i < 6; ++i) wrench[i] = std::max(-max_torque, std::min(max_torque, wrench[i]));
}

void saturate_joints_minmax(Vector6d& qd, double limit) {
    for (int i = 0; i < 6; ++i) qd[i] = std::max(-limit, std::min(limit, qd[i]));
}

void saturate_joints_if(Vector6d& qd, double limit) {
    for (int i = 0; i < 6; ++i) {
        if (qd[i] > limit) qd[i] = limit;
        if (qd[i] < -limit) qd[i] = -limit;
    }
}

DlsResult dls_joint_velocities(const std::vector<double>& q, const Vector6d& v_flange,
                               double w_threshold, double lambda_max) {
    Eigen::Matrix<double, 6, 6> J = ur_kinematics::calculateJacobianUR(q);
    double manipulability = std::sqrt(std::abs((J * J.transpose()).determinant()));

    double lambd = 0.0;
    if (manipulability < w_threshold) {
        lambd = lambda_max * (1.0 - (manipulability / w_threshold));
    }

    Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Identity();
    Eigen::Matrix<double, 6, 6> J_inv = J.transpose() * (J * J.transpose() + (lambd * lambd) * I).inverse();

    DlsResult r;
    r.qd = J_inv * v_flange;
    r.manipulability = manipulability;
    r.lambda = lambd;
    return r;
}

Vector6d dls_joint_velocities_fixed(const std::vector<double>& q, const Vector6d& v_flange,
                                    double lambda) {
    Eigen::Matrix<double, 6, 6> J = ur_kinematics::calculateJacobianUR(q);
    Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Identity();
    Eigen::Matrix<double, 6, 6> J_inv = J.transpose() * (J * J.transpose() + (lambda * lambda) * I).inverse();
    Vector6d qd = J_inv * v_flange;
    return qd;
}

}  // namespace control_utils
