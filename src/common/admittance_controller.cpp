// =============================================================================
// admittance_controller.cpp -- see include/admittance_controller.h for the
// equations, units and frames.
//
// Base controller with ur_rtde and the filters developed together with
// Pedro Palmelao; variable-damping law added for this thesis.
// =============================================================================
#define _USE_MATH_DEFINES
#include "admittance_controller.h"

#include <algorithm>
#include <cmath>
#include <Eigen/Geometry>

#include "control_utils.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

AdmittanceController::AdmittanceController(Eigen::Vector3d M_p, Eigen::Vector3d K_p_vec, Eigen::Vector3d D_p_vec,
                                           Eigen::Vector3d M_o, Eigen::Vector3d K_o_vec, Eigen::Vector3d D_o_vec,
                                           double delta_t) {
    // The law is evaluated as a = M^-1 * (...), so the inverse mass is stored.
    M_p_inv = M_p.asDiagonal().inverse(); K_p = K_p_vec.asDiagonal(); D_p = D_p_vec.asDiagonal();
    M_o_inv = M_o.asDiagonal().inverse(); K_o = K_o_vec.asDiagonal(); D_o = D_o_vec.asDiagonal();
    this->dt = delta_t;

    // Velocity filter, exact exponential discretisation of a first-order
    // low-pass. 12 Hz default: the robot is mounted on an aluminium rail and the
    // assembly has a structural resonance at ~12 Hz (measured with an
    // accelerometer, thesis Section 5.1). That vibration shows up in the
    // measured TCP speed and, through the damping term D*v, would be fed back
    // into the commanded velocity. 20 Hz (same as the force filter) was the
    // alternative discussed; 12 Hz gave the cleaner damping term.
    this->alpha_vel = 1.0 - std::exp(-2.0 * M_PI * fc_vel * dt);

    reset_velocities();
    p_ref = Eigen::Vector3d::Zero(); o_ref = Eigen::Vector3d::Zero();
    F_ext_prev = std::vector<double>(6, 0.0);
    F_dot_filtered = std::vector<double>(6, 0.0);
}

void AdmittanceController::reset_velocities() {
    p_dot_k = Eigen::Vector3d::Zero();
    o_dot_k = Eigen::Vector3d::Zero();
}

void AdmittanceController::set_reference(const std::vector<double>& pose) {
    p_ref << pose[0], pose[1], pose[2];
    o_ref << pose[3], pose[4], pose[5];
}

void AdmittanceController::set_velocity_filter_fc(double fc) {
    this->fc_vel = fc;
    this->alpha_vel = 1.0 - std::exp(-2.0 * M_PI * fc * dt);
}

void AdmittanceController::set_fixed_damping_ratio(double xi_p, double xi_o) {
    for (int i = 0; i < 3; ++i) {
        double Mp = 1.0 / M_p_inv(i, i);
        double Mo = 1.0 / M_o_inv(i, i);
        D_p(i, i) = 2.0 * xi_p * std::sqrt(K_p(i, i) * Mp);
        D_o(i, i) = 2.0 * xi_o * std::sqrt(K_o(i, i) * Mo);
    }
}

void AdmittanceController::set_variable_damping_params(double xi_min_p_, double beta_p_,
                                                       double xi_min_o_, double beta_o_) {
    xi_min_p = xi_min_p_; beta_p = beta_p_;
    xi_min_o = xi_min_o_; beta_o = beta_o_;
}

std::vector<double> AdmittanceController::step(const std::vector<double>& F_ext,
                                               const std::vector<double>& current_speed,
                                               const std::vector<double>& current_pose) {
    Eigen::Vector3d f_e(F_ext[0], F_ext[1], F_ext[2]);
    Eigen::Vector3d tau_e(F_ext[3], F_ext[4], F_ext[5]);

    Eigen::Vector3d p_c(current_pose[0], current_pose[1], current_pose[2]);
    Eigen::Vector3d o_c(current_pose[3], current_pose[4], current_pose[5]);

    Eigen::Vector3d p_dot_ck(current_speed[0], current_speed[1], current_speed[2]);
    Eigen::Vector3d o_dot_ck(current_speed[3], current_speed[4], current_speed[5]);

    // 1. Low-pass the measured speed used by the damping term (see constructor).
    filtered_p_dot_c = (alpha_vel * p_dot_ck) + ((1.0 - alpha_vel) * filtered_p_dot_c);
    filtered_o_dot_c = (alpha_vel * o_dot_ck) + ((1.0 - alpha_vel) * filtered_o_dot_c);

    // 2. Translational acceleration: a = M^-1 (F - D v - K (x - x_ref)).
    Eigen::Vector3d p_ddot = M_p_inv * (f_e - (D_p * filtered_p_dot_c) - (K_p * (p_c - p_ref)));

    // 3. Orientation error e = log(R_ref * R_c^T). The spring acts on -e, i.e.
    //    on the rotation that takes the reference to the current orientation,
    //    so that it has the same sign convention as (x - x_ref).
    Eigen::Vector3d erro_orientacao = control_utils::orientation_error(o_c, o_ref);

    // 4. Rotational acceleration: alpha = M_o^-1 (tau - D_o w - K_o (-e)).
    Eigen::Vector3d o_ddot = M_o_inv * (tau_e - (D_o * filtered_o_dot_c) - (K_o * (-erro_orientacao)));

    // 5. Forward-Euler integration into the commanded twist.
    p_dot_k += (p_ddot * dt);
    o_dot_k += (o_ddot * dt);

    // 6. SAFETY: norm limits on the commanded twist. The clamped value is kept
    //    in the integrator state, so the virtual velocity cannot wind up while
    //    the limit is active.
    double max_lin_vel = 0.25;   // [m/s]
    double lin_vel_norm = p_dot_k.norm();
    if (lin_vel_norm > max_lin_vel) {
        p_dot_k = p_dot_k * (max_lin_vel / lin_vel_norm);
    }

    double max_ang_vel = 2.0;    // [rad/s]
    double ang_vel_norm = o_dot_k.norm();
    if (ang_vel_norm > max_ang_vel) {
        o_dot_k = o_dot_k * (max_ang_vel / ang_vel_norm);
    }

    return {p_dot_k[0], p_dot_k[1], p_dot_k[2], o_dot_k[0], o_dot_k[1], o_dot_k[2]};
}

void AdmittanceController::update_variable_damping(const std::vector<double>& F_ext) {
    // Force derivative, low-passed with a fixed factor; logged only, it does
    // not enter the damping law.
    const double alfa = 0.05;

    for (int i = 0; i < 6; ++i) {
        double F_dot_raw = (F_ext[i] - F_ext_prev[i]) / dt;
        F_dot_filtered[i] = alfa * F_dot_raw + (1.0 - alfa) * F_dot_filtered[i];
        F_ext_prev[i] = F_ext[i];

        // Force-dependent damping (thesis Section 3 / 5.5):
        //   D_i(F) = D_min + (D_crit - D_min) * exp(-beta * |F_i|)
        // With no interaction force D = D_crit (critically damped: the robot
        // settles without overshoot and rejects sensor noise). As the operator
        // pushes harder, D decays towards D_min = xi_min * D_crit, so the robot
        // feels lighter/more transparent while it is being guided. Each axis
        // uses its OWN force component.
        // D_min is defined relative to D_crit so that D_min <= D_crit holds on
        // every axis (with an absolute D_min the rotational z axis had
        // D_crit = 1.0 < D_min = 1.5 and the law was inverted).
        if (i < 3) {
            double K_i = this->K_p(i, i);
            double M_i = 1.0 / this->M_p_inv(i, i);
            double D_crit = 2.0 * std::sqrt(K_i * M_i);
            double D_min  = xi_min_p * D_crit;
            this->D_p(i, i) = D_min + (D_crit - D_min) * std::exp(-beta_p * std::abs(F_ext[i]));
        } else {
            double K_i = this->K_o(i - 3, i - 3);
            double M_i = 1.0 / this->M_o_inv(i - 3, i - 3);
            double D_crit = 2.0 * std::sqrt(K_i * M_i);
            double D_min  = xi_min_o * D_crit;
            this->D_o(i - 3, i - 3) = D_min + (D_crit - D_min) * std::exp(-beta_o * std::abs(F_ext[i]));
        }
    }
}

std::vector<double> AdmittanceController::step_variable(const std::vector<double>& F_ext,
                                                        const std::vector<double>& current_speed,
                                                        const std::vector<double>& current_pose) {
    update_variable_damping(F_ext);
    return this->step(F_ext, current_speed, current_pose);
}

Eigen::Vector3d AdmittanceController::get_M_p() const {
    return Eigen::Vector3d(1.0 / M_p_inv(0, 0), 1.0 / M_p_inv(1, 1), 1.0 / M_p_inv(2, 2));
}
Eigen::Vector3d AdmittanceController::get_K_p() const { return K_p.diagonal(); }
Eigen::Vector3d AdmittanceController::get_D_p() const { return D_p.diagonal(); }
Eigen::Vector3d AdmittanceController::get_M_o() const {
    return Eigen::Vector3d(1.0 / M_o_inv(0, 0), 1.0 / M_o_inv(1, 1), 1.0 / M_o_inv(2, 2));
}
Eigen::Vector3d AdmittanceController::get_K_o() const { return K_o.diagonal(); }
Eigen::Vector3d AdmittanceController::get_D_o() const { return D_o.diagonal(); }
std::vector<double> AdmittanceController::get_F_dot_filtered() const { return F_dot_filtered; }
