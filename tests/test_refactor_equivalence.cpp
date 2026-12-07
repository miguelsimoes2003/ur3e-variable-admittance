// =============================================================================
// test_refactor_equivalence.cpp -- Checks that the cleanup did not change the
// numbers sent to the robot.
//
// The "legacy_*" code below is copied VERBATIM (only renamed) from the original
// programs before the cleanup (see the git branch 'original-snapshot'). Each
// check feeds identical random inputs to the legacy block and to the new
// shared function and requires BIT-IDENTICAL results (memcmp), over many
// samples, including corner cases (zero rotation, angles close to pi, nearly
// singular joint configurations, values beyond the saturation limits).
//
// Build:  cmake --build build --config Release --target test_refactor_equivalence
// Run:    build/Release/test_refactor_equivalence.exe   -> prints PASS/FAIL, exit code 0 if all pass
//
// It does not talk to the robot and does not need ur_rtde.
// =============================================================================
#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "admittance_controller.h"
#include "control_utils.h"
#include "ur_kinematics.h"

using namespace Eigen;
using control_utils::Vector6d;

// ---------------------------------------------------------------------------
// Legacy AdmittanceController (AdmittanceController.cpp, 2026-10-14), verbatim
// except the class name and the removed never-called getters.
// ---------------------------------------------------------------------------
class LegacyAdmittance {
    Eigen::Matrix3d M_p_inv, K_p, D_p;
    Eigen::Matrix3d M_o_inv, K_o, D_o;
    double dt;
    Eigen::Vector3d p_dot_k, o_dot_k, p_k, o_k, p_ref, o_ref;
    Eigen::Vector3d filtered_p_dot_c = Eigen::Vector3d::Zero();
    Eigen::Vector3d filtered_o_dot_c = Eigen::Vector3d::Zero();
    double fc_vel = 12.0;
    double alpha_vel;
    double xi_min_p = 0.25, beta_p = 0.08;
    double xi_min_o = 0.75, beta_o = 0.5;
    std::vector<double> F_ext_prev;
    std::vector<double> F_dot_filtered;
    bool modo_regresso_ativo;
public:
    LegacyAdmittance(Eigen::Vector3d M_p, Eigen::Vector3d K_p_vec, Eigen::Vector3d D_p_vec,
                     Eigen::Vector3d M_o, Eigen::Vector3d K_o_vec, Eigen::Vector3d D_o_vec, double delta_t) {
        M_p_inv = M_p.asDiagonal().inverse(); K_p = K_p_vec.asDiagonal(); D_p = D_p_vec.asDiagonal();
        M_o_inv = M_o.asDiagonal().inverse(); K_o = K_o_vec.asDiagonal(); D_o = D_o_vec.asDiagonal();
        this->dt = delta_t;
        this->alpha_vel = 1.0 - std::exp(-2.0 * M_PI * fc_vel * dt);
        reset_velocities();
        p_k = Eigen::Vector3d::Zero(); o_k = Eigen::Vector3d::Zero();
        p_ref = Eigen::Vector3d::Zero(); o_ref = Eigen::Vector3d::Zero();
        F_ext_prev = std::vector<double>(6, 0.0);
        F_dot_filtered = std::vector<double>(6, 0.0);
        modo_regresso_ativo = false;
    }
    void reset_velocities() { p_dot_k = Eigen::Vector3d::Zero(); o_dot_k = Eigen::Vector3d::Zero(); }
    void set_reference(const std::vector<double>& pose) {
        p_ref << pose[0], pose[1], pose[2];
        o_ref << pose[3], pose[4], pose[5];
        p_k << pose[0], pose[1], pose[2];
    }
    void set_velocity_filter_fc(double fc) { this->fc_vel = fc; this->alpha_vel = 1.0 - std::exp(-2.0 * M_PI * fc * dt); }
    void set_fixed_damping_ratio(double xi_p, double xi_o) {
        for (int i = 0; i < 3; ++i) {
            double Mp = 1.0 / M_p_inv(i, i);
            double Mo = 1.0 / M_o_inv(i, i);
            D_p(i, i) = 2.0 * xi_p * std::sqrt(K_p(i, i) * Mp);
            D_o(i, i) = 2.0 * xi_o * std::sqrt(K_o(i, i) * Mo);
        }
    }
    void set_variable_damping_params(double a, double b, double c, double d) { xi_min_p = a; beta_p = b; xi_min_o = c; beta_o = d; }
    std::vector<double> step(const std::vector<double>& F_ext, const std::vector<double>& current_speed, const std::vector<double>& current_pose) {
        Eigen::Vector3d f_e(F_ext[0], F_ext[1], F_ext[2]);
        Eigen::Vector3d tau_e(F_ext[3], F_ext[4], F_ext[5]);
        Eigen::Vector3d p_c(current_pose[0], current_pose[1], current_pose[2]);
        Eigen::Vector3d o_c(current_pose[3], current_pose[4], current_pose[5]);
        Eigen::Vector3d p_dot_ck(current_speed[0], current_speed[1], current_speed[2]);
        Eigen::Vector3d o_dot_ck(current_speed[3], current_speed[4], current_speed[5]);
        filtered_p_dot_c = (alpha_vel * p_dot_ck) + ((1.0 - alpha_vel) * filtered_p_dot_c);
        filtered_o_dot_c = (alpha_vel * o_dot_ck) + ((1.0 - alpha_vel) * filtered_o_dot_c);
        Eigen::Vector3d p_ddot = M_p_inv * (f_e - (D_p * filtered_p_dot_c) - (K_p * (p_c - p_ref)));
        double angle_c = o_c.norm();
        Eigen::Vector3d axis_c;
        if (angle_c > 1e-6) { axis_c = o_c / angle_c; } else { axis_c = Eigen::Vector3d::UnitX(); }
        Eigen::AngleAxisd aa_current(angle_c, axis_c);
        double angle_r = o_ref.norm();
        Eigen::Vector3d axis_r;
        if (angle_r > 1e-6) { axis_r = o_ref / angle_r; } else { axis_r = Eigen::Vector3d::UnitX(); }
        Eigen::AngleAxisd aa_ref(angle_r, axis_r);
        Eigen::Matrix3d R_err = aa_ref.toRotationMatrix() * aa_current.toRotationMatrix().transpose();
        Eigen::AngleAxisd aa_err(R_err);
        Eigen::Vector3d erro_orientacao = aa_err.axis() * aa_err.angle();
        Eigen::Vector3d o_ddot = M_o_inv * (tau_e - (D_o * filtered_o_dot_c) - (K_o * (-erro_orientacao)));
        p_dot_k += (p_ddot * dt);
        o_dot_k += (o_ddot * dt);
        p_k += (p_dot_k * dt);
        double max_lin_vel = 0.25;
        double lin_vel_norm = p_dot_k.norm();
        if (lin_vel_norm > max_lin_vel) p_dot_k = p_dot_k * (max_lin_vel / lin_vel_norm);
        double max_ang_vel = 2.0;
        double ang_vel_norm = o_dot_k.norm();
        if (ang_vel_norm > max_ang_vel) o_dot_k = o_dot_k * (max_ang_vel / ang_vel_norm);
        return {p_dot_k[0], p_dot_k[1], p_dot_k[2], o_dot_k[0], o_dot_k[1], o_dot_k[2]};
    }
    void update_variable_damping(const std::vector<double>& F_ext) {
        const double alfa = 0.05;
        for (int i = 0; i < 6; ++i) {
            double F_dot_raw = (F_ext[i] - F_ext_prev[i]) / dt;
            F_dot_filtered[i] = alfa * F_dot_raw + (1.0 - alfa) * F_dot_filtered[i];
            F_ext_prev[i] = F_ext[i];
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
    void aplicar_amortecimento_critico() { /* unreachable: modo_regresso_ativo is never set to true */ }
    std::vector<double> step_variable(const std::vector<double>& F_ext, const std::vector<double>& current_speed, const std::vector<double>& current_pose) {
        if (this->modo_regresso_ativo) { aplicar_amortecimento_critico(); } else { update_variable_damping(F_ext); }
        return this->step(F_ext, current_speed, current_pose);
    }
    Eigen::Vector3d get_D_p() const { return D_p.diagonal(); }
    Eigen::Vector3d get_D_o() const { return D_o.diagonal(); }
    std::vector<double> get_F_dot_filtered() const { return F_dot_filtered; }
};

// ---------------------------------------------------------------------------
// Legacy loop blocks, verbatim from the experiment programs
// ---------------------------------------------------------------------------

// Limit_testing_*_HandForce.cpp / Test_singularity.cpp / robot_modes.cpp:
// pose + tip twist -> joint velocities (Cartesian clamp 0.25/1, joint clamp "if" 3)
static std::vector<double> legacy_tip_twist_to_qd_if(const std::vector<double>& current_tcp_pose,
                                                     const std::vector<double>& v_desired,
                                                     const std::vector<double>& current_q,
                                                     double max_joint_vel, double* manip, double* lam) {
    Vector3d r_tool_offset(0.0, 0.0, 0.1885);
    Vector3d rot_vec(current_tcp_pose[3], current_tcp_pose[4], current_tcp_pose[5]);
    double angle = rot_vec.norm();
    Matrix3d R_base_tool = Matrix3d::Identity();
    if (angle > 1e-6) R_base_tool = AngleAxisd(angle, rot_vec / angle).toRotationMatrix();
    Vector3d r_base = R_base_tool * r_tool_offset;

    Vector3d v_tcp(v_desired[0], v_desired[1], v_desired[2]);
    Vector3d w_tcp(v_desired[3], v_desired[4], v_desired[5]);
    Vector3d v_flange = v_tcp - w_tcp.cross(r_base);
    Vector3d w_flange = w_tcp;
    Vector<double, 6> v_des_eigen;
    v_des_eigen << v_flange.x(), v_flange.y(), v_flange.z(), w_flange.x(), w_flange.y(), w_flange.z();
    for (int i = 0; i < 3; ++i) v_des_eigen[i] = std::max(-0.25, std::min(0.25, v_des_eigen[i]));
    for (int i = 3; i < 6; ++i) v_des_eigen[i] = std::max(-1.0, std::min(1.0, v_des_eigen[i]));

    Matrix<double, 6, 6> J = ur_kinematics::calculateJacobianUR(current_q);
    double manipulability = std::sqrt(std::abs((J * J.transpose()).determinant()));
    double lambd = 0.0;
    double w_threshold = 0.02;
    double lambda_max = 0.1;
    if (manipulability < w_threshold) lambd = lambda_max * (1.0 - (manipulability / w_threshold));
    Matrix<double, 6, 6> I = Matrix<double, 6, 6>::Identity();
    Matrix<double, 6, 6> J_inv = J.transpose() * (J * J.transpose() + (lambd * lambd) * I).inverse();
    Vector<double, 6> qd_target_eigen = J_inv * v_des_eigen;
    for (int i = 0; i < 6; ++i) {
        if (qd_target_eigen[i] > max_joint_vel) qd_target_eigen[i] = max_joint_vel;
        if (qd_target_eigen[i] < -max_joint_vel) qd_target_eigen[i] = -max_joint_vel;
    }
    if (manip) *manip = manipulability;
    if (lam) *lam = lambd;
    return std::vector<double>(qd_target_eigen.data(), qd_target_eigen.data() + 6);
}

// adm_speedj*.cpp / Circular_Path.cpp: std::vector clamp 0.5/1 + Map, joint clamp min/max 1.5
static std::vector<double> legacy_tip_twist_to_qd_traj(const std::vector<double>& current_tcp_pose,
                                                       const std::vector<double>& v_tcp_desired,
                                                       const std::vector<double>& current_q) {
    Vector3d r_tool_offset(0.0, 0.0, 0.1885);
    Vector3d rot_vec(current_tcp_pose[3], current_tcp_pose[4], current_tcp_pose[5]);
    double angle = rot_vec.norm();
    Matrix3d R_base_tool = Matrix3d::Identity();
    if (angle > 1e-6) R_base_tool = AngleAxisd(angle, rot_vec / angle).toRotationMatrix();
    Vector3d r_base = R_base_tool * r_tool_offset;

    Vector3d v_tcp_vec(v_tcp_desired[0], v_tcp_desired[1], v_tcp_desired[2]);
    Vector3d w_tcp_vec(v_tcp_desired[3], v_tcp_desired[4], v_tcp_desired[5]);
    Vector3d v_flange = v_tcp_vec - w_tcp_vec.cross(r_base);
    std::vector<double> v_desired = {v_flange.x(), v_flange.y(), v_flange.z(), w_tcp_vec.x(), w_tcp_vec.y(), w_tcp_vec.z()};
    for (int i = 0; i < 3; ++i) v_desired[i] = std::max(-0.5, std::min(0.5, v_desired[i]));
    for (int i = 3; i < 6; ++i) v_desired[i] = std::max(-1.0, std::min(1.0, v_desired[i]));

    Matrix<double, 6, 6> J = ur_kinematics::calculateJacobianUR(current_q);
    double manipulability = std::sqrt(std::abs((J * J.transpose()).determinant()));
    double lambd = 0.0;
    double w_threshold = 0.02;
    double lambda_max = 0.1;
    if (manipulability < w_threshold) lambd = lambda_max * (1.0 - (manipulability / w_threshold));
    Matrix<double, 6, 6> I = Matrix<double, 6, 6>::Identity();
    Matrix<double, 6, 6> J_inv = J.transpose() * (J * J.transpose() + (lambd * lambd) * I).inverse();
    Vector<double, 6> v_des_eigen = Map<Vector<double, 6>>(v_desired.data());
    Vector<double, 6> qd_target_eigen = J_inv * v_des_eigen;
    for (int i = 0; i < 6; ++i) qd_target_eigen[i] = std::max(-1.5, std::min(1.5, qd_target_eigen[i]));
    return std::vector<double>(qd_target_eigen.data(), qd_target_eigen.data() + 6);
}

// Wrench to the tip (all programs)
static std::vector<double> legacy_wrench(const std::vector<double>& pose, const std::vector<double>& F) {
    Vector3d r_tool_offset(0.0, 0.0, 0.1885);
    Vector3d rot_vec(pose[3], pose[4], pose[5]);
    double angle = rot_vec.norm();
    Matrix3d R_base_tool = Matrix3d::Identity();
    if (angle > 1e-6) R_base_tool = AngleAxisd(angle, rot_vec / angle).toRotationMatrix();
    Vector3d r_base = R_base_tool * r_tool_offset;
    Vector3d f_sensor(F[0], F[1], F[2]);
    Vector3d tau_sensor(F[3], F[4], F[5]);
    Vector3d force_vec = f_sensor;
    Vector3d torque_vec = tau_sensor - r_base.cross(f_sensor);
    return {force_vec.x(), force_vec.y(), force_vec.z(), torque_vec.x(), torque_vec.y(), torque_vec.z()};
}

// Stationary_dynamic_Filters.cpp: fixed-lambda DLS + min/max clamp 1.0
static std::vector<double> legacy_fixed_dls(const std::vector<double>& current_q, std::vector<double> v_cmd) {
    Matrix<double, 6, 6> J = ur_kinematics::calculateJacobianUR(current_q);
    Matrix<double, 6, 6> I = Matrix<double, 6, 6>::Identity();
    double lambd = 0.005;
    Matrix<double, 6, 6> J_inv = J.transpose() * (J * J.transpose() + (lambd * lambd) * I).inverse();
    Vector<double, 6> v_des_eigen = Map<Vector<double, 6>>(v_cmd.data());
    Vector<double, 6> qd_eigen = J_inv * v_des_eigen;
    for (int i = 0; i < 6; ++i) qd_eigen[i] = std::max(-1.0, std::min(1.0, qd_eigen[i]));
    return std::vector<double>(qd_eigen.data(), qd_eigen.data() + 6);
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static int g_failures = 0;
static bool same_bits(const double* a, const double* b, size_t n) { return std::memcmp(a, b, n * sizeof(double)) == 0; }
static void check(bool ok, const std::string& what, long sample) {
    if (!ok) {
        if (g_failures < 20) std::cerr << "MISMATCH in " << what << " at sample " << sample << std::endl;
        ++g_failures;
    }
}

int main() {
    std::mt19937_64 rng(12345);
    std::uniform_real_distribution<double> U(-1.0, 1.0);
    auto rnd = [&](double s) { return s * U(rng); };
    const double dt = 1.0 / 500.0;
    const long N = 200000;

    // Random UR pose; every 50th sample uses an (almost) zero rotation or an angle close to pi.
    auto random_pose = [&](long k) {
        std::vector<double> p = {rnd(0.5), rnd(0.5), rnd(0.5), rnd(3.0), rnd(3.0), rnd(3.0)};
        if (k % 50 == 0) { p[3] = rnd(1e-7); p[4] = rnd(1e-7); p[5] = rnd(1e-7); }
        if (k % 50 == 1) { Vector3d ax(U(rng), U(rng), U(rng)); ax.normalize(); ax *= (M_PI - std::abs(rnd(1e-6))); p[3] = ax.x(); p[4] = ax.y(); p[5] = ax.z(); }
        return p;
    };
    auto random_q = [&](long k) {
        std::vector<double> q = {rnd(M_PI), rnd(M_PI), rnd(M_PI), rnd(M_PI), rnd(M_PI), rnd(M_PI)};
        if (k % 20 == 0) q[2] = rnd(0.02);   // elbow almost straight -> low manipulability, lambda > 0
        if (k % 20 == 1) q[4] = rnd(0.02);   // wrist singularity
        return q;
    };

    // 1. Wrench, twist mapping, DLS and saturations
    for (long k = 0; k < N; ++k) {
        std::vector<double> pose = random_pose(k);
        std::vector<double> F = {rnd(60), rnd(60), rnd(60), rnd(6), rnd(6), rnd(6)};
        std::vector<double> v = {rnd(0.6), rnd(0.6), rnd(0.6), rnd(2.5), rnd(2.5), rnd(2.5)};
        std::vector<double> q = random_q(k);

        std::vector<double> w_old = legacy_wrench(pose, F);
        Vector3d r_base = control_utils::tool_offset_in_base(pose, Vector3d(0.0, 0.0, 0.1885));
        std::vector<double> w_new = control_utils::wrench_at_tcp(F, r_base);
        check(same_bits(w_old.data(), w_new.data(), 6), "wrench_at_tcp", k);

        double m_old = 0, l_old = 0;
        std::vector<double> qd_old = legacy_tip_twist_to_qd_if(pose, v, q, 3.0, &m_old, &l_old);
        Vector6d vf = control_utils::tcp_twist_to_flange(v, r_base);
        control_utils::saturate_twist(vf, 0.25, 1.0);
        control_utils::DlsResult dls = control_utils::dls_joint_velocities(q, vf, 0.02, 0.1);
        Vector6d qd_new = dls.qd;
        control_utils::saturate_joints_if(qd_new, 3.0);
        check(same_bits(qd_old.data(), qd_new.data(), 6), "DLS chain (if-clamp)", k);
        check(same_bits(&m_old, &dls.manipulability, 1) && same_bits(&l_old, &dls.lambda, 1), "manipulability/lambda", k);

        std::vector<double> qd_old2 = legacy_tip_twist_to_qd_traj(pose, v, q);
        Vector6d vf2 = control_utils::tcp_twist_to_flange(v, r_base);
        control_utils::saturate_twist(vf2, 0.5, 1.0);
        Vector6d qd_new2 = control_utils::dls_joint_velocities(q, vf2, 0.02, 0.1).qd;
        control_utils::saturate_joints_minmax(qd_new2, 1.5);
        check(same_bits(qd_old2.data(), qd_new2.data(), 6), "DLS chain (trajectory)", k);

        std::vector<double> qd_old3 = legacy_fixed_dls(q, v);
        Vector6d v6 = Map<Vector6d>(v.data());
        Vector6d qd_new3 = control_utils::dls_joint_velocities_fixed(q, v6, 0.005);
        control_utils::saturate_joints_minmax(qd_new3, 1.0);
        check(same_bits(qd_old3.data(), qd_new3.data(), 6), "fixed DLS", k);
    }

    // 2. Low-pass + dead-zone over a long sequence (state must stay identical)
    {
        double alpha_old = 1.0 - std::exp(-2.0 * M_PI * 20.0 * dt);
        double alpha_new = control_utils::lowpass_alpha(20.0, dt);
        check(same_bits(&alpha_old, &alpha_new, 1), "lowpass_alpha", 0);
        std::vector<double> prev_old(6, 0.0), state_new(6, 0.0);
        for (long k = 0; k < N; ++k) {
            std::vector<double> x = {rnd(10), rnd(10), rnd(10), rnd(1), rnd(1), rnd(1)};
            std::vector<double> y_old(6, 0.0);
            for (int i = 0; i < 6; ++i) {
                y_old[i] = alpha_old * x[i] + (1 - alpha_old) * prev_old[i];
                prev_old[i] = y_old[i];
                if (i < 3) { if (std::abs(y_old[i]) < 2.5) y_old[i] = 0.0; }
                else       { if (std::abs(y_old[i]) < 0.2) y_old[i] = 0.0; }
            }
            std::vector<double> y_new = control_utils::lowpass_update(x, alpha_new, state_new);
            control_utils::apply_axis_deadzone(y_new, 2.5, 0.2);
            check(same_bits(y_old.data(), y_new.data(), 6), "lowpass+deadzone", k);
        }
    }

    // 3. Admittance controller: fixed and variable damping, moving reference
    for (int mode = 0; mode < 3; ++mode) {
        Vector3d M_p(8.0, 8.0, 8.0), K_p(200, 200, 200), D_p(80, 80, 80);
        Vector3d M_o(0.25, 0.25, 0.125), K_o(4, 4, 2), D_o(2, 2, 1);
        LegacyAdmittance a_old(M_p, K_p, D_p, M_o, K_o, D_o, dt);
        AdmittanceController a_new(M_p, K_p, D_p, M_o, K_o, D_o, dt);
        if (mode == 1) { a_old.set_velocity_filter_fc(12.0); a_new.set_velocity_filter_fc(12.0);
                         a_old.set_fixed_damping_ratio(0.25, 0.75); a_new.set_fixed_damping_ratio(0.25, 0.75); }
        if (mode == 2) { a_old.set_variable_damping_params(0.25, 0.08, 0.75, 0.5); a_new.set_variable_damping_params(0.25, 0.08, 0.75, 0.5); }
        std::vector<double> ref = random_pose(2);
        a_old.set_reference(ref); a_new.set_reference(ref);
        for (long k = 0; k < N; ++k) {
            if (k % 1000 == 0) { ref = random_pose(k); a_old.set_reference(ref); a_new.set_reference(ref); }
            if (k % 5000 == 0) { a_old.reset_velocities(); a_new.reset_velocities(); }
            std::vector<double> F = {rnd(45), rnd(45), rnd(45), rnd(4), rnd(4), rnd(4)};
            std::vector<double> s = {rnd(0.3), rnd(0.3), rnd(0.3), rnd(1), rnd(1), rnd(1)};
            std::vector<double> p = random_pose(k);
            std::vector<double> o_old = (mode == 2) ? a_old.step_variable(F, s, p) : a_old.step(F, s, p);
            std::vector<double> o_new = (mode == 2) ? a_new.step_variable(F, s, p) : a_new.step(F, s, p);
            check(same_bits(o_old.data(), o_new.data(), 6), "AdmittanceController mode " + std::to_string(mode), k);
            Vector3d dp_o = a_old.get_D_p(), dp_n = a_new.get_D_p(), do_o = a_old.get_D_o(), do_n = a_new.get_D_o();
            check(same_bits(dp_o.data(), dp_n.data(), 3) && same_bits(do_o.data(), do_n.data(), 3), "damping matrices", k);
            std::vector<double> fd_o = a_old.get_F_dot_filtered(), fd_n = a_new.get_F_dot_filtered();
            check(same_bits(fd_o.data(), fd_n.data(), 6), "F_dot_filtered", k);
        }
    }

    // 4. NaN behaviour of the two joint-clamp forms is preserved
    {
        Vector6d a = Vector6d::Constant(std::numeric_limits<double>::quiet_NaN()), b = a;
        control_utils::saturate_joints_if(a, 3.0);
        control_utils::saturate_joints_minmax(b, 1.5);
        check(std::isnan(a[0]), "saturate_joints_if keeps NaN", 0);
        check(b[0] == 1.5, "saturate_joints_minmax maps NaN to +limit (legacy behaviour)", 0);
    }

    if (g_failures == 0) {
        std::cout << "PASS: refactored code is bit-identical to the legacy code (" << N << " samples per check)." << std::endl;
        return 0;
    }
    std::cout << "FAIL: " << g_failures << " mismatches." << std::endl;
    return 1;
}
