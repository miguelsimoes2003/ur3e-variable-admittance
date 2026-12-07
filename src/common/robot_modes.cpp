// =============================================================================
// robot_modes.cpp -- see include/robot_modes.h
//
// Cleanup note: executarModoAdmitanciaVariavel() and
// executarRegressoComplacente() were removed because no program called them
// (they are kept in _to_delete/ / the original snapshot for reference). The two
// remaining functions were renamed to English; their behaviour is unchanged.
// =============================================================================
#include "robot_modes.h"

#include <algorithm>
#include <stdexcept>

#include "control_utils.h"
#include "safety.h"
#include "robot_config.h"

namespace robot_modes {

using control_utils::Vector6d;

void run_admittance_cycle(const Eigen::Vector3d& force_vec,
                          const Eigen::Vector3d& torque_vec,
                          const std::vector<double>& current_tcp_pose,
                          const std::vector<double>& current_tcp_speed,
                          const std::vector<double>& current_q,
                          ur_rtde::RTDEControlInterface& rtde_c,
                          AdmittanceController& admittance,
                          double dt) {
    // The caller has already filtered the wrench and moved it to the tool tip.
    std::vector<double> F_active = {
        force_vec.x(), force_vec.y(), force_vec.z(),
        torque_vec.x(), torque_vec.y(), torque_vec.z()
    };

    // SAFETY: bound the wrench fed to the admittance law, so that a collision
    // or a sensor spike cannot produce an arbitrarily large acceleration.
    for (int i = 0; i < 3; ++i) F_active[i] = std::max(-45.0, std::min(45.0, F_active[i]));   // [N]
    for (int i = 3; i < 6; ++i) F_active[i] = std::max(-4.0, std::min(4.0, F_active[i]));     // [N*m]

    // Admittance step -> desired twist of the tool tip.
    std::vector<double> v_desired = admittance.step(F_active, current_tcp_speed, current_tcp_pose);

    // Tip twist -> flange twist (the Jacobian ends at the flange).
    Eigen::Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, robot_config::kToolOffset);
    Vector6d v_des_eigen = control_utils::tcp_twist_to_flange(v_desired, r_base);

    // SAFETY: Cartesian saturation of the flange twist.
    control_utils::saturate_twist(v_des_eigen, 0.25, 1.0);   // [m/s], [rad/s]

    // Differential IK with manipulability-dependent damping.
    Vector6d qd_target_eigen = control_utils::dls_joint_velocities(current_q, v_des_eigen, 0.02, 0.1).qd;

    // SAFETY: joint-velocity saturation.
    control_utils::saturate_joints_if(qd_target_eigen, 3.0);   // [rad/s]

    std::vector<double> qd_target(qd_target_eigen.data(), qd_target_eigen.data() + 6);

    // SAFETY: never send a NaN/Inf command. Throwing lets the caller's
    // safety::MotionGuard stop the arm (this function cannot break the loop).
    if (!safety::all_finite(qd_target)) throw std::runtime_error("non-finite joint velocity command");

    rtde_c.speedJ(qd_target, 40, dt);
}

void run_pause_cycle(ur_rtde::RTDEControlInterface& rtde_c,
                     AdmittanceController& admittance,
                     double dt) {
    std::vector<double> qd_zero = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    rtde_c.speedJ(qd_zero, 2.0, dt);
    admittance.reset_velocities();
}

}  // namespace robot_modes
