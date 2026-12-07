// =============================================================================
// robot_modes.h -- One-cycle actions used by the interactive demo (main_adm)
//
// Each function performs the work of ONE 500 Hz cycle and sends exactly one
// speedJ() command. The caller owns the loop timing (initPeriod/waitPeriod),
// the sensor reading and the mode decision.
//
// The other experiment programs do not use these functions: each one keeps its
// own loop (with its own saturation limits) so that it reproduces exactly what
// was run for its thesis section. They share the same building blocks through
// control_utils.h.
// =============================================================================
#pragma once

#include <vector>
#include <Eigen/Dense>
#include <ur_rtde/rtde_control_interface.h>

#include "admittance_controller.h"

namespace robot_modes {

/// Admittance cycle: wrench -> admittance step -> tip twist -> flange twist ->
/// DLS -> speedJ.
/// SAFETY: the wrench is clamped to +/-45 N and +/-4 N*m before the admittance
/// step, the flange twist to +/-0.25 m/s and +/-1 rad/s, and the joint
/// velocities to +/-3 rad/s; speedJ acceleration 40 rad/s^2.
/// @param force_vec         force at the tool tip, base axes [N] (filtered)
/// @param torque_vec        moment at the tool tip, base axes [N*m] (filtered)
/// @param current_tcp_pose  measured TCP pose [m, rad] (base)
/// @param current_tcp_speed measured TCP twist [m/s, rad/s] (base)
/// @param current_q         measured joint angles [rad]
/// @param rtde_c            RTDE control interface (speedJ is sent here)
/// @param admittance        controller; its reference must already be set
/// @param dt                control period [s], also the speedJ hold time
void run_admittance_cycle(const Eigen::Vector3d& force_vec,
                          const Eigen::Vector3d& torque_vec,
                          const std::vector<double>& current_tcp_pose,
                          const std::vector<double>& current_tcp_speed,
                          const std::vector<double>& current_q,
                          ur_rtde::RTDEControlInterface& rtde_c,
                          AdmittanceController& admittance,
                          double dt);

/// Hold cycle: commands zero joint velocity (speedJ acceleration 2 rad/s^2,
/// so the robot decelerates gently) and clears the admittance integrator so
/// that the next admittance cycle starts from rest.
void run_pause_cycle(ur_rtde::RTDEControlInterface& rtde_c,
                     AdmittanceController& admittance,
                     double dt);

}  // namespace robot_modes
