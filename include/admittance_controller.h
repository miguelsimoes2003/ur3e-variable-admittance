// =============================================================================
// admittance_controller.h -- Cartesian admittance controller (fixed and
//                            force-dependent variable damping)
//
// Role in the system: every 500 Hz cycle a program in src/apps/ reads the
// wrench at the tool tip and the current TCP pose/speed from RTDE, calls
// step() or step_variable(), and turns the returned tip twist into joint
// velocities (control_utils::tcp_twist_to_flange + dls_joint_velocities) that
// are sent with speedJ(). The controller itself never talks to the robot.
//
// Implemented law (translation, per axis, diagonal matrices):
//
//     M * a + D * v_meas + K * (x_meas - x_ref) = F_ext
//
//   and for rotation, with e = log(R_ref * R_meas^T) the orientation error:
//
//     M_o * alpha + D_o * w_meas + K_o * (-e) = tau_ext
//
//   x_meas, v_meas, w_meas are MEASURED quantities (RTDE TCP pose and TCP
//   speed, the speed low-pass filtered at fc_vel). The virtual acceleration is
//   integrated once (forward Euler) into the commanded tip twist:
//
//     v_cmd[k] = v_cmd[k-1] + a[k] * dt,      w_cmd[k] = w_cmd[k-1] + alpha[k] * dt
//
//   and v_cmd/w_cmd are norm-limited (SAFETY: 0.25 m/s, 2.0 rad/s) before being
//   returned. The position is not integrated: the robot's measured pose closes
//   the spring loop.
//
// Units: M [kg], D [N*s/m], K [N/m]; M_o [kg*m^2], D_o [N*m*s/rad],
// K_o [N*m/rad]; dt [s]. All vectors in BASE-frame axes.
//
// Typical parametrisation used in the experiments (per axis):
//     M = K / wn^2,   D = 2 * xi * sqrt(K * M)
// =============================================================================
#pragma once

#include <vector>
#include <Eigen/Dense>

class AdmittanceController {
public:
    /// @param M_p, K_p_vec, D_p_vec  translational mass [kg], stiffness [N/m],
    ///                               damping [N*s/m] (diagonal, x/y/z)
    /// @param M_o, K_o_vec, D_o_vec  rotational inertia [kg*m^2], stiffness
    ///                               [N*m/rad], damping [N*m*s/rad] (rx/ry/rz)
    /// @param delta_t                control period [s] (2 ms at 500 Hz)
    AdmittanceController(Eigen::Vector3d M_p, Eigen::Vector3d K_p_vec, Eigen::Vector3d D_p_vec,
                         Eigen::Vector3d M_o, Eigen::Vector3d K_o_vec, Eigen::Vector3d D_o_vec,
                         double delta_t);

    /// Sets the commanded (virtual) twist back to zero. Call before starting a
    /// loop, or whenever the robot is stopped externally, so that the next
    /// step() does not resume from a stale velocity.
    void reset_velocities();

    /// Sets the spring equilibrium (x_ref, o_ref) to a UR pose
    /// [x, y, z, rx, ry, rz] in the base frame [m, rad]. The trajectory programs
    /// call this every cycle to move the equilibrium along a path.
    void set_reference(const std::vector<double>& pose);

    /// Cut-off [Hz] of the first-order low-pass applied to the MEASURED TCP
    /// speed before it enters the damping term. Default 12 Hz (see .cpp).
    void set_velocity_filter_fc(double fc);

    /// Fixed damping as a ratio of critical damping on every axis:
    /// D_i = 2 * xi * sqrt(K_i * M_i). Used for the fixed-damping comparison
    /// runs of Section 5.5 (xi = 1, 0.8 and xi_min).
    void set_fixed_damping_ratio(double xi_p, double xi_o);

    /// Parameters of the force-dependent damping law used by step_variable():
    /// D_i(F) = D_min + (D_crit - D_min) * exp(-beta * |F_i|),
    /// D_crit = 2*sqrt(K_i*M_i), D_min = xi_min * D_crit.
    /// @param xi_min_p_ minimum damping ratio, translation [-]
    /// @param beta_p_   decay rate, translation [1/N]
    /// @param xi_min_o_ minimum damping ratio, rotation [-]
    /// @param beta_o_   decay rate, rotation [1/(N*m)]
    void set_variable_damping_params(double xi_min_p_, double beta_p_, double xi_min_o_, double beta_o_);

    /// One admittance step with the CURRENT damping matrices.
    /// @param F_ext         wrench at the tool tip [Fx..Tz] in N, N*m (base axes),
    ///                      already filtered / dead-zoned by the caller
    /// @param current_speed measured TCP twist from RTDE [m/s, rad/s] (base)
    /// @param current_pose  measured TCP pose from RTDE [m, rad] (base)
    /// @return              commanded tip twist [vx..wz] in m/s and rad/s (base)
    std::vector<double> step(const std::vector<double>& F_ext,
                             const std::vector<double>& current_speed,
                             const std::vector<double>& current_pose);

    /// Updates D_p/D_o with the force-dependent law from the current wrench
    /// (see set_variable_damping_params) and also updates the filtered force
    /// derivative that is only logged.
    void update_variable_damping(const std::vector<double>& F_ext);

    /// update_variable_damping(F_ext) followed by step(...). Same inputs/outputs
    /// as step().
    std::vector<double> step_variable(const std::vector<double>& F_ext,
                                      const std::vector<double>& current_speed,
                                      const std::vector<double>& current_pose);

    // Diagonals of the current parameter matrices (for logging).
    Eigen::Vector3d get_M_p() const;   ///< [kg]
    Eigen::Vector3d get_K_p() const;   ///< [N/m]
    Eigen::Vector3d get_D_p() const;   ///< [N*s/m]
    Eigen::Vector3d get_M_o() const;   ///< [kg*m^2]
    Eigen::Vector3d get_K_o() const;   ///< [N*m/rad]
    Eigen::Vector3d get_D_o() const;   ///< [N*m*s/rad]

    /// Low-pass filtered time derivative of the wrench [N/s, N*m/s]
    /// (logged only; it does not enter the control law).
    std::vector<double> get_F_dot_filtered() const;

private:
    Eigen::Matrix3d M_p_inv, K_p, D_p;
    Eigen::Matrix3d M_o_inv, K_o, D_o;
    double dt;

    Eigen::Vector3d p_dot_k, o_dot_k;  // commanded twist (integrator state)
    Eigen::Vector3d p_ref, o_ref;      // spring equilibrium (position, rotation vector)

    // Low-pass state of the measured TCP speed used in the damping term.
    Eigen::Vector3d filtered_p_dot_c = Eigen::Vector3d::Zero();
    Eigen::Vector3d filtered_o_dot_c = Eigen::Vector3d::Zero();

    double fc_vel = 12.0;   // [Hz], see AdmittanceController.cpp
    double alpha_vel;

    // Variable-damping law parameters (defaults = values used in Section 5.5).
    double xi_min_p = 0.25, beta_p = 0.08;   // translation [-], [1/N]
    double xi_min_o = 0.75, beta_o = 0.5;    // rotation    [-], [1/(N*m)]

    std::vector<double> F_ext_prev;
    std::vector<double> F_dot_filtered;
};
