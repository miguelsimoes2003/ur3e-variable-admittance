// =============================================================================
// control_utils.h -- Building blocks shared by every 500 Hz control loop
//
// Before the cleanup, each experiment program (src/apps/*.cpp) carried its own
// copy of these blocks inside main(). They were extracted here WITHOUT changing
// the arithmetic: every function performs the same floating-point operations in
// the same order as the code it replaced, so the commands sent to the robot are
// bit-for-bit identical. tests/test_refactor_equivalence.cpp checks this against
// verbatim copies of the original inline code.
//
// Data flow of one control cycle (see README, "Control loop"):
//
//   F/T sensor (flange, base axes) --wrench_at_tcp--> wrench at the tool tip
//        --low-pass + dead-zone--> AdmittanceController::step() --> tip twist
//        --tcp_twist_to_flange + saturate_twist--> flange twist
//        --dls_joint_velocities + joint saturation--> speedJ()
//
// Conventions used throughout:
//   * Poses are UR TCP poses [x, y, z, rx, ry, rz]: position in metres and a
//     rotation vector (axis * angle, rad), both expressed in the robot BASE frame.
//   * Wrenches are [Fx, Fy, Fz, Tx, Ty, Tz] in N and N*m, BASE-frame axes
//     (this is what RTDE getActualTCPForce() returns).
//   * Twists are [vx, vy, vz, wx, wy, wz] in m/s and rad/s, BASE-frame axes.
//   * Joint vectors are in rad and rad/s.
// =============================================================================
#pragma once

#include <vector>
#include <Eigen/Dense>

namespace control_utils {

using Vector6d = Eigen::Matrix<double, 6, 1>;

// ---------------------------------------------------------------------------
// Generic helpers
// ---------------------------------------------------------------------------

/// Element-wise |a_i - b_i| <= atol (same semantics as numpy.allclose with
/// rtol = 0). Used to skip the initial moveJ when the robot is already at the
/// start configuration.
/// @param a, b  vectors of equal length (typically joint angles, rad)
/// @param atol  absolute tolerance, same unit as a and b
/// @return false if sizes differ or any element differs by more than atol
bool allclose(const std::vector<double>& a, const std::vector<double>& b, double atol = 0.01);

// ---------------------------------------------------------------------------
// Signal conditioning
// ---------------------------------------------------------------------------

/// Smoothing factor of a first-order low-pass filter discretised with the exact
/// (step-invariant) exponential mapping: alpha = 1 - exp(-2*pi*fc*dt).
/// For dt = 2 ms: fc = 20 Hz -> alpha ~ 0.2222, fc = 12 Hz -> alpha ~ 0.1400.
/// @param fc_hz  cut-off frequency [Hz]
/// @param dt_s   sampling period [s]
double lowpass_alpha(double fc_hz, double dt_s);

/// One step of the first-order low-pass y[k] = alpha*x[k] + (1-alpha)*y[k-1],
/// applied element-wise.
/// @param x      new sample (any unit)
/// @param alpha  smoothing factor from lowpass_alpha()
/// @param state  y[k-1] on input, y[k] on output (filter memory, same size as x)
/// @return       y[k] (copy of the updated state)
std::vector<double> lowpass_update(const std::vector<double>& x, double alpha,
                                   std::vector<double>& state);

/// Per-axis hard dead-zone on a 6-D wrench: components whose magnitude is below
/// the threshold are set to zero, the others are passed unchanged. It removes
/// sensor noise/offset drift that would otherwise make the robot creep while
/// nobody touches it. Applied AFTER the low-pass, on a copy, so the filter
/// state itself is not affected.
/// @param wrench      [Fx..Tz] in N and N*m (modified in place)
/// @param force_thr   threshold for Fx, Fy, Fz [N]
/// @param torque_thr  threshold for Tx, Ty, Tz [N*m]
void apply_axis_deadzone(std::vector<double>& wrench, double force_thr, double torque_thr);

// ---------------------------------------------------------------------------
// Frames and rigid-body transformations
// ---------------------------------------------------------------------------

/// Rotation matrix R_base_tool of a UR pose (rotation-vector part pose[3..5]).
/// Returns the identity when the rotation angle is below 1e-6 rad, to avoid
/// dividing by ~0 when normalising the axis.
Eigen::Matrix3d rotation_from_pose(const std::vector<double>& pose);

/// Tool offset expressed in BASE axes: r_base = R_base_tool * r_tool [m].
/// This is the lever arm from the flange (where the wrench is measured and where
/// the Jacobian ends) to the tool tip.
/// @param pose          current TCP pose (base frame)
/// @param r_tool_offset tip position relative to the flange, TOOL frame [m]
Eigen::Vector3d tool_offset_in_base(const std::vector<double>& pose,
                                    const Eigen::Vector3d& r_tool_offset);

/// Moves a wrench from the flange to the tool tip (both with BASE-frame axes):
///   f_tip = f,   tau_tip = tau - r_base x f.
/// The force is unchanged; only the moment changes with the lever arm.
/// @param wrench_flange [Fx..Tz] at the flange [N, N*m]
/// @param r_base        lever arm flange->tip in base axes [m]
/// @return              [Fx..Tz] at the tool tip [N, N*m]
std::vector<double> wrench_at_tcp(const std::vector<double>& wrench_flange,
                                  const Eigen::Vector3d& r_base);

/// Maps a desired twist of the tool tip to the equivalent flange twist
/// (rigid body, BASE-frame axes):  v_flange = v_tip - w x r_base,  w_flange = w_tip.
/// Needed because ur_kinematics::calculateJacobianUR() ends at the flange; doing
/// it here instead of adding the offset to d6 keeps it valid for any tool offset,
/// not only for offsets along the flange z axis.
/// @param twist_tip [vx..wz] at the tip [m/s, rad/s]
/// @param r_base    lever arm flange->tip in base axes [m]
/// @return          flange twist [m/s, rad/s]
Vector6d tcp_twist_to_flange(const std::vector<double>& twist_tip, const Eigen::Vector3d& r_base);

/// Orientation error e such that R_err = R_ref * R_current^T = AngleAxis(e).
/// e is a rotation vector in BASE axes [rad]. -e is the "displacement" of the
/// current orientation from the reference, which is what the rotational spring
/// of the admittance law acts on and what the programs log as rotation error.
/// Zero-angle inputs use UnitX as a dummy axis (angle 0 -> identity anyway).
/// @param o_current rotation vector of the current pose [rad]
/// @param o_ref     rotation vector of the reference pose [rad]
Eigen::Vector3d orientation_error(const Eigen::Vector3d& o_current, const Eigen::Vector3d& o_ref);

// ---------------------------------------------------------------------------
// Saturation
// ---------------------------------------------------------------------------

/// SAFETY: Cartesian twist saturation, component-wise:
///   v_i <- clamp(v_i, -max_lin, max_lin) for i = 0..2  [m/s]
///   w_i <- clamp(w_i, -max_ang, max_ang) for i = 3..5  [rad/s]
/// Implemented with std::max(-L, std::min(L, x)), as in the original code.
void saturate_twist(Vector6d& twist, double max_lin, double max_ang);

/// SAFETY: wrench saturation before the admittance law, component-wise:
///   F_i <- clamp(F_i, -max_force, max_force)   for i = 0..2  [N]
///   T_i <- clamp(T_i, -max_torque, max_torque) for i = 3..5  [N*m]
/// Bounds the virtual acceleration if the sensor sees a collision or a spike.
/// Same form as the clamp already used by robot_modes and main_adm_var.
void saturate_wrench(std::vector<double>& wrench, double max_force, double max_torque);

/// SAFETY: joint-velocity saturation, clamp(qd_i, -limit, limit) [rad/s],
/// implemented with std::max(-L, std::min(L, x)).
/// NOTE: with this form a NaN input becomes +limit (see REVIEW_NOTES.md).
void saturate_joints_minmax(Vector6d& qd, double limit);

/// SAFETY: joint-velocity saturation, clamp(qd_i, -limit, limit) [rad/s],
/// implemented with two if-statements. Identical to saturate_joints_minmax()
/// for finite inputs; a NaN input stays NaN. Both forms are kept because the
/// original programs used both and the refactor must not change behaviour.
void saturate_joints_if(Vector6d& qd, double limit);

// ---------------------------------------------------------------------------
// Differential inverse kinematics
// ---------------------------------------------------------------------------

/// Result of one Damped-Least-Squares solve.
struct DlsResult {
    Vector6d qd;            ///< joint velocities [rad/s] (not yet saturated)
    double manipulability;  ///< Yoshikawa measure w = sqrt(|det(J J^T)|)
    double lambda;          ///< damping factor actually used
};

/// Damped Least Squares inverse with a manipulability-dependent damping factor:
///
///   qd = J^T (J J^T + lambda^2 I)^-1 * v_flange
///
///   lambda = 0                                    if w >= w_threshold
///   lambda = lambda_max * (1 - w / w_threshold)   if w <  w_threshold
///
/// Far from singularities lambda = 0 and this is the exact inverse, so the
/// commanded twist is tracked without distortion. Close to a singularity
/// (wrist alignment, elbow fully stretched, ...) J J^T becomes ill-conditioned
/// and the exact inverse would ask for huge joint velocities; the lambda^2 I
/// term bounds them, trading a small tracking error for bounded, smooth joint
/// motion. lambda grows linearly so there is no jump when crossing w_threshold.
/// Thesis values: w_threshold = 0.02, lambda_max = 0.1 (Section 5.3.3).
///
/// @param q           joint angles [rad] (6)
/// @param v_flange    desired flange twist, base frame [m/s, rad/s]
/// @param w_threshold manipulability below which damping is switched on [-]
/// @param lambda_max  damping at w = 0 [same unit as J entries, m]
DlsResult dls_joint_velocities(const std::vector<double>& q, const Vector6d& v_flange,
                               double w_threshold, double lambda_max);

/// Damped Least Squares inverse with a CONSTANT damping factor
/// (used only by the filter-validation program, which commands a known motion).
///   qd = J^T (J J^T + lambda^2 I)^-1 * v_flange
Vector6d dls_joint_velocities_fixed(const std::vector<double>& q, const Vector6d& v_flange,
                                    double lambda);

}  // namespace control_utils
