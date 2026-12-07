// =============================================================================
// Stationary_dynamic_Filters.cpp -- F/T sensor and velocity filter validation
//                                   (thesis Section 5.1)
//
// No admittance control here: the robot either stands still (mode 1, zero
// joint velocity) or follows a KNOWN sinusoid along base Z (mode 2) or X
// (mode 3), p(t) = env(t) * 0.03 m * sin(2*pi*0.5 Hz*t). Raw and filtered
// signals are logged side by side so the filters can be evaluated offline:
//   * wrench at the tool tip, first-order low-pass at 20 Hz;
//   * measured TCP speed, first-order low-pass at 12 Hz. The 12 Hz choice is
//     tied to the ~12 Hz resonance of the robot mounting on the aluminium rail
//     (confirmed with a phone accelerometer, Phyphox data in
//     data/raw/Filter_Validation/Phyphox_SineZ); 20 Hz was the alternative
//     discussed.
// The loop timing (dt of every cycle) is logged and checked at the end.
//
// SAFETY: in the dynamic modes the test aborts if the TCP leaves a box around
// the start position (A + 50 mm along the motion axis, 30 mm across).
//
// Output: data/raw/Filter_Validation/Validation_{Static_ZeroVel,Dynamic_SineZ,
// Dynamic_SineX}.csv (an existing file is renamed *_old_<timestamp>), read by
// matlab/section_5_1_filter_validation.m.
// (File renamed from "Sationary_dynamic_Filters.cpp".)
// =============================================================================
#define _USE_MATH_DEFINES
#include <filesystem>
#include <cmath>
#include <Eigen/Dense>
#include <iostream>
#include <iomanip>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <chrono>
#include <ctime>
#include <csignal>
#include <atomic>
#include <algorithm>
#include <Eigen/Geometry>
#include <thread>

#include "control_utils.h"
#include "robot_config.h"
#include "log_utils.h"
#include "safety.h"
#include "ur_kinematics.h"

#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>

using namespace ur_rtde;
using namespace Eigen;
using control_utils::Vector6d;

std::atomic<bool> keep_running(true);
void signal_handler(int) { keep_running = false; }

// Structure to capture raw and filtered states
struct ValidationTelemetry {
    double time;
    std::vector<double> F_raw;       // 6-DOF raw force/torque from sensor
    std::vector<double> F_filt;      // 6-DOF filtered force/torque (20 Hz)
    std::vector<double> V_raw;       // 6-DOF raw Cartesian velocity from encoders
    std::vector<double> V_filt;      // 6-DOF filtered Cartesian velocity (12 Hz)
    std::vector<double> actual_tcp;  // Actual TCP Pose
    std::vector<double> V_cmd;       // 6-DOF Cartesian velocity commanded by this program
    std::vector<double> V_target;    // 6-DOF target TCP speed reported by the robot controller
    double loop_dt;                  // measured period of this cycle [s]
};

// Smooth envelope (0 -> 1 -> 0) applied to the sinusoid so that the commanded
// velocity starts and ends at zero. Without it, v(t) = A*w*cos(w*t) jumps from
// 0 to its peak value (~0.094 m/s) at t = 0, which is a velocity step that
// excites the structural modes of the arm.
double ramp_envelope(double t, double T_total, double T_ramp) {
    if (T_ramp <= 0.0) return 1.0;
    if (t <= 0.0 || t >= T_total) return 0.0;
    if (t < T_ramp)            return 0.5 * (1.0 - std::cos(M_PI * t / T_ramp));
    if (t > T_total - T_ramp)  return 0.5 * (1.0 - std::cos(M_PI * (T_total - t) / T_ramp));
    return 1.0;
}

// Time derivative of ramp_envelope [1/s].
double ramp_envelope_dot(double t, double T_total, double T_ramp) {
    if (T_ramp <= 0.0) return 0.0;
    if (t <= 0.0 || t >= T_total) return 0.0;
    if (t < T_ramp)            return  0.5 * (M_PI / T_ramp) * std::sin(M_PI * t / T_ramp);
    if (t > T_total - T_ramp)  return -0.5 * (M_PI / T_ramp) * std::sin(M_PI * (T_total - t) / T_ramp);
    return 0.0;
}

// If the output file already exists, keep the old one with a time stamp
// instead of overwriting it.
void backup_if_exists(const std::filesystem::path& p) {
    if (!std::filesystem::exists(p)) return;
    std::time_t now = std::time(nullptr);
    std::tm tm_now{};
#ifdef _WIN32
    localtime_s(&tm_now, &now);
#else
    localtime_r(&now, &tm_now);
#endif
    std::ostringstream stamp;
    stamp << std::put_time(&tm_now, "%Y%m%d_%H%M%S");
    std::filesystem::path bak = p.parent_path() /
        (p.stem().string() + "_old_" + stamp.str() + p.extension().string());
    std::filesystem::rename(p, bak);
    std::cout << "Previous file kept as: " << bak.string() << std::endl;
}

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;
    const double dt = robot_config::kControlPeriod;   // 500 Hz control cycle (2 ms)

    // =========================================================================
    // 1. SELECT TEST MODE
    // =========================================================================
    std::cout << "====================================================\n";
    std::cout << "  F/T SENSOR & VELOCITY FILTER VALIDATION TEST      \n";
    std::cout << "====================================================\n";
    std::cout << "Select experiment mode:\n";
    std::cout << "  [1] Static Test (Zero Velocity - Noise Floor Baseline)\n";
    std::cout << "  [2] Dynamic Test (Sinusoidal Motion in Z)\n";
    std::cout << "  [3] Dynamic Test (Sinusoidal Motion in X)\n";
    std::cout << "Enter choice (1, 2 or 3): ";
    int mode_choice = 1;
    std::cin >> mode_choice;
    if (mode_choice < 1 || mode_choice > 3) {
        std::cout << "Invalid choice, using [1] Static Test." << std::endl;
        mode_choice = 1;
    }

    // Axis of the sinusoidal motion (index in the base-frame twist [vx vy vz wx wy wz])
    int sine_axis = -1;                       // -1 = static test
    std::string axis_name = "none";
    if (mode_choice == 2) { sine_axis = 2; axis_name = "Z"; }
    if (mode_choice == 3) { sine_axis = 0; axis_name = "X"; }

    double test_duration = 20.0;
    std::cout << "Enter test duration in seconds [default: 20]: ";
    std::cin >> test_duration;
    if (test_duration <= 0.0) test_duration = 20.0;

    try {
        std::cout << "\nConnecting to UR3e at " << ROBOT_IP << "..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit
        safety::confirm_workspace_clear(true);
        std::cout << "Connected successfully!\n" << std::endl;

        // Baseline safe test configuration
        std::vector<double> Home_q = {
            156.78 * M_PI / 180.0, -91.42 * M_PI / 180.0,  91.51 * M_PI / 180.0,
            -89.47 * M_PI / 180.0, -87.37 * M_PI / 180.0,  31.00 * M_PI / 180.0
        };

        std::vector<double> actual_q = rtde_r.getActualQ();
        if (!control_utils::allclose(actual_q, Home_q, 0.005)) {
            std::cout << "Moving robot to standardized validation pose..." << std::endl;
            rtde_c.moveJ(Home_q, 1.0, 0.8);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        // Let the arm settle after moveJ before zeroing the sensor
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        // Tare F/T sensor prior to data logging
        rtde_c.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // =========================================================================
        // 2. DISCRETE FILTER CONFIGURATION (EXACT EXPONENTIAL TRANSFORMATION)
        // =========================================================================
        // Force Filter: 20 Hz Cutoff
        const double fc_forca = 20.0;
        const double alpha_forca = control_utils::lowpass_alpha(fc_forca, dt); // ~0.2222
        std::vector<double> F_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

        // Velocity Filter: 12 Hz Cutoff
        const double fc_vel = 12.0;
        const double alpha_vel = control_utils::lowpass_alpha(fc_vel, dt);     // ~0.1400
        std::vector<double> V_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

        // Tool wrench lever-arm offset
        const Vector3d r_tool_offset = robot_config::kToolOffset;

        // Sinusoid parameters for Options 2 (Z) and 3 (X), base frame
        // p(t) = env(t) * A * sin(2*pi*f*t), v(t) = dp/dt -> amplitude: 0.03 m, freq: 0.5 Hz
        const double A_sin = 0.03;      // 3 cm motion amplitude
        const double freq_sin = 0.5;    // 0.5 Hz oscillation
        const double omega_sin = 2.0 * M_PI * freq_sin;
        const double T_ramp = std::min(1.0, test_duration / 4.0); // smooth start/stop [s]

        // Safety: abort if the TCP leaves a box around the start position
        const double max_excursion = A_sin + 0.05;     // [m] along the moving axis (80 mm)
        const double max_cross     = 0.03;             // [m] along the other two axes (30 mm)
        std::vector<double> start_tcp = rtde_r.getActualTCPPose();

        std::vector<ValidationTelemetry> telemetry_data;
        telemetry_data.reserve(static_cast<size_t>(test_duration * 550));

        std::cout << ">>> Running Test Mode " << mode_choice;
        if (sine_axis >= 0) std::cout << " (sinusoid along " << axis_name << ")";
        std::cout << " for " << test_duration << " s... <<<" << std::endl;

        auto system_start_time = std::chrono::steady_clock::now();
        auto prev_cycle_time = system_start_time;
        const std::vector<double> zero_qd = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        bool safety_abort = false;

        while (keep_running) {
            auto t_start = rtde_c.initPeriod();
            if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY

            auto current_time = std::chrono::steady_clock::now();
            double t_elapsed = std::chrono::duration<double>(current_time - system_start_time).count();
            double loop_dt   = std::chrono::duration<double>(current_time - prev_cycle_time).count();
            prev_cycle_time = current_time;

            if (t_elapsed >= test_duration) {
                std::cout << "\nTest time completed." << std::endl;
                break;
            }

            // -------------------------------------------------------------
            // Read Raw Sensor Data
            // -------------------------------------------------------------
            std::vector<double> current_tcp_pose  = rtde_r.getActualTCPPose();
            std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
            std::vector<double> target_tcp_speed  = rtde_r.getTargetTCPSpeed();
            std::vector<double> current_q = rtde_r.getActualQ();
            std::vector<double> F_raw = rtde_r.getActualTCPForce();

            // -------------------------------------------------------------
            // Transform Raw Wrench to Tip (TCP)
            // -------------------------------------------------------------
            Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, r_tool_offset);
            std::vector<double> F_TCP = control_utils::wrench_at_tcp(F_raw, r_base);

            // -------------------------------------------------------------
            // Apply Exponential Filters
            // -------------------------------------------------------------
            std::vector<double> F_filt = control_utils::lowpass_update(F_TCP, alpha_forca, F_filtered_prev);
            std::vector<double> V_filt = control_utils::lowpass_update(current_tcp_speed, alpha_vel, V_filtered_prev);

            // -------------------------------------------------------------
            // Safety box check (dynamic modes)
            // -------------------------------------------------------------
            if (sine_axis >= 0) {
                for (int i = 0; i < 3; ++i) {
                    double d = std::abs(current_tcp_pose[i] - start_tcp[i]);
                    double lim = (i == sine_axis) ? max_excursion : max_cross;
                    if (d > lim) {
                        std::cerr << "\n[SAFETY] TCP left the allowed box on axis " << i
                                  << " (" << d * 1000.0 << " mm). Stopping." << std::endl;
                        safety_abort = true;
                    }
                }
                if (safety_abort) break;
            }

            // -------------------------------------------------------------
            // Motion Command Dispatcher
            // -------------------------------------------------------------
            std::vector<double> v_cmd = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

            if (sine_axis >= 0) {
                // Smooth sine velocity profile along the selected base axis (Z or X)
                // Desired displacement p(t) = env(t) * A * sin(w t), centred on the start
                // position; the commanded velocity is its exact derivative, so the motion
                // starts and ends at rest and stays within +/- A of the start point.
                // (Multiplying the velocity cos(w t) by env(t) instead shifts the centre
                //  of the oscillation by about 24 mm.)
                double env     = ramp_envelope(t_elapsed, test_duration, T_ramp);
                double env_dot = ramp_envelope_dot(t_elapsed, test_duration, T_ramp);
                v_cmd[sine_axis] = A_sin * (env_dot * std::sin(omega_sin * t_elapsed)
                                            + env * omega_sin * std::cos(omega_sin * t_elapsed));

                // Map the Cartesian twist to joints with a constant small DLS
                // damping (0.005): the path is known and far from singularities,
                // the damping only guards against an unexpected one.
                Vector6d v_des_eigen = Map<Vector6d>(v_cmd.data());
                Vector6d qd_eigen = control_utils::dls_joint_velocities_fixed(current_q, v_des_eigen, 0.005);

                // SAFETY: joint velocity clamping, 1 rad/s
                control_utils::saturate_joints_minmax(qd_eigen, 1.0);

                std::vector<double> qd_target(qd_eigen.data(), qd_eigen.data() + 6);
                if (!safety::all_finite(qd_target)) { keep_running = false; break; }   // SAFETY
                rtde_c.speedJ(qd_target, 4.0, dt);
            } else {
                // Mode 1: Static zero-velocity command.
                // speedJ with zero velocity (instead of speedStop every cycle) keeps the
                // loop at 500 Hz. speedStop() blocks for several ms, so the old static
                // trial was logged at only ~63 Hz instead of 500 Hz.
                rtde_c.speedJ(zero_qd, 4.0, dt);
            }

            // -------------------------------------------------------------
            // Log Telemetry Sample
            // -------------------------------------------------------------
            if (telemetry_data.size() < telemetry_data.capacity()) telemetry_data.push_back({
                t_elapsed,
                F_TCP,
                F_filt,
                current_tcp_speed,
                V_filt,
                current_tcp_pose,
                v_cmd,
                target_tcp_speed,
                loop_dt
            });

            rtde_c.waitPeriod(t_start);
        }

        // Clean termination
        rtde_c.speedStop();
        rtde_c.stopScript();

        // -------------------------------------------------------------
        // Loop timing report
        // -------------------------------------------------------------
        if (telemetry_data.size() > 1) {
            double sum_dt = 0.0, max_dt = 0.0;
            size_t late = 0;
            for (size_t k = 1; k < telemetry_data.size(); ++k) {
                double d = telemetry_data[k].loop_dt;
                sum_dt += d;
                max_dt = std::max(max_dt, d);
                if (d > 1.25 * dt) ++late;
            }
            double mean_dt = sum_dt / static_cast<double>(telemetry_data.size() - 1);
            std::cout << "\nLoop timing: mean dt = " << mean_dt * 1000.0 << " ms ("
                      << 1.0 / mean_dt << " Hz), max dt = " << max_dt * 1000.0 << " ms, "
                      << late << " late cycles (> " << 1.25 * dt * 1000.0 << " ms)." << std::endl;
            if (mean_dt > 1.1 * dt) {
                std::cout << "[WARNING] The loop did not run at 500 Hz. Check the data before using it." << std::endl;
            }
        }
        if (safety_abort) {
            std::cout << "[WARNING] Test aborted by the safety box. The data are saved but incomplete." << std::endl;
        }

        // =========================================================================
        // 3. WRITE CSV DATASET
        // =========================================================================
        std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "Filter_Validation";
        std::filesystem::create_directories(folder);

        std::string filename;
        if (mode_choice == 1)      filename = "Validation_Static_ZeroVel.csv";
        else if (mode_choice == 2) filename = "Validation_Dynamic_SineZ.csv";
        else                       filename = "Validation_Dynamic_SineX.csv";

        std::filesystem::path full_path = folder / filename;
        backup_if_exists(full_path);
        std::ofstream csv(full_path.string());

        // Standardized headers matching the thesis MATLAB validation scripts
        // (new columns are appended at the end, so older scripts still work)
        csv << "Time,"
            << "Fx_raw,Fy_raw,Fz_raw,Tx_raw,Ty_raw,Tz_raw,"
            << "Fx_filt,Fy_filt,Fz_filt,Tx_filt,Ty_filt,Tz_filt,"
            << "Actual_VX,Actual_VY,Actual_VZ,Actual_VRx,Actual_VRy,Actual_VRz,"
            << "Actual_V_Filt_X,Actual_V_Filt_Y,Actual_V_Filt_Z,"
            << "Actual_V_Filt_Rx,Actual_V_Filt_Ry,Actual_V_Filt_Rz,"
            << "ActX,ActY,ActZ,ActRx,ActRy,ActRz,"
            << "Cmd_VX,Cmd_VY,Cmd_VZ,Cmd_VRx,Cmd_VRy,Cmd_VRz,"
            << "Target_VX,Target_VY,Target_VZ,Target_VRx,Target_VRy,Target_VRz,"
            << "Loop_dt\n";

        for (const auto& row : telemetry_data) {
            csv << std::fixed << std::setprecision(5) << row.time << ","
                << row.F_raw[0] << "," << row.F_raw[1] << "," << row.F_raw[2] << ","
                << row.F_raw[3] << "," << row.F_raw[4] << "," << row.F_raw[5] << ","
                << row.F_filt[0] << "," << row.F_filt[1] << "," << row.F_filt[2] << ","
                << row.F_filt[3] << "," << row.F_filt[4] << "," << row.F_filt[5] << ","
                << row.V_raw[0] << "," << row.V_raw[1] << "," << row.V_raw[2] << ","
                << row.V_raw[3] << "," << row.V_raw[4] << "," << row.V_raw[5] << ","
                << row.V_filt[0] << "," << row.V_filt[1] << "," << row.V_filt[2] << ","
                << row.V_filt[3] << "," << row.V_filt[4] << "," << row.V_filt[5] << ","
                << row.actual_tcp[0] << "," << row.actual_tcp[1] << "," << row.actual_tcp[2] << ","
                << row.actual_tcp[3] << "," << row.actual_tcp[4] << "," << row.actual_tcp[5] << ","
                << row.V_cmd[0] << "," << row.V_cmd[1] << "," << row.V_cmd[2] << ","
                << row.V_cmd[3] << "," << row.V_cmd[4] << "," << row.V_cmd[5] << ","
                << row.V_target[0] << "," << row.V_target[1] << "," << row.V_target[2] << ","
                << row.V_target[3] << "," << row.V_target[4] << "," << row.V_target[5] << ","
                << std::setprecision(6) << row.loop_dt << "\n";
        }
        csv.close();

        std::cout << "\nData recorded to: " << full_path.string() << std::endl;

    } catch (const std::exception& e) {
        // SAFETY: see REVIEW_NOTES.md (exception path skips speedStop()).
        std::cerr << "Fatal Error: " << e.what() << std::endl;
    }
    return 0;
}
