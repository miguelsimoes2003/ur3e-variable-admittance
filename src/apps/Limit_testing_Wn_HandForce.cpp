// =============================================================================
// Limit_testing_Wn_HandForce.cpp -- Natural-frequency (wn) sweep, one axis at a
//                                   time (thesis Section 5.2.1)
//
// For each entry of test_suite only ONE axis is "free" (its own K, wn, xi);
// the other five are "locked" with a stiff spring (1000 N/m translation,
// 100 N*m/rad rotation, wn = 6 rad/s, xi = 1). Each trial lasts 15 s:
//   0-2 s  robot holds still
//   2-6 s  operator pushes the free axis by hand and holds it displaced
//   > 6 s  operator releases; the recovery to the reference is recorded
// The operator presses ENTER between trials.
//
// Signal path: raw flange wrench -> 20 Hz low-pass (hard-coded coefficients
// 0.2222 / 0.7778) -> per-axis dead-zone 2.5 N / 0.2 N*m -> moved to the tip.
//
// Output: data/raw/Wn_Testes/<pos>_RecoveryTest_<axis>_K<K>_Wn<wn>_Xi<100*xi>.csv,
// read by matlab/section_5_2_1_wn_variation.m.
// NOTE: the thesis files in Wn_Testes/ are named "..._RecoveryTest_Wn_<axis>_..."
// (renamed by hand); the MATLAB file pattern accepts both.
// =============================================================================
#define _USE_MATH_DEFINES
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>

#include "admittance_controller.h"
#include "control_utils.h"
#include "robot_config.h"
#include "log_utils.h"
#include "safety.h"

using namespace ur_rtde;
using namespace Eigen;
using control_utils::Vector6d;

std::atomic<bool> keep_running(true);
void signal_handler(int) { keep_running = false; }

struct TelemetryData {
    double time;
    double current_pos;   // TCP pose component of the tested axis [m or rad]
    double target_pos;    // same component at the start
    double current_vel;   // measured TCP speed of the tested axis
    double force_input;   // tip wrench component fed to the controller
};

struct TestParams {
    double K;                  // stiffness of the free axis [N/m or N*m/rad]
    double Wn;                 // natural frequency [rad/s]
    double Xi;                 // damping ratio [-]
    int axis;                  // 0..5 = X, Y, Z, Rx, Ry, Rz
    std::string RobotPosition; // "NormalInercia" or "HighInercia"
    std::string TestType;      // "XYZTest" or "RotationTest" (label only)
};

const double dt = robot_config::kControlPeriod;

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;

    try {
        std::cout << "Connecting to robot..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit
        safety::confirm_workspace_clear();
        std::cout << "Connected!" << std::endl;

        std::vector<double> NormalInercia_q = {
            134.91 * M_PI / 180, -77.08 * M_PI / 180, 52.57 * M_PI / 180,
            -65.51 * M_PI / 180, -90 * M_PI / 180, 357.40 * M_PI / 180
        };

        // Batch as last run (Ry sweep). For translational sweeps use e.g.
        // {150.0, wn, 0.8, 2, "NormalInercia", "XYZTest"} with wn = 2..12.
        std::vector<TestParams> test_suite = {
            {10,  2.0, 0.8, 4, "NormalInercia", "RotationTest"},
            {10,  4.0, 0.8, 4, "NormalInercia", "RotationTest"},
            {10,  6.0, 0.8, 4, "NormalInercia", "RotationTest"},
            {10,  8.0, 0.8, 4, "NormalInercia", "RotationTest"},
            {10, 10.0, 0.8, 4, "NormalInercia", "RotationTest"},
            {10, 12.0, 0.8, 4, "NormalInercia", "RotationTest"},
        };

        std::cout << "\nStarting wn/xi limit batch with " << test_suite.size() << " trials...\n" << std::endl;

        for (size_t test_idx = 0; test_idx < test_suite.size(); ++test_idx) {
            if (!keep_running) break;
            const auto& params = test_suite[test_idx];

            const char* names[] = {"X", "Y", "Z", "Rx", "Ry", "Rz"};
            std::string axis_name = (params.axis >= 0 && params.axis <= 5) ? names[params.axis] : "Unknown";

            std::cout << "======================================================" << std::endl;
            std::cout << "WN TRIAL " << (test_idx + 1) << "/" << test_suite.size()
                      << " -> Axis: " << axis_name << " | K: " << params.K
                      << " | Wn: " << params.Wn << " | Xi: " << params.Xi << std::endl;
            std::cout << "======================================================" << std::endl;

            // 1. Start configuration
            std::vector<double> actual_q = rtde_r.getActualQ();
            if (!control_utils::allclose(actual_q, NormalInercia_q, 0.001)) rtde_c.moveJ(NormalInercia_q, 1.05, 1.4);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));

            // 2. Lock all axes with a stiff spring, then free the tested one.
            double Kp_lock = 1000.0, Wnp_lock = 6.0, Xip_lock = 1.0;
            double Mp_lock = Kp_lock / (Wnp_lock * Wnp_lock);
            double Dp_lock = 2.0 * Xip_lock * std::sqrt(Kp_lock * Mp_lock);

            double Ko_lock = 100.0, Wno_lock = 6.0, Xio_lock = 1.0;
            double Mo_lock = Ko_lock / (Wno_lock * Wno_lock);
            double Do_lock = 2.0 * Xio_lock * std::sqrt(Ko_lock * Mo_lock);

            Vector3d M_p(Mp_lock, Mp_lock, Mp_lock);
            Vector3d K_p(Kp_lock, Kp_lock, Kp_lock);
            Vector3d D_p(Dp_lock, Dp_lock, Dp_lock);
            Vector3d M_o(Mo_lock, Mo_lock, Mo_lock);
            Vector3d K_o(Ko_lock, Ko_lock, Ko_lock);
            Vector3d D_o(Do_lock, Do_lock, Do_lock);

            double M_test = params.K / (params.Wn * params.Wn);
            double D_test = 2.0 * params.Xi * std::sqrt(params.K * M_test);

            if (params.axis >= 0 && params.axis <= 2) {
                M_p[params.axis] = M_test; K_p[params.axis] = params.K; D_p[params.axis] = D_test;
            } else if (params.axis >= 3 && params.axis <= 5) {
                M_o[params.axis - 3] = M_test; K_o[params.axis - 3] = params.K; D_o[params.axis - 3] = D_test;
            }

            AdmittanceController admittance(M_p, K_p, D_p, M_o, K_o, D_o, dt);

            std::vector<double> initial_pose = rtde_r.getActualTCPPose();
            admittance.set_reference(initial_pose);
            rtde_c.zeroFtSensor();

            std::vector<TelemetryData> telemetry_data;
            telemetry_data.reserve(10000);

            std::vector<double> F_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            auto system_start_time = std::chrono::steady_clock::now();
            bool push_phase = false, release_phase = false;

            // 3. Trial (15 s)
            while (keep_running) {
                auto t_start = rtde_c.initPeriod();
                if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY
                double t_elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();

                if (t_elapsed >= 2.0 && t_elapsed <= 6.0) {
                    if (!push_phase) { std::cout << "        -> PUSH NOW and hold the robot displaced!" << std::endl; push_phase = true; }
                } else if (t_elapsed > 6.0) {
                    if (!release_phase) { std::cout << "        -> RELEASE THE ROBOT! Watch the recovery..." << std::endl; release_phase = true; }
                }

                std::vector<double> current_tcp_pose = rtde_r.getActualTCPPose();
                std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
                std::vector<double> current_q = rtde_r.getActualQ();
                std::vector<double> F_raw = rtde_r.getActualTCPForce();

                // 20 Hz low-pass with the rounded coefficients used in the thesis
                // runs (kept inline: 1 - 0.2222 is not bit-identical to 0.7778),
                // followed by the per-axis dead-zone.
                std::vector<double> F_filtered(6, 0.0);
                for (int i = 0; i < 6; ++i) {
                    F_filtered[i] = 0.2222 * F_raw[i] + 0.7778 * F_filtered_prev[i];
                    F_filtered_prev[i] = F_filtered[i];
                }
                control_utils::apply_axis_deadzone(F_filtered, 2.5, 0.2);   // [N], [N*m]

                // Move the wrench to the tool tip.
                Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, robot_config::kToolOffset);
                std::vector<double> F_corrected = control_utils::wrench_at_tcp(F_filtered, r_base);

                control_utils::saturate_wrench(F_corrected, robot_config::kMaxForce, robot_config::kMaxTorque);   // SAFETY

                std::vector<double> v_desired = admittance.step(F_corrected, current_tcp_speed, current_tcp_pose);

                // Tip -> flange; SAFETY: Cartesian saturation 0.25 m/s, 1 rad/s.
                Vector6d v_des_eigen = control_utils::tcp_twist_to_flange(v_desired, r_base);
                control_utils::saturate_twist(v_des_eigen, 0.25, 1.0);

                // DLS; SAFETY: joint saturation 3 rad/s, speedJ acceleration 40 rad/s^2.
                Vector6d qd_target_eigen = control_utils::dls_joint_velocities(current_q, v_des_eigen, 0.02, 0.1).qd;
                control_utils::saturate_joints_if(qd_target_eigen, 3.0);

                std::vector<double> qd_target(qd_target_eigen.data(), qd_target_eigen.data() + 6);
                if (!safety::all_finite(qd_target)) { keep_running = false; break; }   // SAFETY
                rtde_c.speedJ(qd_target, 40, dt);

                if (telemetry_data.size() < telemetry_data.capacity()) telemetry_data.push_back({
                    t_elapsed,
                    current_tcp_pose[params.axis],
                    initial_pose[params.axis],
                    current_tcp_speed[params.axis],
                    F_corrected[params.axis]
                });

                if (t_elapsed >= 15.0) {
                    std::cout << "[Phase 3] Trial completed." << std::endl;
                    break;
                }

                rtde_c.waitPeriod(t_start);
            }

            rtde_c.speedStop();

            // 4. CSV
            std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "Wn_Testes";
            std::filesystem::create_directories(folder);

            std::string filename = params.RobotPosition + "_RecoveryTest_" + axis_name +
                                   "_K" + std::to_string((int)params.K) +
                                   "_Wn" + std::to_string((int)params.Wn) +
                                   "_Xi" + std::to_string((int)(params.Xi * 100)) + ".csv";
            std::filesystem::path path = log_utils::unique_csv_path(folder, filename.substr(0, filename.size() - 4));
            std::ofstream file(path.string());
            file << "Time (s),Actual_" << axis_name << ",Target_" << axis_name << ",Actual_V" << axis_name
                 << ",Force_" << axis_name << "\n";
            for (const auto& log : telemetry_data) {
                file << log.time << "," << log.current_pos << "," << log.target_pos << ","
                     << log.current_vel << "," << log.force_input << "\n";
            }
            file.close();
            std::cout << "[Phase 4] Data saved to: " << path.string() << "\n" << std::endl;

            // Manual pause between trials (operator notes), except after the last one.
            if (test_idx < test_suite.size() - 1) {
                std::cout << "\n------------------------------------------------------" << std::endl;
                std::cout << ">>> TRIAL DONE. The robot is stopped." << std::endl;
                std::cout << ">>> Take your notes and press [ENTER] for the next trial..." << std::endl;
                std::cout << "------------------------------------------------------" << std::endl;
                std::string dummy;
                std::getline(std::cin, dummy);
                std::cout << "\nPreparing the next trial...\n" << std::endl;
            }
        }

        std::cout << "\n=== WHOLE BATCH COMPLETED ===" << std::endl;
        rtde_c.stopScript();

    } catch (const std::exception& e) {
        // SAFETY: see REVIEW_NOTES.md (exception path skips speedStop()).
        std::cerr << "Fatal error: " << e.what() << std::endl;
    }
    return 0;
}
