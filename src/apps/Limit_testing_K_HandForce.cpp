// =============================================================================
// Limit_testing_K_HandForce.cpp -- Recovery trials with hand-applied force,
//                                  one tested axis at a time
//                                  (thesis Section 5.2.3 damping-ratio sweep;
//                                   the same program, with other test_suite
//                                   values, produced the stiffness sweep of 5.2.2)
//
// For each entry of test_suite the tested axis gets (K, wn, xi); the other axes
// are "locked" with K = 2000, wn = 6 rad/s, xi = 1. Each trial lasts 13 s:
//   0-2 s   robot holds still
//   2-7 s   operator pushes the tested axis and keeps the force constant,
//           helped by the force bar on the console
//   > 7 s   operator releases; the recovery is recorded
// The operator presses ENTER between trials.
//
// Signal path: raw flange wrench -> moved to the tool tip -> 20 Hz low-pass ->
// per-axis dead-zone 2.5 N / 0.2 N*m. The measured speed is also low-passed at
// 12 Hz here, but only for logging (the controller filters it internally).
//
// Output: data/raw/Xi_Teste/<pos>_RecoveryTest_Xi_<axis>_K<K>_Wn<wn>_Xi<100*xi>.csv,
// read by matlab/section_5_2_3_xi_variation.m (and, for the K sweep,
// data/raw/Limit_testing_K_Recovery_finalizado/ by section_5_2_2_k_variation.m).
// =============================================================================
#define _USE_MATH_DEFINES
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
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

// Logged for system identification (tfest) of the tested axis.
struct TelemetryData {
    double time;
    double current_pos;           // position [m] or rotation displacement [rad] of the tested axis
    double target_pos;            // start position [m] (0 for rotations)
    double current_vel;           // measured TCP speed of the tested axis
    double current_vel_filtered;  // same, 12 Hz low-pass
    double cmd_speed;             // admittance output (tip twist) of the tested axis
    double force_input;           // tip wrench fed to the controller
    double raw_force_input;       // raw flange wrench
    std::vector<double> actual_qd;   // measured joint velocities [rad/s]
    std::vector<double> target_qd;   // commanded joint velocities [rad/s]
};

struct TestParams {
    double K;                  // stiffness of the tested axis [N/m or N*m/rad]
    double Wn;                 // natural frequency [rad/s]
    double Xi;                 // damping ratio [-]
    int axis;                  // 0..5 = X, Y, Z, Rx, Ry, Rz
    std::string RobotPosition; // "NormalInercia" or "HighInercia"
    std::string TestType;      // label only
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

        // Start configurations per tested axis [rad]. The wrist is oriented so
        // that the tested direction is easy to push by hand.
        std::vector<double> NormalInercia_q = {
            134.91 * M_PI / 180, -77.08 * M_PI / 180, 52.57 * M_PI / 180,
            -65.51 * M_PI / 180, -90 * M_PI / 180, 357.40 * M_PI / 180
        };
        std::vector<double> NormalInercia_q_x = {
            56.67 * M_PI / 180, -88.91 * M_PI / 180, 73.45 * M_PI / 180,
            -74.56 * M_PI / 180, -90 * M_PI / 180, 278.45 * M_PI / 180
        };
        std::vector<double> NormalInercia_q_y = {
            134.91 * M_PI / 180, -77.08 * M_PI / 180, 52.57 * M_PI / 180,
            -65.51 * M_PI / 180, -90 * M_PI / 180, 357.40 * M_PI / 180
        };
        std::vector<double> NormalInercia_q_z = {
            133.23 * M_PI / 180, -73.93 * M_PI / 180, 108.89 * M_PI / 180,
            -124.98 * M_PI / 180, -90 * M_PI / 180, 355.40 * M_PI / 180
        };
        std::vector<double> NormalInercia_q_ry = {
            133.23 * M_PI / 180, -73.93 * M_PI / 180, 108.89 * M_PI / 180,
            -124.98 * M_PI / 180, -90 * M_PI / 180, 222.9 * M_PI / 180
        };
        std::vector<double> HighInercia_q = {
            134.47 * M_PI / 180, -47.83 * M_PI / 180, 50.27 * M_PI / 180,
            -92.45 * M_PI / 180, -90 * M_PI / 180, 0 * M_PI / 180
        };

        // Batch as last run for the thesis (K = 2000 on Y, wn = 8, xi = 1).
        std::vector<TestParams> test_suite = {
            {2000, 8.0, 1, 1, "NormalInercia"},
        };

        std::cout << "\nStarting recovery (spring) batch with " << test_suite.size() << " trials...\n" << std::endl;

        for (size_t test_idx = 0; test_idx < test_suite.size(); ++test_idx) {
            if (!keep_running) break;
            const auto& params = test_suite[test_idx];

            const char* names[] = {"X", "Y", "Z", "Rx", "Ry", "Rz"};
            std::string axis_name = (params.axis >= 0 && params.axis <= 5) ? names[params.axis] : "Unknown";

            std::cout << "======================================================" << std::endl;
            std::cout << "SPRING TRIAL " << (test_idx + 1) << "/" << test_suite.size()
                      << " -> Axis: " << axis_name << " | K: " << params.K
                      << " | Wn: " << params.Wn << " | Xi: " << params.Xi << std::endl;
            std::cout << "======================================================" << std::endl;

            // 1. Start configuration for the tested axis
            std::vector<double> target_q;
            if (params.RobotPosition == "HighInercia") {
                target_q = HighInercia_q;
            } else {
                if      (params.axis == 0) target_q = NormalInercia_q_x;
                else if (params.axis == 1) target_q = NormalInercia_q_y;
                else if (params.axis == 2) target_q = NormalInercia_q_z;
                else if (params.axis == 3) target_q = NormalInercia_q;
                else if (params.axis == 4) target_q = NormalInercia_q_ry;
                else if (params.axis == 5) target_q = NormalInercia_q_z;
                else                       target_q = NormalInercia_q;
            }
            std::vector<double> actual_q = rtde_r.getActualQ();
            if (!control_utils::allclose(actual_q, target_q, 0.001)) rtde_c.moveJ(target_q, 1.05, 1.4);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));

            // 2. Lock every axis with a stiff spring, then open the tested axis.
            double Kp_lock = 2000.0, Wnp_lock = 6.0, Xip_lock = 1.0;
            double Mp_lock = Kp_lock / (Wnp_lock * Wnp_lock);
            double Dp_lock = 2.0 * Xip_lock * std::sqrt(Kp_lock * Mp_lock);

            double Ko_lock = 2000.0, Wno_lock = 6.0, Xio_lock = 1.0;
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
                // Rotational trial: only the tested axis is opened, as in the
                // translational case and in Limit_testing_Wn_HandForce.
                // (An earlier "XY" variant also opened index axis-2, which is out
                // of range for Rz; fixed after the thesis, REVIEW_NOTES.md #6.)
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
            int print_counter = 0;

            double alpha_forca = control_utils::lowpass_alpha(20.0, dt);   // force filter, 20 Hz (~0.2222)
            std::vector<double> V_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            double alpha_vel = control_utils::lowpass_alpha(12.0, dt);     // speed filter, 12 Hz (~0.1400), logging only

            // 3. Trial (13 s)
            while (keep_running) {
                auto t_start = rtde_c.initPeriod();
                if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY
                double t_elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();

                if (t_elapsed >= 2.0 && t_elapsed <= 7.0) {
                    if (!push_phase) {
                        std::cout << "\n\n>>> PHASE: PUSH NOW and use the bar to keep the force constant! <<<" << std::endl;
                        push_phase = true;
                    }
                } else if (t_elapsed > 7.0) {
                    if (!release_phase) {
                        std::cout << "\n\n>>> PHASE: RELEASE THE ROBOT! Recording the recovery... <<<" << std::endl;
                        release_phase = true;
                    }
                }

                std::vector<double> current_tcp_pose = rtde_r.getActualTCPPose();
                std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
                std::vector<double> current_q = rtde_r.getActualQ();
                std::vector<double> F_raw = rtde_r.getActualTCPForce();

                std::vector<double> current_vel_filtered = control_utils::lowpass_update(current_tcp_speed, alpha_vel, V_filtered_prev);

                // Wrench to the tool tip, then low-pass and dead-zone.
                Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, robot_config::kToolOffset);
                std::vector<double> F_TCP = control_utils::wrench_at_tcp(F_raw, r_base);
                std::vector<double> F_corrected = control_utils::lowpass_update(F_TCP, alpha_forca, F_filtered_prev);
                control_utils::apply_axis_deadzone(F_corrected, 2.5, 0.2);   // [N], [N*m]

                // Console force bar for the tested axis (20 Hz, push phase only).
                if (t_elapsed >= 2.0 && t_elapsed <= 7.0) {
                    print_counter++;
                    if (print_counter % 25 == 0) {
                        double current_test_force = F_corrected[params.axis];
                        double max_force_scale = 30.0;
                        int bar_width = 40;
                        double force_ratio = std::min(1.0, std::abs(current_test_force) / max_force_scale);
                        int filled_width = static_cast<int>(force_ratio * bar_width);
                        std::cout << "\r\033[2K" << "[Force " << axis_name << "] "
                                  << std::string(filled_width, '|') << std::string(bar_width - filled_width, ' ')
                                  << " | " << std::fixed << std::setprecision(1) << current_test_force << " N" << std::flush;
                    }
                }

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

                std::vector<double> current_qd = rtde_r.getActualQd();

                // Displacement of the tested axis, with the same sign as the force:
                // translation = absolute position (target = start position);
                // rotation = rotation vector from the start orientation (target = 0).
                double actual_pos_log = 0.0;
                double target_pos_log = 0.0;
                if (params.axis < 3) {
                    actual_pos_log = current_tcp_pose[params.axis];
                    target_pos_log = initial_pose[params.axis];
                } else {
                    Vector3d o_c(current_tcp_pose[3], current_tcp_pose[4], current_tcp_pose[5]);
                    Vector3d o_ref(initial_pose[3], initial_pose[4], initial_pose[5]);
                    Vector3d rot_displacement = -control_utils::orientation_error(o_c, o_ref);
                    actual_pos_log = rot_displacement[params.axis - 3];
                    target_pos_log = 0.0;
                }

                if (telemetry_data.size() < telemetry_data.capacity()) telemetry_data.push_back({
                    t_elapsed, actual_pos_log, target_pos_log,
                    current_tcp_speed[params.axis], current_vel_filtered[params.axis],
                    v_desired[params.axis], F_corrected[params.axis], F_raw[params.axis],
                    current_qd, qd_target
                });

                if (t_elapsed >= 13.0) {
                    std::cout << "\n[Phase 3] Trial completed." << std::endl;
                    break;
                }

                rtde_c.waitPeriod(t_start);
            }

            rtde_c.speedStop();

            // 4. CSV
            std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "Xi_Teste";
            std::filesystem::create_directories(folder);

            // K written without trailing zeros, '.' replaced by '_' (e.g. 4.5 -> "4_5").
            std::ostringstream k_stream;
            k_stream << params.K;
            std::string k_str = k_stream.str();
            std::replace(k_str.begin(), k_str.end(), '.', '_');

            std::string filename = params.RobotPosition + "_RecoveryTest_Xi_" + axis_name +
                                   "_K" + k_str +
                                   "_Wn" + std::to_string((int)params.Wn) +
                                   "_Xi" + std::to_string((int)(params.Xi * 100)) + ".csv";
            std::filesystem::path path = log_utils::unique_csv_path(folder, filename.substr(0, filename.size() - 4));
            std::ofstream file(path.string());

            file << "Time(s),Actual_" << axis_name
                 << ",Target_" << axis_name
                 << ",Actual_V" << axis_name
                 << ",Actual_V_Filtered" << axis_name
                 << ",Cmd_V" << axis_name
                 << ",CorrectedForce_" << axis_name
                 << ",RawForce_" << axis_name
                 << ",Act_Qd_0,Act_Qd_1,Act_Qd_2,Act_Qd_3,Act_Qd_4,Act_Qd_5"
                 << ",Cmd_Qd_0,Cmd_Qd_1,Cmd_Qd_2,Cmd_Qd_3,Cmd_Qd_4,Cmd_Qd_5\n";
            for (const auto& log : telemetry_data) {
                file << log.time << "," << log.current_pos << "," << log.target_pos << ","
                     << log.current_vel << "," << log.current_vel_filtered << "," << log.cmd_speed << ","
                     << log.force_input << "," << log.raw_force_input << ",";
                for (int i = 0; i < 6; ++i) file << log.actual_qd[i] << ",";
                for (int i = 0; i < 5; ++i) file << log.target_qd[i] << ",";
                file << log.target_qd[5] << "\n";
            }
            file.close();
            std::cout << "[Phase 4] Data saved to: " << path.string() << "\n" << std::endl;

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
