// =============================================================================
// Limit_testing_K_ZeroForce.cpp -- Coupled 6-DOF static trials without contact
//                                  (thesis Section 5.3.1, static compliance /
//                                  drift with nobody touching the robot)
//
// Runs a batch of 7.5 s trials automatically (no operator input). In each trial
// all six axes are active with the same Kp (translation) and Ko (rotation) and
// the robot is left alone: the logged deviation from the start pose shows how
// much the controller drifts / chatters for each stiffness, driven only by
// sensor noise and offsets.
//   'p' trials: Kp varied, Ko = 100 N*m/rad
//   'o' trials: Ko varied, Kp = 2000 N/m
// M and D per axis: M = K / wn^2, D = 2 xi sqrt(K M), wn = 6 rad/s, xi = 1.
//
// Signal path: raw flange wrench -> 20 Hz low-pass -> moved to the tool tip
// (no dead-zone). The measured TCP speed goes to step() unfiltered (the
// controller filters it at 12 Hz, as in every other program); the 12 Hz copy
// computed here is only logged.
// NOTE: the thesis data in Limit_testing_Coupled/ were recorded with the speed
// filtered twice (here and in step()), and with the raw speed in the
// Actual_V_Filt_* columns. Both were corrected after the thesis
// (REVIEW_NOTES.md #7, #8), so new runs are not bit-identical to those data.
//
// Output: data/raw/Limit_testing_Coupled/<pos>_<test>_Kp<..>_Ko<..>.csv,
// read by matlab/section_5_3_1_coupled_stiffness.m.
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

struct TestParams {
    std::string test_name;   // part of the file name, e.g. "Ensaio_Acoplado_Estatico_o3"
    double K_p;              // translational stiffness, all three axes [N/m]
    double K_o;              // rotational stiffness, all three axes [N*m/rad]
    double Wn;               // natural frequency [rad/s]
    double Xi;               // damping ratio [-]
    std::string pos_name;    // "NormalInercia" or "HighInercia" start configuration
};

struct TelemetryData {
    double time;
    std::vector<double> current_pos;       // x, y, z [m] and rotation displacement from start [rad]
    std::vector<double> target_pos;        // start position [m] and 0 for rotations
    std::vector<double> raw_tcp_pose;      // absolute TCP pose [m, rad]
    std::vector<double> current_vel;       // measured TCP twist (unfiltered)
    std::vector<double> current_vel_filtered;  // same, 12 Hz low-pass (logging only)
    std::vector<double> cmd_speed;         // admittance output (tip twist)
    std::vector<double> force_input;       // tip wrench fed to the controller
    std::vector<double> raw_force_input;   // raw flange wrench
    std::vector<double> actual_qd;
    std::vector<double> target_qd;
};

const double dt = robot_config::kControlPeriod;

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;

    // Batch as last run for the thesis (o3 series: Ko sweep, then p3 series: Kp sweep).
    std::vector<TestParams> test_suite = {
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  1.4, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  1.8, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  2.2, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  2.6, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  3.0, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  3.4, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  3.8, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  4.2, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  4.4, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  4.6, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  5.0, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  5.4, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_o3", 2000.0,  6.2, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",   50.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  100.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  140.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  180.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  200.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  220.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  240.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  260.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  300.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3",  500.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3", 1000.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3", 1500.0,  100, 6.0, 1.0, "NormalInercia"},
        {"Ensaio_Acoplado_Estatico_p3", 2000.0,  100, 6.0, 1.0, "NormalInercia"}
    };

    try {
        std::cout << "Connecting to the UR3e..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit
        safety::confirm_workspace_clear();
        std::cout << "Connected!" << std::endl;

        // Start configurations [rad]
        std::vector<double> NormalInercia_q = {
            134.91 * M_PI / 180, -77.08 * M_PI / 180, 52.57 * M_PI / 180,
            -65.51 * M_PI / 180, -90 * M_PI / 180, 357.40 * M_PI / 180
        };
        std::vector<double> HighInercia_q = {
            134.10 * M_PI / 180, -29.46 * M_PI / 180, 29.1 * M_PI / 180,
            -89.62 * M_PI / 180, -90 * M_PI / 180, 359.35 * M_PI / 180
        };

        for (size_t test_idx = 0; test_idx < test_suite.size(); ++test_idx) {
            if (!keep_running) break;
            const auto& params = test_suite[test_idx];

            std::cout << "\n======================================================" << std::endl;
            std::cout << "STATIC TRIAL [" << test_idx + 1 << "/" << test_suite.size() << "]" << std::endl;
            std::cout << "Parameters: Kp = " << params.K_p << " | Ko = " << params.K_o << std::endl;
            std::cout << "======================================================" << std::endl;

            // Go to the start configuration only if not already there.
            std::vector<double> actual_q = rtde_r.getActualQ();
            if (params.pos_name == "HighInercia") {
                if (!control_utils::allclose(actual_q, HighInercia_q, 0.001)) rtde_c.moveJ(HighInercia_q, 1.05, 1.4);
            } else {
                if (!control_utils::allclose(actual_q, NormalInercia_q, 0.001)) rtde_c.moveJ(NormalInercia_q, 1.05, 1.4);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(500));

            double M_p_val = params.K_p / (params.Wn * params.Wn);
            double D_p_val = 2.0 * params.Xi * std::sqrt(params.K_p * M_p_val);
            double M_o_val = params.K_o / (params.Wn * params.Wn);
            double D_o_val = 2.0 * params.Xi * std::sqrt(params.K_o * M_o_val);

            Vector3d M_p(M_p_val, M_p_val, M_p_val);
            Vector3d K_p(params.K_p, params.K_p, params.K_p);
            Vector3d D_p(D_p_val, D_p_val, D_p_val);
            Vector3d M_o(M_o_val, M_o_val, M_o_val);
            Vector3d K_o(params.K_o, params.K_o, params.K_o);
            Vector3d D_o(D_o_val, D_o_val, D_o_val);

            AdmittanceController admittance(M_p, K_p, D_p, M_o, K_o, D_o, dt);

            std::vector<double> initial_pose = rtde_r.getActualTCPPose();
            admittance.set_reference(initial_pose);
            rtde_c.zeroFtSensor();

            std::vector<TelemetryData> telemetry_data;
            telemetry_data.reserve(5500);

            std::vector<double> F_filtered_prev(6, 0.0);
            std::vector<double> V_filtered_prev(6, 0.0);
            double alpha_forca = control_utils::lowpass_alpha(20.0, dt);   // force filter, 20 Hz
            double alpha_vel   = control_utils::lowpass_alpha(12.0, dt);   // speed filter, 12 Hz

            auto system_start_time = std::chrono::steady_clock::now();
            int print_counter = 0;

            while (keep_running) {
                auto t_start = rtde_c.initPeriod();
                if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY
                double t_elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();

                std::vector<double> current_tcp_pose = rtde_r.getActualTCPPose();
                std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
                std::vector<double> current_q = rtde_r.getActualQ();
                std::vector<double> F_raw = rtde_r.getActualTCPForce();

                // Filter the flange wrench and the measured speed.
                std::vector<double> F_filtered = control_utils::lowpass_update(F_raw, alpha_forca, F_filtered_prev);
                std::vector<double> current_vel_filtered = control_utils::lowpass_update(current_tcp_speed, alpha_vel, V_filtered_prev);

                // Move the filtered wrench to the tool tip.
                Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, robot_config::kToolOffset);
                std::vector<double> F_corrected = control_utils::wrench_at_tcp(F_filtered, r_base);

                print_counter++;
                if (print_counter % 250 == 0) {   // every 0.5 s
                    std::cout << "\r\033[2KRecording static data... " << std::fixed << std::setprecision(1)
                              << t_elapsed << "s / 7.5s" << std::flush;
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

                // Logged deviation: position directly; rotation as the rotation
                // vector from the start orientation to the current one.
                std::vector<double> actual_pos_log(6, 0.0);
                std::vector<double> target_pos_log(6, 0.0);
                for (int i = 0; i < 3; ++i) {
                    actual_pos_log[i] = current_tcp_pose[i];
                    target_pos_log[i] = initial_pose[i];
                }
                Vector3d o_c(current_tcp_pose[3], current_tcp_pose[4], current_tcp_pose[5]);
                Vector3d o_ref(initial_pose[3], initial_pose[4], initial_pose[5]);
                Vector3d rot_displacement = -control_utils::orientation_error(o_c, o_ref);
                for (int i = 0; i < 3; ++i) {
                    actual_pos_log[3 + i] = rot_displacement[i];
                    target_pos_log[3 + i] = 0.0;
                }

                if (telemetry_data.size() < telemetry_data.capacity()) telemetry_data.push_back({
                    t_elapsed, actual_pos_log, target_pos_log, current_tcp_pose, current_tcp_speed, current_vel_filtered,
                    v_desired, F_corrected, F_raw, current_qd, qd_target
                });

                if (t_elapsed >= 7.5) {
                    std::cout << "\n[OK] 7.5 s completed." << std::endl;
                    break;
                }

                rtde_c.waitPeriod(t_start);
            }

            rtde_c.speedStop();

            // ---------------- CSV ----------------
            std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "Limit_testing_Coupled";
            std::filesystem::create_directories(folder);

            std::stringstream ss_k_p, ss_k_o;
            ss_k_p << std::fixed << std::setprecision(1) << params.K_p;
            ss_k_o << std::fixed << std::setprecision(1) << params.K_o;
            std::string str_kp = ss_k_p.str(); std::replace(str_kp.begin(), str_kp.end(), '.', '_');
            std::string str_ko = ss_k_o.str(); std::replace(str_ko.begin(), str_ko.end(), '.', '_');

            std::string filename = params.pos_name + "_" + params.test_name + "_Kp" + str_kp + "_Ko" + str_ko + ".csv";
            std::filesystem::path path = log_utils::unique_csv_path(folder, filename.substr(0, filename.size() - 4));
            std::ofstream file(path.string());

            file << "Time(s)";
            const std::vector<std::string> axes = {"X", "Y", "Z", "Rx", "Ry", "Rz"};
            for (const auto& a : axes) file << ",Actual_" << a;
            for (const auto& a : axes) file << ",Target_" << a;
            for (const auto& a : axes) file << ",Raw_TCP_" << a;
            for (const auto& a : axes) file << ",Actual_V" << a;
            for (const auto& a : axes) file << ",Actual_V_Filt_" << a;
            for (const auto& a : axes) file << ",Cmd_V" << a;
            for (const auto& a : axes) file << ",CorrectedForce_" << a;
            for (const auto& a : axes) file << ",RawForce_" << a;
            file << ",Act_Qd_0,Act_Qd_1,Act_Qd_2,Act_Qd_3,Act_Qd_4,Act_Qd_5"
                 << ",Cmd_Qd_0,Cmd_Qd_1,Cmd_Qd_2,Cmd_Qd_3,Cmd_Qd_4,Cmd_Qd_5\n";

            for (const auto& log : telemetry_data) {
                file << log.time;
                for (int i = 0; i < 6; ++i) file << "," << log.current_pos[i];
                for (int i = 0; i < 6; ++i) file << "," << log.target_pos[i];
                for (int i = 0; i < 6; ++i) file << "," << log.raw_tcp_pose[i];
                for (int i = 0; i < 6; ++i) file << "," << log.current_vel[i];
                for (int i = 0; i < 6; ++i) file << "," << log.current_vel_filtered[i];
                for (int i = 0; i < 6; ++i) file << "," << log.cmd_speed[i];
                for (int i = 0; i < 6; ++i) file << "," << log.force_input[i];
                for (int i = 0; i < 6; ++i) file << "," << log.raw_force_input[i];
                for (int i = 0; i < 6; ++i) file << "," << log.actual_qd[i];
                for (int i = 0; i < 6; ++i) file << "," << log.target_qd[i];
                file << "\n";
            }
            file.close();
            std::cout << "[Saved] " << path.string() << std::endl;

            // Short pause before the next trial starts by itself.
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }

        std::cout << "\n=== ALL STATIC TRIALS COMPLETED ===" << std::endl;
        rtde_c.stopScript();

    } catch (const std::exception& e) {
        // SAFETY: see REVIEW_NOTES.md (exception path skips speedStop()).
        std::cerr << "Fatal error: " << e.what() << std::endl;
    }
    return 0;
}
