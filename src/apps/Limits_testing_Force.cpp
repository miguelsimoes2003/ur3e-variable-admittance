// =============================================================================
// Limits_testing_Force.cpp -- Coupled 6-DOF manual interaction / recovery
//                             (thesis Section 5.3.2)
//
// All six axes active with the "optimal" parameters (Kx = Ky = Kz = 200 N/m,
// Krx = Kry = 4.5, Krz = 3.5 N*m/rad, wn = 6 rad/s, xi = 1 on every axis).
// The operator guides the tool freely by hand (push phase from 2 s to 15 s,
// with a force-norm bar on the console between 2 s and 7 s), then lets go and
// the global recovery is recorded. The trial stops after TRIAL_DURATION or
// with Ctrl+C. One trial per execution; set the file name in TEST_NAME.
//
// Signal path: raw flange wrench -> moved to the tool tip -> 20 Hz low-pass
// (no dead-zone). The measured speed is low-passed at 12 Hz for logging only.
//
// Output: data/raw/Limit_testing_Coupled_Recovery/<pos>_<TEST_NAME>.csv, read
// by matlab/section_5_3_2_manual_interaction.m and
// matlab/section_5_3_2_parameter_validation_tfest.m.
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
    std::vector<double> current_pos;           // x, y, z [m] and rotation displacement [rad]
    std::vector<double> target_pos;            // start position [m] and 0 for rotations
    std::vector<double> current_vel;           // measured TCP twist
    std::vector<double> current_vel_filtered;  // same, 12 Hz low-pass (logging only)
    std::vector<double> cmd_speed;             // admittance output (tip twist)
    std::vector<double> force_input;           // tip wrench fed to the controller
    std::vector<double> raw_force_input;       // raw flange wrench
    std::vector<double> actual_qd;
    std::vector<double> target_qd;
};

const double dt = robot_config::kControlPeriod;

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;

    // ---------------- Trial configuration ----------------
    std::string TEST_NAME = "Teste_teste";        // thesis files: Teste_<n>, Teste_Acoplado_Custom_<n>
    std::string ROBOT_POSITION = "NormalInercia";
    const double TRIAL_DURATION = 200.0;          // [s]

    double Kx = 200.0, Ky = 200.0, Kz = 200.0;    // [N/m]
    double Krx = 4.5, Kry = 4.5, Krz = 3.5;       // [N*m/rad]
    double Wnx = 6.0, Wny = 6.0, Wnz = 6.0;       // [rad/s]
    double Wnrx = 6.0, Wnry = 6.0, Wnrz = 6.0;
    double Xix = 1.0, Xiy = 1.0, Xiz = 1.0;
    double Xirx = 1.0, Xiry = 1.0, Xirz = 1.0;

    try {
        std::cout << "Connecting to robot..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit
        safety::confirm_workspace_clear();
        std::cout << "Connected!" << std::endl;

        std::vector<double> NormalInercia_q = {
            156.67 * M_PI / 180, -88.91 * M_PI / 180, 73.45 * M_PI / 180,
            -74.56 * M_PI / 180, -90 * M_PI / 180, 357.45 * M_PI / 180
        };
        std::vector<double> HighInercia_q = {
            134.10 * M_PI / 180, -29.46 * M_PI / 180, 29.1 * M_PI / 180,
            -89.62 * M_PI / 180, -90 * M_PI / 180, 359.35 * M_PI / 180
        };

        std::cout << "\n======================================================" << std::endl;
        std::cout << "STARTING TRIAL: " << TEST_NAME << std::endl;
        std::cout << "======================================================" << std::endl;

        std::vector<double> actual_q = rtde_r.getActualQ();
        if (ROBOT_POSITION == "HighInercia") {
            if (!control_utils::allclose(actual_q, HighInercia_q, 0.001)) rtde_c.moveJ(HighInercia_q, 1.05, 1.4);
        } else {
            if (!control_utils::allclose(actual_q, NormalInercia_q, 0.001)) rtde_c.moveJ(NormalInercia_q, 1.05, 1.4);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        // M = K / wn^2, D = 2 xi sqrt(K M), per axis
        double Mx = Kx / (Wnx * Wnx);  double Dx = 2.0 * Xix * std::sqrt(Kx * Mx);
        double My = Ky / (Wny * Wny);  double Dy = 2.0 * Xiy * std::sqrt(Ky * My);
        double Mz = Kz / (Wnz * Wnz);  double Dz = 2.0 * Xiz * std::sqrt(Kz * Mz);
        double Mrx = Krx / (Wnrx * Wnrx);  double Drx = 2.0 * Xirx * std::sqrt(Krx * Mrx);
        double Mry = Kry / (Wnry * Wnry);  double Dry = 2.0 * Xiry * std::sqrt(Kry * Mry);
        double Mrz = Krz / (Wnrz * Wnrz);  double Drz = 2.0 * Xirz * std::sqrt(Krz * Mrz);

        Vector3d M_p(Mx, My, Mz);       Vector3d M_o(Mrx, Mry, Mrz);
        Vector3d K_p(Kx, Ky, Kz);       Vector3d K_o(Krx, Kry, Krz);
        Vector3d D_p(Dx, Dy, Dz);       Vector3d D_o(Drx, Dry, Drz);

        AdmittanceController admittance(M_p, K_p, D_p, M_o, K_o, D_o, dt);

        std::vector<double> initial_pose = rtde_r.getActualTCPPose();
        admittance.set_reference(initial_pose);
        rtde_c.zeroFtSensor();

        std::vector<TelemetryData> telemetry_data;
        telemetry_data.reserve(static_cast<size_t>(TRIAL_DURATION / dt) + 1000);

        // Cut-offs chosen from the FFT of the sensor/speed signals (Section 5.1).
        std::vector<double> F_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        std::vector<double> V_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double alpha_forca = control_utils::lowpass_alpha(20.0, dt);   // ~0.2222
        double alpha_vel   = control_utils::lowpass_alpha(12.0, dt);   // ~0.1400

        auto system_start_time = std::chrono::steady_clock::now();
        bool push_phase = false, release_phase = false;
        int print_counter = 0;

        while (keep_running) {
            auto t_start = rtde_c.initPeriod();
            if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY
            double t_elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();

            if (t_elapsed >= 2.0 && t_elapsed <= 15.0) {
                if (!push_phase) {
                    std::cout << "\n\n>>> PHASE: PUSH NOW and try to keep the force constant! <<<" << std::endl;
                    push_phase = true;
                }
            } else if (t_elapsed > 15.0) {
                if (!release_phase) {
                    std::cout << "\n\n>>> PHASE: RELEASE THE ROBOT! Recording the global recovery... <<<" << std::endl;
                    release_phase = true;
                }
            }

            std::vector<double> current_tcp_pose = rtde_r.getActualTCPPose();
            std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
            std::vector<double> current_q = rtde_r.getActualQ();
            std::vector<double> F_raw = rtde_r.getActualTCPForce();

            std::vector<double> current_vel_filtered = control_utils::lowpass_update(current_tcp_speed, alpha_vel, V_filtered_prev);

            // Wrench to the tool tip, then low-pass.
            Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, robot_config::kToolOffset);
            std::vector<double> F_TCP = control_utils::wrench_at_tcp(F_raw, r_base);
            std::vector<double> F_corrected = control_utils::lowpass_update(F_TCP, alpha_forca, F_filtered_prev);

            // Console bar with the force norm (20 Hz, 2-7 s).
            if (t_elapsed >= 2.0 && t_elapsed <= 7.0) {
                print_counter++;
                if (print_counter % 25 == 0) {
                    double force_norm = Vector3d(F_corrected[0], F_corrected[1], F_corrected[2]).norm();
                    double max_force_scale = 40.0;
                    int bar_width = 40;
                    double force_ratio = std::min(1.0, std::abs(force_norm) / max_force_scale);
                    int filled_width = static_cast<int>(force_ratio * bar_width);
                    std::cout << "\r\033[2K" << "[Force norm] "
                              << std::string(filled_width, '|') << std::string(bar_width - filled_width, ' ')
                              << " | " << std::fixed << std::setprecision(1) << force_norm << " N" << std::flush;
                }
            }

            control_utils::saturate_wrench(F_corrected, robot_config::kMaxForce, robot_config::kMaxTorque);   // SAFETY

            std::vector<double> v_desired = admittance.step(F_corrected, current_tcp_speed, current_tcp_pose);

            // Tip -> flange; SAFETY: Cartesian saturation 0.25 m/s, 1 rad/s.
            Vector6d v_des_eigen = control_utils::tcp_twist_to_flange(v_desired, r_base);
            control_utils::saturate_twist(v_des_eigen, 0.25, 1.0);

            // DLS; SAFETY: joint saturation 3 rad/s, speedJ acceleration 5 rad/s^2.
            Vector6d qd_target_eigen = control_utils::dls_joint_velocities(current_q, v_des_eigen, 0.02, 0.1).qd;
            control_utils::saturate_joints_if(qd_target_eigen, 3.0);

            std::vector<double> qd_target(qd_target_eigen.data(), qd_target_eigen.data() + 6);
            if (!safety::all_finite(qd_target)) { keep_running = false; break; }   // SAFETY
            rtde_c.speedJ(qd_target, 5, dt);

            std::vector<double> current_qd = rtde_r.getActualQd();

            // Logged displacement (position, and rotation vector from the start orientation).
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
                t_elapsed, actual_pos_log, target_pos_log, current_tcp_speed, current_vel_filtered,
                v_desired, F_corrected, F_raw, current_qd, qd_target
            });

            if (t_elapsed >= TRIAL_DURATION) {
                std::cout << "\n[Phase 4] Trial completed." << std::endl;
                break;
            }

            rtde_c.waitPeriod(t_start);
        }

        rtde_c.speedStop();

        // ---------------- CSV ----------------
        std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "Limit_testing_Coupled_Recovery";
        std::filesystem::create_directories(folder);
        std::filesystem::path path = log_utils::unique_csv_path(folder, ROBOT_POSITION + "_" + TEST_NAME);
        std::ofstream file(path.string());

        file << "Time(s)";
        const std::vector<std::string> axes = {"X", "Y", "Z", "Rx", "Ry", "Rz"};
        for (const auto& a : axes) file << ",Actual_" << a;
        for (const auto& a : axes) file << ",Target_" << a;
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
        std::cout << "[Phase 5] Data saved to: " << path.string() << "\n" << std::endl;

        rtde_c.stopScript();

    } catch (const std::exception& e) {
        // SAFETY: see REVIEW_NOTES.md (exception path skips speedStop()).
        std::cerr << "Fatal error: " << e.what() << std::endl;
    }
    return 0;
}
