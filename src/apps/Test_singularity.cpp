// =============================================================================
// Test_singularity.cpp -- Admittance near a kinematic singularity, DLS test
//                         (thesis Section 5.3.3)
//
// All six axes active (Kx = Ky = Kz = 250 N/m, Krx = Kry = 4.5, Krz = 2.5
// N*m/rad, wn = 6 rad/s, xi = 1). Between 2 s and 15 s the operator pulls the
// tool away from the base until the arm is (almost) fully stretched, i.e. into
// the elbow singularity; after 15 s the robot is released. The program logs
// the Yoshikawa manipulability w and the DLS damping lambda every cycle, to
// show lambda rising from 0 when w < 0.02 and the joint velocities staying
// bounded. The trial stops after 20 s.
//
// Signal path: raw flange wrench -> 20 Hz low-pass -> per-axis dead-zone
// 2.5 N / 0.2 N*m -> moved to the tool tip. Speed low-passed at 12 Hz for
// logging only.
//
// Output: data/raw/Singularity_Tests/<pos>_<TEST_NAME>.csv, read by
// matlab/section_5_3_3_singularity_dls.m (thesis figure uses
// NormalInercia_Teste_Singularidade_DLS_perfect.csv).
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
    std::vector<double> current_pos;
    std::vector<double> target_pos;
    std::vector<double> current_vel;
    std::vector<double> current_vel_filtered;
    std::vector<double> cmd_speed;
    std::vector<double> force_input;
    std::vector<double> raw_force_input;
    std::vector<double> actual_qd;
    std::vector<double> target_qd;
    double manipulability;   // Yoshikawa w = sqrt(|det(J J^T)|)
    double lambd;            // DLS damping actually applied
};

const double dt = robot_config::kControlPeriod;

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;

    // ---------------- Trial configuration ----------------
    std::string TEST_NAME = "Teste_Singularidade_DLS_video";
    std::string ROBOT_POSITION = "NormalInercia";

    double Kx = 250.0, Ky = 250.0, Kz = 250.0;   // [N/m]
    double Krx = 4.5, Kry = 4.5, Krz = 2.5;      // [N*m/rad]
    double Wnx = 6.0, Wny = 6.0, Wnz = 6.0;
    double Wnrx = 6.0, Wnry = 6.0, Wnrz = 6.0;
    double Xix = 1.0, Xiy = 1.0, Xiz = 1.0;
    double Xirx = 1.0, Xiry = 1.0, Xirz = 1.0;

    // DLS parameters under test
    const double W_THRESHOLD = 0.02;
    const double LAMBDA_MAX  = 0.1;

    try {
        std::cout << "Connecting to robot..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit
        safety::confirm_workspace_clear();
        std::cout << "Connected!" << std::endl;

        // Base joint rotated to 224.91 deg so that there is room to stretch the arm.
        std::vector<double> NormalInercia_q = {
            224.91 * M_PI / 180, -77.08 * M_PI / 180, 52.57 * M_PI / 180,
            -65.51 * M_PI / 180, -90 * M_PI / 180, 357.40 * M_PI / 180
        };

        std::cout << "\n======================================================" << std::endl;
        std::cout << "STARTING TRIAL: " << TEST_NAME << std::endl;
        std::cout << "======================================================" << std::endl;

        std::vector<double> actual_q = rtde_r.getActualQ();
        if (!control_utils::allclose(actual_q, NormalInercia_q, 0.001)) rtde_c.moveJ(NormalInercia_q, 1.05, 1.4);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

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
        telemetry_data.reserve(static_cast<size_t>(20.0 / dt) + 1000);   // 20 s trial

        std::vector<double> F_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        std::vector<double> V_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double alpha_forca = control_utils::lowpass_alpha(20.0, dt);
        double alpha_vel   = control_utils::lowpass_alpha(12.0, dt);

        auto system_start_time = std::chrono::steady_clock::now();
        bool push_phase = false, release_phase = false;

        while (keep_running) {
            auto t_start = rtde_c.initPeriod();
            if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY
            double t_elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();

            if (t_elapsed >= 2.0 && t_elapsed <= 15.0) {
                if (!push_phase) {
                    std::cout << "\n\n>>> PHASE: PULL THE ROBOT AWAY UNTIL THE ARM IS STRETCHED! <<<" << std::endl;
                    push_phase = true;
                }
            } else if (t_elapsed > 15.0) {
                if (!release_phase) {
                    std::cout << "\n\n>>> PHASE: RELEASE THE ROBOT! Recording the recovery... <<<" << std::endl;
                    release_phase = true;
                }
            }

            std::vector<double> current_tcp_pose = rtde_r.getActualTCPPose();
            std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
            std::vector<double> current_q = rtde_r.getActualQ();
            std::vector<double> current_qd = rtde_r.getActualQd();
            std::vector<double> F_raw = rtde_r.getActualTCPForce();

            // Low-pass + dead-zone on the flange wrench, speed filter for logging.
            std::vector<double> F_filtered = control_utils::lowpass_update(F_raw, alpha_forca, F_filtered_prev);
            control_utils::apply_axis_deadzone(F_filtered, 2.5, 0.2);
            std::vector<double> current_vel_filtered = control_utils::lowpass_update(current_tcp_speed, alpha_vel, V_filtered_prev);

            // Wrench to the tool tip.
            Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, robot_config::kToolOffset);
            std::vector<double> F_corrected = control_utils::wrench_at_tcp(F_filtered, r_base);

            control_utils::saturate_wrench(F_corrected, robot_config::kMaxForce, robot_config::kMaxTorque);   // SAFETY

            std::vector<double> v_desired = admittance.step(F_corrected, current_tcp_speed, current_tcp_pose);

            // Tip -> flange; SAFETY: Cartesian saturation 0.25 m/s, 1 rad/s.
            Vector6d v_des_eigen = control_utils::tcp_twist_to_flange(v_desired, r_base);
            control_utils::saturate_twist(v_des_eigen, 0.25, 1.0);

            // DLS (the object of this test); SAFETY: joint saturation 3 rad/s,
            // speedJ acceleration 40 rad/s^2.
            control_utils::DlsResult dls = control_utils::dls_joint_velocities(current_q, v_des_eigen, W_THRESHOLD, LAMBDA_MAX);
            double manipulability = dls.manipulability;
            double lambd = dls.lambda;
            Vector6d qd_target_eigen = dls.qd;
            control_utils::saturate_joints_if(qd_target_eigen, 3.0);

            std::vector<double> qd_target(qd_target_eigen.data(), qd_target_eigen.data() + 6);
            if (!safety::all_finite(qd_target)) { keep_running = false; break; }   // SAFETY
            rtde_c.speedJ(qd_target, 40, dt);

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
                v_desired, F_corrected, F_raw, current_qd, qd_target, manipulability, lambd
            });

            if (t_elapsed >= 20.0) {
                std::cout << "\n[Phase 4] Trial completed." << std::endl;
                break;
            }

            rtde_c.waitPeriod(t_start);
        }

        rtde_c.speedStop();
        rtde_c.stopScript();

        // ---------------- CSV ----------------
        std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "Singularity_Tests";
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
             << ",Cmd_Qd_0,Cmd_Qd_1,Cmd_Qd_2,Cmd_Qd_3,Cmd_Qd_4,Cmd_Qd_5"
             << ",Manipulability,Lambda\n";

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
            file << "," << log.manipulability << "," << log.lambd << "\n";
        }
        file.close();
        std::cout << "[Phase 5] Data saved to: " << path.string() << "\n" << std::endl;

    } catch (const std::exception& e) {
        // SAFETY: see REVIEW_NOTES.md (exception path skips speedStop()).
        std::cerr << "Fatal error: " << e.what() << std::endl;
    }
    return 0;
}
