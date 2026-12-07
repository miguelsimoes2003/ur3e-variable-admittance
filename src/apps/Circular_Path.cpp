// =============================================================================
// Circular_Path.cpp -- Circular-arc trajectory with force-triggered pause and
//                      convergence gate (thesis Section 5.4, "round-trip
//                      convergence" trials)
//
// Same 90 deg / 0.35 m arc as adm_speedj_circ.cpp (6.25 s per stroke, peak
// speed ~0.14 m/s, MAX_LAPS laps, 1.5 s end pauses), but the path "time"
// freezes when the operator interacts:
//   * pause  when |F_tip| >= 5 N continuously for T_DEBOUNCE = 50 ms
//            (short noise bursts are ignored);
//   * resume only when |F_tip| < 3 N (hysteresis) AND the TCP is within 5 mm
//            of the frozen equilibrium.
// When the path ends the program waits until the TCP is within 15 mm of the
// final equilibrium and the joints are at rest.
//
// Parameters: Kp = 220 N/m, Ko = 4.5 N*m/rad (3.5 about z), wn = 6 rad/s, xi = 1.
// Signal path: raw flange wrench -> moved to the tool tip -> 20 Hz low-pass
// (no dead-zone). Saturations: 0.5 m/s and 1 rad/s Cartesian, 1.5 rad/s
// joints, speedJ acceleration 5 rad/s^2.
//
// Output: data/raw/Path_test/UR_Trajectory_RoundTrip_Convergence_Log<RUN_TAG>.csv
// (thesis files: UR_Trajectory_RoundTrip_Convergence_Log_<n>.csv), read by
// matlab/section_5_4_trajectories.m.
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
    std::vector<double> current_q;
    std::vector<double> current_qd;
    std::vector<double> target_tcp;        // moving spring equilibrium [m, rad]
    std::vector<double> actual_tcp;        // measured TCP pose [m, rad]
    std::vector<double> force_corrected;   // tip wrench fed to the controller
    std::vector<double> actual_tcp_speed;
    int    phase;            // PathPhase (0 = OUT, 1 = PAUSE_END, 2 = BACK, 3 = PAUSE_START, 4 = DONE)
    int    paused;           // 1 while the equilibrium is frozen by the force gate
    double error_to_target;  // ||p_target - p_tcp|| [m]
};

// Path planner states
enum PathPhase { PHASE_OUT, PAUSE_END, PHASE_BACK, PAUSE_START, PHASE_DONE };

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;
    const double dt = robot_config::kControlPeriod;

    try {
        std::cout << "Connecting to robot..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit
        safety::confirm_workspace_clear();
        std::cout << "Connected!" << std::endl;

        std::vector<double> Pos = {
            156.78 * M_PI / 180, -91.42 * M_PI / 180, 91.51 * M_PI / 180,
            -89.47 * M_PI / 180, -87.37 * M_PI / 180, 31 * M_PI / 180
        };
        std::vector<double> actual_q = rtde_r.getActualQ();
        if (!control_utils::allclose(actual_q, Pos, 0.001)) rtde_c.moveJ(Pos, 1.05, 1.4);

        // ---------------- Admittance parameters ----------------
        double Kp = 220.0; double Wn_p = 6.0; double Xi_p = 1.0;
        double Ko = 4.5;   double Wn_o = 6.0; double Xi_o = 1.0;
        double Ko_z = 3.5;

        double Mp_calc = Kp / (Wn_p * Wn_p);
        double Dp_calc = 2.0 * Xi_p * std::sqrt(Kp * Mp_calc);
        double Mo_calc = Ko / (Wn_o * Wn_o);
        double Do_calc = 2.0 * Xi_o * std::sqrt(Ko * Mo_calc);
        double Mo_calc_z = Ko_z / (Wn_o * Wn_o);
        double Do_calc_z = 2.0 * Xi_o * std::sqrt(Ko_z * Mo_calc_z);

        Vector3d M_p(Mp_calc, Mp_calc, Mp_calc);
        Vector3d K_p(Kp, Kp, Kp);
        Vector3d D_p(Dp_calc, Dp_calc, Dp_calc);
        Vector3d M_o(Mo_calc, Mo_calc, Mo_calc_z);
        Vector3d K_o(Ko, Ko, Ko_z);
        Vector3d D_o(Do_calc, Do_calc, Do_calc_z);

        AdmittanceController admittance(M_p, K_p, D_p, M_o, K_o, D_o, dt);

        std::vector<TelemetryData> telemetry_data;
        telemetry_data.reserve(150000);   // 5 min at 500 Hz (force pauses can lengthen the run)

        // ---------------- Circular-arc path ----------------
        std::vector<double> pose_1 = rtde_r.getActualTCPPose();   // path start
        std::vector<double> pose_target = pose_1;                 // moving equilibrium

        double radius = 0.35;               // [m]
        double max_arc = M_PI / 2.0;        // 90 deg arc

        int laps_done = 0;
        const int MAX_LAPS = 2;   // 2 round trips = 4 strokes (same as the other trials)
        const double STROKE_TIME = 6.25;
        double stroke_time = STROKE_TIME;   // [s] per stroke

        double progress_out = 0.0;    // 0..1 along the outward stroke
        double progress_back = 0.0;   // 0..1 along the return stroke
        double pause_timer = 0.0;
        const double PAUSE_DURATION = 1.5;   // [s] at each end

        PathPhase phase = PHASE_OUT;

        // Force-triggered pause with debounce/hysteresis and convergence gate
        const double FORCE_THRESHOLD = 5.0;          // [N] pause above this...
        const double FORCE_RELEASE   = 3.0;          // [N] ...resume only below this (hysteresis)
        const double T_DEBOUNCE      = 0.05;         // [s] time above threshold before pausing
        const double CONVERGENCE_DISTANCE = 0.005;   // [m] distance to the equilibrium to resume
        bool paused_by_force = false;
        double t_above_threshold = 0.0;              // continuous time with |F| >= FORCE_THRESHOLD

        // Force low-pass, 20 Hz
        std::vector<double> F_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double alpha_forca = control_utils::lowpass_alpha(20.0, dt);

        rtde_c.zeroFtSensor();
        admittance.reset_velocities();

        std::cout << "\n>>> STARTING COMPLIANT TRAJECTORY WITH CONVERGENCE RETURN <<<" << std::endl;
        std::cout << "Force threshold: " << FORCE_THRESHOLD << " N | Return tolerance: " << (CONVERGENCE_DISTANCE * 1000.0) << " mm\n" << std::endl;

        auto system_start_time = std::chrono::steady_clock::now();
        int loop_counter = 0;

        while (keep_running) {
            auto t_start = rtde_c.initPeriod();
            if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY
            loop_counter++;
            double t_abs = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();

            // 1. Readings and wrench at the tool tip (filtered)
            std::vector<double> current_tcp_pose = rtde_r.getActualTCPPose();
            std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
            std::vector<double> current_q = rtde_r.getActualQ();
            std::vector<double> current_qd = rtde_r.getActualQd();
            std::vector<double> F_raw = rtde_r.getActualTCPForce();

            Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, robot_config::kToolOffset);
            std::vector<double> F_TCP = control_utils::wrench_at_tcp(F_raw, r_base);
            std::vector<double> F_corrected = control_utils::lowpass_update(F_TCP, alpha_forca, F_filtered_prev);

            double force_norm = Vector3d(F_corrected[0], F_corrected[1], F_corrected[2]).norm();

            // 2. Path state machine with convergence gate
            // A) Distance to the equilibrium of the PREVIOUS cycle
            double error_to_target = 0.0;
            for (int i = 0; i < 3; ++i) error_to_target += std::pow(pose_target[i] - current_tcp_pose[i], 2);
            error_to_target = std::sqrt(error_to_target);

            // B) Gate with debounce (pause) and hysteresis + convergence (resume)
            t_above_threshold = (force_norm >= FORCE_THRESHOLD) ? t_above_threshold + dt : 0.0;
            if (t_above_threshold >= T_DEBOUNCE) {
                paused_by_force = true;
            } else if (paused_by_force) {
                if (force_norm < FORCE_RELEASE && error_to_target < CONVERGENCE_DISTANCE) paused_by_force = false;
            }
            bool path_free = !paused_by_force;   // path time only advances when free

            // C) Angle along the arc
            double theta = 0.0;
            std::string phase_name = "";
            switch (phase) {
                case PHASE_OUT: {
                    phase_name = "[OUT " + std::to_string(laps_done + 1) + "/" + std::to_string(MAX_LAPS) + "]";
                    if (path_free) {
                        progress_out += dt / stroke_time;
                        if (progress_out >= 1.0) { progress_out = 1.0; phase = PAUSE_END; pause_timer = 0.0; }
                    }
                    double factor = 0.5 * (1.0 - std::cos(M_PI * progress_out));   // smooth 0 -> 1
                    theta = max_arc * factor;
                    break;
                }
                case PAUSE_END: {
                    phase_name = "[PAUSE END " + std::to_string(laps_done + 1) + "]";
                    theta = max_arc;
                    pause_timer += dt;
                    if (pause_timer >= PAUSE_DURATION) { phase = PHASE_BACK; progress_back = 0.0; }
                    break;
                }
                case PHASE_BACK: {
                    phase_name = "[BACK " + std::to_string(laps_done + 1) + "]";
                    if (path_free) {
                        progress_back += dt / stroke_time;
                        if (progress_back >= 1.0) {
                            progress_back = 1.0;
                            laps_done++;
                            if (laps_done >= MAX_LAPS) phase = PHASE_DONE;
                            else { phase = PAUSE_START; pause_timer = 0.0; }
                        }
                    }
                    double factor = 0.5 * (1.0 + std::cos(M_PI * progress_back));  // smooth 1 -> 0
                    theta = max_arc * factor;
                    break;
                }
                case PAUSE_START: {
                    phase_name = "[PAUSE START " + std::to_string(laps_done) + "]";
                    theta = 0.0;
                    pause_timer += dt;
                    if (pause_timer >= PAUSE_DURATION) { phase = PHASE_OUT; progress_out = 0.0; }
                    break;
                }
                case PHASE_DONE: {
                    phase_name = "[END]";
                    theta = 0.0;
                    break;
                }
            }

            // Moving equilibrium on the arc (planar motion: z and orientation fixed)
            pose_target[0] = (pose_1[0] - radius) + radius * std::cos(theta);
            pose_target[1] = pose_1[1] + radius * std::sin(theta);
            pose_target[2] = pose_1[2];
            pose_target[3] = pose_1[3];
            pose_target[4] = pose_1[4];
            pose_target[5] = pose_1[5];
            admittance.set_reference(pose_target);

            // Console force bar at 20 Hz
            if (loop_counter % 25 == 0) {
                int num_bars = std::min(30, static_cast<int>(force_norm * 1.5));
                std::string bar(num_bars, '|');
                std::string status = "";
                if (paused_by_force && force_norm >= FORCE_RELEASE) {
                    status = " [PAUSED BY FORCE]";
                } else if (paused_by_force) {
                    int error_mm = static_cast<int>(error_to_target * 1000.0);
                    status = " [RETURNING (" + std::to_string(error_mm) + "mm)]";
                }
                std::cout << "\r" << std::setw(15) << std::left << phase_name
                          << " [Force] " << std::setw(30) << std::left << bar
                          << " " << std::fixed << std::setprecision(1) << force_norm << " N"
                          << status << "   " << std::flush;
            }

            // 3. Admittance -> flange twist; SAFETY: Cartesian saturation 0.5 m/s, 1 rad/s
            control_utils::saturate_wrench(F_corrected, robot_config::kMaxForce, robot_config::kMaxTorque);   // SAFETY
            std::vector<double> v_tcp_desired = admittance.step(F_corrected, current_tcp_speed, current_tcp_pose);
            Vector6d v_des_eigen = control_utils::tcp_twist_to_flange(v_tcp_desired, r_base);
            control_utils::saturate_twist(v_des_eigen, 0.5, 1.0);

            // DLS; SAFETY: joint saturation 1.5 rad/s, speedJ acceleration 5 rad/s^2
            Vector6d qd_target_eigen = control_utils::dls_joint_velocities(current_q, v_des_eigen, 0.02, 0.1).qd;
            control_utils::saturate_joints_minmax(qd_target_eigen, 1.5);

            std::vector<double> qd_target(qd_target_eigen.data(), qd_target_eigen.data() + 6);
            if (!safety::all_finite(qd_target)) { keep_running = false; break; }   // SAFETY
            rtde_c.speedJ(qd_target, 5.0, dt);

            // 4. End condition: path done, TCP within 15 mm of the equilibrium
            //    (the spring may hold a small offset) and joints at rest.
            if (phase == PHASE_DONE) {
                double cartesian_error = 0.0;
                for (int i = 0; i < 3; ++i) cartesian_error += std::pow(pose_target[i] - current_tcp_pose[i], 2);
                cartesian_error = std::sqrt(cartesian_error);
                double vel_total = 0.0;
                for (int i = 0; i < 6; ++i) vel_total += std::abs(current_qd[i]);
                if (cartesian_error < 0.015 && vel_total < 0.01) {
                    std::cout << "\n\nSuccess! Trajectory completed and robot settled." << std::endl;
                    break;
                }
            }

            if (telemetry_data.size() < telemetry_data.capacity()) telemetry_data.push_back({t_abs, current_q, current_qd, pose_target, current_tcp_pose, F_corrected,
                                      current_tcp_speed, static_cast<int>(phase), paused_by_force ? 1 : 0, error_to_target});
            rtde_c.waitPeriod(t_start);
        }

        std::cout << "\nStopping robot..." << std::endl;
        rtde_c.speedStop();
        rtde_c.stopScript();

        // ---------------- CSV ----------------
        std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "Path_test";
        std::filesystem::create_directories(folder);
        const std::string RUN_TAG = "";   // "", "_1", "_2", ... (avoids overwriting previous runs)
        std::filesystem::path path = log_utils::unique_csv_path(folder, "UR_Trajectory_RoundTrip_Convergence_Log" + RUN_TAG);
        std::ofstream file(path.string());

        file << "Time(s),Q0,Q1,Q2,Q3,Q4,Q5,Qd0,Qd1,Qd2,Qd3,Qd4,Qd5,"
             << "RefX,RefY,RefZ,RefRx,RefRy,RefRz,"
             << "ActX,ActY,ActZ,ActRx,ActRy,ActRz,"
             << "ForceX,ForceY,ForceZ,TorqueX,TorqueY,TorqueZ,"
             << "ActSpeedX,ActSpeedY,ActSpeedZ,ActSpeedRx,ActSpeedRy,ActSpeedRz,"
             << "Phase,Paused,ErrToRef\n";
        for (const auto& log : telemetry_data) {
            file << log.time;
            for (int i = 0; i < 6; ++i) file << "," << log.current_q[i];
            for (int i = 0; i < 6; ++i) file << "," << log.current_qd[i];
            for (int i = 0; i < 6; ++i) file << "," << log.target_tcp[i];
            for (int i = 0; i < 6; ++i) file << "," << log.actual_tcp[i];
            for (int i = 0; i < 6; ++i) file << "," << log.force_corrected[i];
            for (int i = 0; i < 6; ++i) file << "," << log.actual_tcp_speed[i];
            file << "," << log.phase << "," << log.paused << "," << log.error_to_target << "\n";
        }
        file.close();
        std::cout << "Data saved to: " << path.string() << std::endl;

    } catch (const std::exception& e) {
        // SAFETY: see REVIEW_NOTES.md (exception path skips speedStop()).
        std::cerr << "\nFatal error: " << e.what() << std::endl;
    }
    return 0;
}
