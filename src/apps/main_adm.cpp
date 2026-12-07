// =============================================================================
// main_adm.cpp -- Interactive admittance DEMO (not one of the thesis tests)
//
// Good first program to run: the robot holds its start pose; push or twist the
// tool and it yields like a mass-spring-damper; let go and the virtual spring
// pulls it back home, after which it holds still again.
//
// Mode decision every cycle (wrench measured at the tool tip, 20 Hz low-pass):
//   ADMITTANCE : |F| > 6 N or |T| > 0.5 N*m   -> spring towards the start pose
//   RETURN     : no contact but the TCP is > 2 mm or > 0.01 rad from home
//                                             -> same spring, no contact force
//   PAUSE      : at home and no contact       -> zero velocity, integrator reset
//
// Parameters: K = 150 N/m, wn = 6 rad/s, xi = 1 (translation);
//             K_o = 2.2 N*m/rad (1.2 about z), wn = 6 rad/s, xi = 1 (rotation).
// Output: data/raw/demo/UR_Robot_Log.csv (written when you press Ctrl+C).
//
// Uses: admittance_controller, robot_modes (run_admittance_cycle /
//       run_pause_cycle), control_utils, robot_config.
// =============================================================================
#define _USE_MATH_DEFINES
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>
#include <Eigen/Geometry>

#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>

#include "admittance_controller.h"
#include "control_utils.h"
#include "robot_config.h"
#include "log_utils.h"
#include "safety.h"
#include "robot_modes.h"

using namespace ur_rtde;
using namespace Eigen;

std::atomic<bool> keep_running(true);
void signal_handler(int) { keep_running = false; }   // Ctrl+C ends the loop cleanly

struct TelemetryData {
    double time;
    std::vector<double> f_ext;            // raw flange wrench from RTDE [N, N*m]
    std::vector<double> current_qd;       // [rad/s]
    std::vector<double> current_tcp_pose; // [m, rad]
    std::vector<double> pose_ref;         // spring equilibrium [m, rad]
};

enum class RobotMode { PAUSE, ADMITTANCE, RETURN };

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;
    const double dt = robot_config::kControlPeriod;

    try {
        std::cout << "Connecting to robot..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit
        std::cout << "Connected!" << std::endl;

        // ---- Admittance parameters: choose K, wn, xi; M and D follow -------------
        double K_p_val  = 150.0;  // [N/m]
        double Wn_p_val = 6.0;    // [rad/s]
        double Xi_p_val = 1.0;

        double K_o_val   = 2.2;   // [N*m/rad] about x and y
        double K_o_val_z = 1.2;   // [N*m/rad] about z (tool axis: lower inertia, softer)
        double Wn_o_val  = 6.0;
        double Xi_o_val  = 1.0;

        double M_p_calc = K_p_val / (Wn_p_val * Wn_p_val);
        double D_p_calc = 2.0 * Xi_p_val * std::sqrt(K_p_val * M_p_calc);
        double M_o_calc = K_o_val / (Wn_o_val * Wn_o_val);
        double D_o_calc = 2.0 * Xi_o_val * std::sqrt(K_o_val * M_o_calc);
        double M_o_calc_z = K_o_val_z / (Wn_o_val * Wn_o_val);
        double D_o_calc_z = 2.0 * Xi_o_val * std::sqrt(K_o_val_z * M_o_calc_z);

        Vector3d M_p(M_p_calc, M_p_calc, M_p_calc);
        Vector3d K_p(K_p_val, K_p_val, K_p_val);
        Vector3d D_p(D_p_calc, D_p_calc, D_p_calc);
        Vector3d M_o(M_o_calc, M_o_calc, M_o_calc_z);
        Vector3d K_o(K_o_val, K_o_val, K_o_val_z);
        Vector3d D_o(D_o_calc, D_o_calc, D_o_calc_z);

        std::cout << "Parameters loaded. Translational virtual mass: " << M_p_calc << " kg" << std::endl;

        AdmittanceController admittance(M_p, K_p, D_p, M_o, K_o, D_o, dt);
        admittance.set_reference(rtde_r.getActualTCPPose());

        // Tare the F/T sensor with the robot at rest and nobody touching it.
        rtde_c.zeroFtSensor();

        // Force low-pass, 20 Hz (alpha ~0.2222 at 500 Hz).
        std::vector<double> F_smoothed = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double fc_forca = 20.0;
        double alpha_forca = control_utils::lowpass_alpha(fc_forca, dt);

        std::vector<TelemetryData> telemetry_data;
        telemetry_data.reserve(300000);   // 10 min at 500 Hz; logging stops (control continues) when full
        auto system_start_time = std::chrono::steady_clock::now();

        std::cout << "Starting control loop (500 Hz). Press Ctrl+C to stop." << std::endl;

        std::vector<double> pose_initial = rtde_r.getActualTCPPose();   // "home"
        RobotMode current_mode  = RobotMode::PAUSE;
        RobotMode previous_mode = RobotMode::PAUSE;
        std::vector<double> pose_ref = pose_initial;

        while (keep_running) {
            auto t_start = rtde_c.initPeriod();
            if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY

            // 1. Sensors
            std::vector<double> F_ext = rtde_r.getActualTCPForce();
            std::vector<double> current_tcp_pose = rtde_r.getActualTCPPose();
            std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
            std::vector<double> current_q = rtde_r.getActualQ();
            std::vector<double> current_qd = rtde_r.getActualQd();

            // 2. Filter the flange wrench, then move it to the tool tip.
            F_smoothed = control_utils::lowpass_update(F_ext, alpha_forca, F_smoothed);
            Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, robot_config::kToolOffset);
            std::vector<double> F_tip = control_utils::wrench_at_tcp(F_smoothed, r_base);
            Vector3d force_vec(F_tip[0], F_tip[1], F_tip[2]);
            Vector3d torque_vec(F_tip[3], F_tip[4], F_tip[5]);

            // 3. Distance from home: position [m] and rotation angle [rad].
            double cartesian_error = 0.0;
            for (int i = 0; i < 3; ++i) cartesian_error += std::pow(pose_initial[i] - current_tcp_pose[i], 2);
            cartesian_error = std::sqrt(cartesian_error);

            Vector3d rot_init(pose_initial[3], pose_initial[4], pose_initial[5]);
            Vector3d rot_curr(current_tcp_pose[3], current_tcp_pose[4], current_tcp_pose[5]);
            double angle_i = rot_init.norm();
            Vector3d axis_i = (angle_i > 1e-6) ? Vector3d(rot_init / angle_i) : Vector3d::UnitX();
            double angle_c = rot_curr.norm();
            Vector3d axis_c = (angle_c > 1e-6) ? Vector3d(rot_curr / angle_c) : Vector3d::UnitX();
            Matrix3d R_err = AngleAxisd(angle_i, axis_i).toRotationMatrix() *
                             AngleAxisd(angle_c, axis_c).toRotationMatrix().transpose();
            double orientation_error = std::abs(AngleAxisd(R_err).angle());

            // 4. Mode decision (thresholds: 6 N, 0.5 N*m, 2 mm, 0.01 rad).
            if (force_vec.norm() > 6.0 || torque_vec.norm() > 0.5) {
                current_mode = RobotMode::ADMITTANCE;
            } else if (cartesian_error > 0.002 || orientation_error > 0.01) {
                current_mode = RobotMode::RETURN;
            } else {
                current_mode = RobotMode::PAUSE;
            }

            // 5. Transitions. The integrator is only cleared when entering PAUSE:
            //    between ADMITTANCE and RETURN the virtual velocity is kept, so the
            //    spring takes over smoothly when the operator lets go.
            if (current_mode != previous_mode) {
                if (current_mode == RobotMode::PAUSE) admittance.reset_velocities();
                if (current_mode == RobotMode::RETURN)
                    std::cout << "Return active: the virtual spring pulls the robot back home." << std::endl;
                previous_mode = current_mode;
            }

            // 6. Action (exactly one speedJ per cycle).
            switch (current_mode) {
                case RobotMode::ADMITTANCE:
                case RobotMode::RETURN:
                    // Fixed equilibrium at home; in RETURN only the spring acts.
                    admittance.set_reference(pose_initial);
                    robot_modes::run_admittance_cycle(force_vec, torque_vec, current_tcp_pose, current_tcp_speed,
                                                      current_q, rtde_c, admittance, dt);
                    pose_ref = pose_initial;
                    break;
                case RobotMode::PAUSE:
                    // Home reached: hold where we are.
                    admittance.set_reference(current_tcp_pose);
                    robot_modes::run_pause_cycle(rtde_c, admittance, dt);
                    pose_ref = current_tcp_pose;
                    break;
            }

            // 7. Log
            double elapsed_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();
            if (telemetry_data.size() < telemetry_data.capacity()) telemetry_data.push_back(TelemetryData{elapsed_time, F_ext, current_qd, current_tcp_pose, pose_ref});

            rtde_c.waitPeriod(t_start);
        }

        // SAFETY: stop the motion before doing anything slow (file I/O).
        std::cout << "\nStopping robot..." << std::endl;
        rtde_c.speedStop();
        rtde_c.stopScript();

        std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "demo";
        std::filesystem::create_directories(folder);
        std::filesystem::path path = log_utils::unique_csv_path(folder, "UR_Robot_Log");
        std::ofstream file(path.string());
        file << "Time (s),Fx (N),Fy (N),Fz (N),Tx (Nm),Ty (Nm),Tz (Nm),Qd0,Qd1,Qd2,Qd3,Qd4,Qd5,"
             << "RefX,RefY,RefZ,RefRx,RefRy,RefRz,"
             << "ActX,ActY,ActZ,ActRx,ActRy,ActRz\n";
        for (const auto& log : telemetry_data) {
            file << log.time;
            for (int i = 0; i < 6; ++i) file << "," << log.f_ext[i];
            for (int i = 0; i < 6; ++i) file << "," << log.current_qd[i];
            for (int i = 0; i < 6; ++i) file << "," << log.pose_ref[i];
            for (int i = 0; i < 6; ++i) file << "," << log.current_tcp_pose[i];
            file << "\n";
        }
        file.close();
        std::cout << "Data saved to " << path.string() << std::endl;

    } catch (const std::exception& e) {
        // SAFETY: if the exception is thrown inside the loop, speedStop() above
        // is skipped and the robot is only stopped by whatever ur_rtde does when
        // rtde_c is destroyed. See REVIEW_NOTES.md (exception path).
        std::cerr << "Fatal error: " << e.what() << std::endl;
    }
    return 0;
}
