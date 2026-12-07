// =============================================================================
// main_adm_var.cpp -- Variable vs fixed damping trials (thesis Section 5.5)
//
// Runs ONE trial per execution. Choose the damping condition (MODE), the
// interaction task (TEST) and the repetition number (REP) in the configuration
// block below, rebuild, run. The console shows a live force bar with a target
// mark so that the operator can apply repeatable forces.
//
//   MODE: D_VARIABLE      force-dependent damping (AdmittanceController::step_variable)
//         D_FIXED_CRIT    fixed xi = 1
//         D_FIXED_MIN     fixed xi = xi_min (lowest damping of the variable law)
//         D_FIXED_XI08    fixed xi = 0.8
//   TEST: T1 push ~100 mm in +x, hold 1 s, release (x3)
//         T2 hold ~15 N in +x for ~3 s, release (x3)
//         T3 twist about rz (~1 N*m), hold, release (x3)
//         T4A rest 30 s, nobody touches the robot
//         T4B shake the tool along x at 1-3 Hz for ~10 s
//         T4C push to ~20 N and release suddenly (x3)
//
// Parameters: K = 200 N/m, wn = 5 rad/s (translation); K_o = 4 N*m/rad
// (2 about z), wn = 4 rad/s (rotation); xi_min_p = 0.25, beta_p = 0.08 1/N,
// xi_min_o = 0.75, beta_o = 0.5 1/(N*m). Force filter 20 Hz, velocity filter
// 12 Hz, continuous dead-zone 3.5 N / 0.25 N*m.
//
// Output: data/raw/VarAdm_test/VarAdm_<TEST>_<MODE>_r<REP>.csv (never
// overwritten: a _dupN suffix is added). Read by
// matlab/section_5_5_variable_damping.m and matlab/section_5_5_t4b_shaking.m.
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

// =====================================================================
//  TRIAL CONFIGURATION (edit only this block before each trial)
// =====================================================================
enum DampingMode { D_VARIABLE = 0, D_FIXED_CRIT = 1, D_FIXED_MIN = 2, D_FIXED_XI08 = 3 };
enum TestType    { T1_PUSH_X = 1, T2_FORCE_STEP = 2, T3_ROTATION = 3,
                   T4A_REST = 4,  T4B_SHAKE = 5,     T4C_RELEASE = 6 };

const DampingMode MODE = D_FIXED_MIN;   // last trial run for the thesis
const TestType    TEST = T4B_SHAKE;
const int         REP  = 1;             // repetition number (1..5)

// Variable-damping law / fixed comparison values
const double XI_MIN_P = 0.25, BETA_P = 0.08;   // translation (D_min = 20 N*s/m with K = 200, wn = 5)
const double XI_MIN_O = 0.75, BETA_O = 0.5;    // rotation
const double FC_VEL   = 12.0;                  // measured-speed filter inside step() [Hz]

// Console force bar
const double BAR_F_MAX   = 40.0;   // N    (full scale of the force bar)
const double BAR_T_MAX   = 3.0;    // N*m  (full scale of the torque bar)
const int    BAR_WIDTH   = 30;     // characters
const double F_WARNING   = 25.0;   // N  -> "HIGH FORCE" warning
// =====================================================================

std::atomic<bool> keep_running(true);
void signal_handler(int) { keep_running = false; }

// The short codes below are part of the CSV file names read by MATLAB:
// do not change them.
static std::string mode_name(DampingMode m) {
    switch (m) {
        case D_VARIABLE:   return "VAR";
        case D_FIXED_CRIT: return "XI1";
        case D_FIXED_MIN:  return "XIMIN";
        case D_FIXED_XI08: return "XI08";
    }
    return "?";
}
static std::string test_name(TestType t) {
    switch (t) {
        case T1_PUSH_X:     return "T1";
        case T2_FORCE_STEP: return "T2";
        case T3_ROTATION:   return "T3";
        case T4A_REST:      return "T4A";
        case T4B_SHAKE:     return "T4B";
        case T4C_RELEASE:   return "T4C";
    }
    return "?";
}
static std::string instructions(TestType t) {
    switch (t) {
        case T1_PUSH_X:
            return "T1: push the tool ~100 mm in +x (target ~15 N, '|' mark on the bar), hold 1 s and RELEASE by opening the hand.\n"
                   "    Repeat 3 times in the same trial, ~3 s pause between pushes.";
        case T2_FORCE_STEP:
            return "T2: push in +x up to the '|' mark (15 N) in ~0.5 s and KEEP the force there ('OK' shows) for ~3 s.\n"
                   "    Then release by opening the hand. Wait ~4 s and repeat. 3 pushes per trial.";
        case T3_ROTATION:
            return "T3: twist the tool about rz (target ~1 N*m), hold 1 s and release. Repeat 3 times.";
        case T4A_REST:
            return "T4A: do NOT touch the robot. The trial stops by itself after 30 s.";
        case T4B_SHAKE:
            return "T4B: grab the tool and shake it along x at 1-3 Hz for ~10 s; then release.";
        case T4C_RELEASE:
            return "T4C: push in +x up to ~20 N ('|' mark) and release SUDDENLY. Repeat 3 times.";
    }
    return "";
}

// ASCII bar: '#' up to the value, '|' at the target mark.
static std::string bar(double v, double vmax, int width, double target) {
    int n = static_cast<int>(std::round(std::min(std::abs(v), vmax) / vmax * width));
    std::string s(width, ' ');
    for (int i = 0; i < n; ++i) s[i] = '#';
    if (target > 0.0) {
        int m = static_cast<int>(std::round(std::min(target, vmax) / vmax * width));
        if (m >= 1 && m <= width && n < m) s[m - 1] = '|';
    }
    return "[" + s + "]";
}

struct TelemetryData {
    double time;
    std::vector<double> f_raw;          // flange wrench from RTDE [N, N*m]
    std::vector<double> f_tcp_filt;     // tip wrench, filtered, before the dead-zone
    std::vector<double> f_active;       // wrench actually fed to the controller
    std::vector<double> f_dot_filtered; // filtered force derivative (variable mode)
    std::vector<double> pose_ref;
    std::vector<double> current_tcp_pose;
    std::vector<double> current_tcp_speed;
    std::vector<double> current_qd;
    std::vector<double> M_diag;
    std::vector<double> K_diag;
    std::vector<double> D_diag;
};

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;
    const double dt = robot_config::kControlPeriod;

    const double MAX_DURATION = (TEST == T4A_REST) ? 30.0 : 60.0;   // [s] (Ctrl+C ends earlier)
    double bar_target = 0.0;
    if (TEST == T1_PUSH_X)     bar_target = 15.0;
    if (TEST == T2_FORCE_STEP) bar_target = 15.0;
    if (TEST == T4C_RELEASE)   bar_target = 20.0;
    if (TEST == T3_ROTATION)   bar_target = 1.0;

    try {
        std::cout << "Connecting to robot at " << ROBOT_IP << "..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit
        safety::confirm_workspace_clear();
        std::cout << "Connected!" << std::endl;

        // ---------------- Nominal parameters (M = K/wn^2, D = 2 xi sqrt(K M)) ----------------
        double K_p_val  = 200.0, Wn_p_val = 5.0, Xi_p_val = 1.0;
        double K_o_val  = 4.0,   K_o_val_z = 2.0, Wn_o_val = 4.0, Xi_o_val = 1.0;

        double M_p_calc   = K_p_val / (Wn_p_val * Wn_p_val);
        double D_p_calc   = 2.0 * Xi_p_val * std::sqrt(K_p_val * M_p_calc);
        double M_o_calc   = K_o_val / (Wn_o_val * Wn_o_val);
        double D_o_calc   = 2.0 * Xi_o_val * std::sqrt(K_o_val * M_o_calc);
        double M_o_calc_z = K_o_val_z / (Wn_o_val * Wn_o_val);
        double D_o_calc_z = 2.0 * Xi_o_val * std::sqrt(K_o_val_z * M_o_calc_z);

        Vector3d M_p(M_p_calc, M_p_calc, M_p_calc);
        Vector3d K_p(K_p_val, K_p_val, K_p_val);
        Vector3d D_p(D_p_calc, D_p_calc, D_p_calc);
        Vector3d M_o(M_o_calc, M_o_calc, M_o_calc_z);
        Vector3d K_o(K_o_val, K_o_val, K_o_val_z);
        Vector3d D_o(D_o_calc, D_o_calc, D_o_calc_z);

        AdmittanceController admittance(M_p, K_p, D_p, M_o, K_o, D_o, dt);
        admittance.set_velocity_filter_fc(FC_VEL);
        admittance.set_variable_damping_params(XI_MIN_P, BETA_P, XI_MIN_O, BETA_O);

        // Damping condition of this trial
        switch (MODE) {
            case D_VARIABLE:   break;   // D(t) updated inside step_variable()
            case D_FIXED_CRIT: admittance.set_fixed_damping_ratio(1.0, 1.0); break;
            case D_FIXED_MIN:  admittance.set_fixed_damping_ratio(XI_MIN_P, XI_MIN_O); break;
            case D_FIXED_XI08: admittance.set_fixed_damping_ratio(0.8, 0.8); break;
        }

        // ---------------- Fixed start configuration [rad] ----------------
        std::vector<double> Pos = {
            156.78 * M_PI / 180, -91.42 * M_PI / 180, 91.51 * M_PI / 180,
            -89.47 * M_PI / 180, -87.37 * M_PI / 180, 31 * M_PI / 180
        };
        rtde_c.moveJ(Pos, 1.05, 1.4);

        // ---------------- Instructions and start ----------------
        std::cout << "\n==============================================================\n"
                  << " Trial " << test_name(TEST) << "  |  Damping " << mode_name(MODE)
                  << "  |  Repetition " << REP << "\n"
                  << "==============================================================\n"
                  << instructions(TEST) << "\n\n"
                  << "Press ENTER to zero the sensor and start recording (Ctrl+C stops)..." << std::flush;
        std::cin.get();

        std::this_thread::sleep_for(std::chrono::milliseconds(500));   // robot at rest before taring
        rtde_c.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        std::vector<double> pose_initial = rtde_r.getActualTCPPose();
        admittance.set_reference(pose_initial);
        admittance.reset_velocities();

        // Force low-pass (20 Hz) on the tip wrench
        std::vector<double> F_filtered_prev(6, 0.0);
        std::vector<double> F_TCP_filtered(6, 0.0);
        const double fc_forca = 20.0;
        const double alpha_forca = control_utils::lowpass_alpha(fc_forca, dt);

        const Vector3d r_tool_offset = robot_config::kToolOffset;
        const double force_deadzone  = 3.5;   // [N]
        const double torque_deadzone = 0.25;  // [N*m]

        std::vector<TelemetryData> telemetry_data;
        telemetry_data.reserve(static_cast<size_t>(MAX_DURATION / dt) + 1000);

        std::cout << "\n>>> Recording <<<\n" << std::endl;
        auto system_start_time = std::chrono::steady_clock::now();
        long loop_counter = 0;

        while (keep_running) {
            auto t_start = rtde_c.initPeriod();
            if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY
            loop_counter++;

            // 1. Readings
            std::vector<double> F_raw             = rtde_r.getActualTCPForce();
            std::vector<double> current_tcp_pose  = rtde_r.getActualTCPPose();
            std::vector<double> current_tcp_speed = rtde_r.getActualTCPSpeed();
            std::vector<double> current_q         = rtde_r.getActualQ();
            std::vector<double> current_qd        = rtde_r.getActualQd();

            // 2. Wrench to the tool tip
            Vector3d r_base = control_utils::tool_offset_in_base(current_tcp_pose, r_tool_offset);
            std::vector<double> F_TCP = control_utils::wrench_at_tcp(F_raw, r_base);

            // 3. Low-pass
            F_TCP_filtered = control_utils::lowpass_update(F_TCP, alpha_forca, F_filtered_prev);
            Vector3d force_vec(F_TCP_filtered[0], F_TCP_filtered[1], F_TCP_filtered[2]);
            Vector3d torque_vec(F_TCP_filtered[3], F_TCP_filtered[4], F_TCP_filtered[5]);

            // 4. Continuous (norm-based) dead-zone: below the threshold the
            //    wrench is zero; above it the threshold is subtracted from the
            //    norm, so there is no step in the controller input when contact
            //    starts (unlike the per-axis hard dead-zone of the older tests).
            Vector3d force_active = Vector3d::Zero();
            Vector3d torque_active = Vector3d::Zero();
            double f_norm = force_vec.norm();
            if (f_norm > force_deadzone) force_active = force_vec * ((f_norm - force_deadzone) / f_norm);
            double tau_norm = torque_vec.norm();
            if (tau_norm > torque_deadzone) torque_active = torque_vec * ((tau_norm - torque_deadzone) / tau_norm);

            // SAFETY: bound the wrench fed to the admittance law.
            std::vector<double> F_active = {
                std::max(-45.0, std::min(45.0, force_active.x())),
                std::max(-45.0, std::min(45.0, force_active.y())),
                std::max(-45.0, std::min(45.0, force_active.z())),
                std::max(-4.0,  std::min(4.0,  torque_active.x())),
                std::max(-4.0,  std::min(4.0,  torque_active.y())),
                std::max(-4.0,  std::min(4.0,  torque_active.z()))
            };

            // 5. Admittance (variable or fixed D)
            std::vector<double> v_desired = (MODE == D_VARIABLE)
                ? admittance.step_variable(F_active, current_tcp_speed, current_tcp_pose)
                : admittance.step(F_active, current_tcp_speed, current_tcp_pose);

            // 6. Tip twist -> flange twist; SAFETY: Cartesian saturation
            Vector6d v_des_eigen = control_utils::tcp_twist_to_flange(v_desired, r_base);
            control_utils::saturate_twist(v_des_eigen, 0.25, 1.0);          // [m/s], [rad/s]

            // 7. DLS; SAFETY: joint saturation 1.5 rad/s, speedJ acceleration 4 rad/s^2
            Vector6d qd_target_eigen = control_utils::dls_joint_velocities(current_q, v_des_eigen, 0.02, 0.1).qd;
            control_utils::saturate_joints_minmax(qd_target_eigen, 1.5);

            std::vector<double> qd_target(qd_target_eigen.data(), qd_target_eigen.data() + 6);
            if (!safety::all_finite(qd_target)) { keep_running = false; break; }   // SAFETY
            rtde_c.speedJ(qd_target, 4.0, dt);

            // 8. Telemetry
            double elapsed_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();
            Vector3d mp = admittance.get_M_p(), mo = admittance.get_M_o();
            Vector3d kp = admittance.get_K_p(), ko = admittance.get_K_o();
            Vector3d dp = admittance.get_D_p(), d_o = admittance.get_D_o();

            if (telemetry_data.size() < telemetry_data.capacity()) telemetry_data.push_back(TelemetryData{
                elapsed_time, F_raw, F_TCP_filtered, F_active, admittance.get_F_dot_filtered(),
                pose_initial, current_tcp_pose, current_tcp_speed, current_qd,
                {mp.x(), mp.y(), mp.z(), mo.x(), mo.y(), mo.z()},
                {kp.x(), kp.y(), kp.z(), ko.x(), ko.y(), ko.z()},
                {dp.x(), dp.y(), dp.z(), d_o.x(), d_o.y(), d_o.z()}
            });

            // 9. Console force bar at 10 Hz (printing every cycle would disturb the 500 Hz loop)
            if (loop_counter % 50 == 0) {
                double dx_mm = 0.0;
                for (int i = 0; i < 3; ++i) dx_mm += std::pow(current_tcp_pose[i] - pose_initial[i], 2);
                dx_mm = 1000.0 * std::sqrt(dx_mm);

                std::ostringstream os;
                os << std::fixed << std::setprecision(1)
                   << test_name(TEST) << " " << mode_name(MODE) << " r" << REP << " | ";
                if (TEST == T3_ROTATION) {
                    os << "T " << std::setw(4) << tau_norm << " Nm "
                       << bar(tau_norm, BAR_T_MAX, BAR_WIDTH, bar_target)
                       << " | F " << std::setw(4) << f_norm << " N";
                } else {
                    os << "F " << std::setw(5) << f_norm << " N "
                       << bar(f_norm, BAR_F_MAX, BAR_WIDTH, bar_target)
                       << " | T " << std::setprecision(2) << tau_norm << " Nm" << std::setprecision(1);
                }
                os << " | Dx " << std::setw(4) << dp.x() << " | d " << std::setw(5) << dx_mm << " mm"
                   << " | " << std::setw(4) << elapsed_time << " s";
                const double prim = (TEST == T3_ROTATION) ? tau_norm : f_norm;
                const double tol  = (TEST == T3_ROTATION) ? 0.15 : 1.5;   // "OK" band around the target
                if (f_norm > F_WARNING)                                         os << "  << HIGH FORCE   ";
                else if (bar_target > 0 && std::abs(prim - bar_target) <= tol)  os << "  OK (on target)  ";
                else                                                            os << "                  ";
                std::cout << "\r" << os.str() << std::flush;
            }

            if (elapsed_time >= MAX_DURATION) {
                std::cout << "\n\nMaximum trial time reached (" << MAX_DURATION << " s)." << std::endl;
                break;
            }

            rtde_c.waitPeriod(t_start);
        }

        std::cout << "\nStopping robot motion..." << std::endl;
        rtde_c.speedStop();
        rtde_c.stopScript();

        // ---------------- CSV ----------------
        std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "VarAdm_test";
        std::filesystem::create_directories(folder);
        std::string base = "VarAdm_" + test_name(TEST) + "_" + mode_name(MODE) + "_r" + std::to_string(REP);
        std::filesystem::path path = folder / (base + ".csv");
        for (int k = 1; std::filesystem::exists(path); ++k)            // never overwrite
            path = folder / (base + "_dup" + std::to_string(k) + ".csv");

        std::ofstream file(path.string());
        file << "Time(s),"
             << "RawFx,RawFy,RawFz,RawTx,RawTy,RawTz,"
             << "FiltFx,FiltFy,FiltFz,FiltTx,FiltTy,FiltTz,"
             << "ActiveFx,ActiveFy,ActiveFz,ActiveTx,ActiveTy,ActiveTz,"
             << "FdotX,FdotY,FdotZ,TdotX,TdotY,TdotZ,"
             << "RefX,RefY,RefZ,RefRx,RefRy,RefRz,"
             << "ActX,ActY,ActZ,ActRx,ActRy,ActRz,"
             << "Vx,Vy,Vz,Wx,Wy,Wz,"
             << "Qd0,Qd1,Qd2,Qd3,Qd4,Qd5,"
             << "Mx,My,Mz,MoX,MoY,MoZ,"
             << "Kx,Ky,Kz,KoX,KoY,KoZ,"
             << "Dx,Dy,Dz,DoX,DoY,DoZ,"
             << "Mode,Test,Rep\n";

        auto put6 = [&file](const std::vector<double>& v) {
            for (int i = 0; i < 6; ++i) file << v[i] << ",";
        };
        for (const auto& log : telemetry_data) {
            file << log.time << ",";
            put6(log.f_raw); put6(log.f_tcp_filt); put6(log.f_active); put6(log.f_dot_filtered);
            put6(log.pose_ref); put6(log.current_tcp_pose); put6(log.current_tcp_speed); put6(log.current_qd);
            put6(log.M_diag); put6(log.K_diag); put6(log.D_diag);
            file << static_cast<int>(MODE) << "," << static_cast<int>(TEST) << "," << REP << "\n";
        }
        file.close();
        std::cout << "Data saved to " << path.string() << std::endl;

    } catch (const std::exception& e) {
        // SAFETY: see REVIEW_NOTES.md (exception path skips speedStop()).
        std::cerr << "Fatal exception: " << e.what() << std::endl;
    }
    return 0;
}
