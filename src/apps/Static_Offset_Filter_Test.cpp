// =============================================================================
// Static_Offset_Filter_Test.cpp -- thesis Section 5.1 (static offset / extra mass)
//
// Static force-filter test with the weight of the gripper as a constant force offset
//
// The built-in F/T sensor only measures relative to its last zero (zeroFtSensor = tare).
// To see the real weight of the gripper, the zero must be taken WITHOUT the gripper:
//
//   Mode [1] ZERO : robot without gripper, payload 0 kg on the teach pendant
//                   -> calls zeroFtSensor() and checks that the reading is ~0 N
//   Mode [2] TEST : gripper mounted again, payload still 0 kg on the teach pendant
//                   -> does NOT call zeroFtSensor(); the sensor now shows the gripper weight
//                   -> zero joint velocity (speedJ with zeros) for the chosen duration,
//                      logging raw and filtered (20 Hz) wrench at the tip
//   Mode [3] PAYLOAD SWITCH (gripper mounted, no need to remove it):
//                   payload on the teach pendant = gripper mass (e.g. 0.84 kg set by the OnRobot URCap)
//                   -> zeroFtSensor() with the gripper compensated, record phase A (~0 N),
//                   -> setPayload(0) from the program, record phase B (offset = gripper mass * g),
//                   -> restore the payload at the end. The CSV has a column Phase (0 = A, 1 = B).
//   Mode [4] EXTRA MASS (gripper mounted, normal payload on the pendant, e.g. a power bank as extra mass):
//                   -> zeroFtSensor() without the extra mass, record phase A (~0 N),
//                   -> pause: place the extra mass (e.g. power bank held by the gripper), press ENTER,
//                   -> record phase B (offset = weight of the extra mass). The CSV has a column Phase.
//
// Do not power off or restart the robot controller between mode 1 and mode 2,
// otherwise the zero may be lost.
//
// Output: data/raw/Filter_Validation/Validation_Static_{GripperOffset,
// PayloadSwitch,ExtraMass}[_n].csv, read by matlab/section_5_1_extra_mass.m.
// =============================================================================
#define _USE_MATH_DEFINES
#include <filesystem>
#include <cmath>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <iostream>
#include <iomanip>
#include <vector>
#include <string>
#include <fstream>
#include <chrono>
#include <csignal>
#include <atomic>
#include <thread>

#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>

#include "control_utils.h"
#include "robot_config.h"
#include "log_utils.h"
#include "safety.h"

using namespace ur_rtde;
using namespace Eigen;

std::atomic<bool> keep_running(true);
void signal_handler(int) { keep_running = false; }

struct Sample {
    double time;
    int phase;
    std::vector<double> F_raw, F_filt, V_raw, tcp;
};

// Mean of the raw force [N] over n control cycles (robot at rest), base axes.
Vector3d mean_force(RTDEControlInterface& c, RTDEReceiveInterface& r, int n) {
    Vector3d s = Vector3d::Zero();
    for (int k = 0; k < n; ++k) {
        auto t0 = c.initPeriod();
        std::vector<double> F = r.getActualTCPForce();
        s += Vector3d(F[0], F[1], F[2]);
        c.waitPeriod(t0);
    }
    return s / n;
}

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string ROBOT_IP = robot_config::kRobotIp;
    const double dt = robot_config::kControlPeriod;
    const double g = 9.81;

    std::cout << "=====================================================\n";
    std::cout << "  STATIC FORCE-FILTER TEST WITH THE GRIPPER WEIGHT\n";
    std::cout << "=====================================================\n";
    std::cout << "  [1] ZERO : zero the sensor (robot WITHOUT gripper, payload 0 kg)\n";
    std::cout << "  [2] TEST : record with the gripper mounted (payload 0 kg, no zeroing)\n";
    std::cout << "  [3] PAYLOAD SWITCH : gripper mounted, payload = gripper mass on the pendant;\n"
                 "      phase A compensated, phase B payload set to 0 by the program\n";
    std::cout << "  [4] EXTRA MASS : gripper mounted, normal payload; zero, record, add an extra mass, record\n";
    std::cout << "Choice: ";
    int mode = 0;
    std::cin >> mode;
    if (mode < 1 || mode > 4) { std::cerr << "Invalid choice." << std::endl; return 1; }

    double duration = 30.0;
    double payload_mass = 0.0;
    std::vector<double> payload_cog = {0.0, 0.0, 0.0};
    if (mode == 3) {
        std::cout << "Payload mass on the teach pendant [kg] (e.g. 0.84): ";
        std::cin >> payload_mass;
        std::cout << "Payload CoG on the teach pendant, cx cy cz [m]: ";
        std::cin >> payload_cog[0] >> payload_cog[1] >> payload_cog[2];
        if (payload_mass < 0.1) { std::cerr << "Mode 3 needs the gripper mass on the pendant (> 0.1 kg)." << std::endl; return 1; }
    }
    if (mode >= 2) {
        std::cout << (mode >= 3 ? "Duration of EACH phase [s] (default 30): " : "Test duration [s] (default 30): ");
        std::cin >> duration;
        if (duration <= 0.0) duration = 30.0;
    }

    if (mode == 3)
        std::cout << "\nConfirm on the teach pendant: Installation > Payload = " << payload_mass << " kg.\n";
    else if (mode == 4)
        std::cout << "\nKeep the normal gripper payload on the teach pendant. The extra mass must NOT be on the gripper yet.\n";
    else
        std::cout << "\nConfirm on the teach pendant: Installation > Payload = 0 kg, CoG = 0 0 0.\n";
    std::cout << (mode == 1 ? "Confirm that the gripper is REMOVED. " : "Confirm that the gripper is MOUNTED. ");
    std::cout << "Press ENTER to continue...";
    std::cin.ignore(); std::cin.get();

    // 20 Hz exponential filter, as in the controller
    const double fc_force = 20.0;
    const double alpha_f = control_utils::lowpass_alpha(fc_force, dt);     // ~0.2222
    const Vector3d r_tool_offset = robot_config::kToolOffset;               // flange -> tip [m]

    std::vector<Sample> log;
    log.reserve(static_cast<size_t>(2 * duration * 550));

    try {
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        safety::MotionGuard motion_guard(rtde_c);   // SAFETY: speedStop on any exit

        const std::vector<double> Home_q = {
            156.78 * M_PI / 180.0, -91.42 * M_PI / 180.0,  91.51 * M_PI / 180.0,
            -89.47 * M_PI / 180.0, -87.37 * M_PI / 180.0,  31.00 * M_PI / 180.0 };
        if (!control_utils::allclose(rtde_r.getActualQ(), Home_q, 0.005)) {
            std::cout << "Moving to the validation pose..." << std::endl;
            rtde_c.moveJ(Home_q, 1.0, 0.8);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));   // let the arm settle

        // ------------------------------------------------------------------ MODE 1
        if (mode == 1) {
            Vector3d before = mean_force(rtde_c, rtde_r, 500);
            rtde_c.zeroFtSensor();
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            Vector3d after = mean_force(rtde_c, rtde_r, 500);
            std::cout << std::fixed << std::setprecision(3);
            std::cout << "\nForce before zeroing: [" << before.transpose() << "] N\n";
            std::cout << "Force after  zeroing: [" << after.transpose()  << "] N  (should be ~0)\n";
            std::cout << "\nNow mount the gripper, keep the payload at 0 kg, and run mode 2." << std::endl;
            rtde_c.stopScript();
            return 0;
        }

        // ------------------------------------------------------------------ MODE 2 / 3
        std::cout << std::fixed << std::setprecision(3);
        if (mode == 3) {
            rtde_c.setPayload(payload_mass, payload_cog);          // make sure the gripper is compensated
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        if (mode >= 3) {
            rtde_c.zeroFtSensor();                                 // zero just before logging
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        Vector3d F0 = mean_force(rtde_c, rtde_r, 500);
        std::cout << "\nForce before logging: [" << F0.transpose() << "] N  |F| = " << F0.norm() << " N\n";
        if (mode == 2) {
            std::cout << "  -> mass ~ " << F0.norm() / g << " kg\n";
            if (F0.norm() < 2.0)
                std::cout << "WARNING: the offset is small; the sensor seems to have been zeroed with the gripper mounted.\n";
        }

        std::vector<double> F_prev(6, 0.0);                // filter starts at 0, as in the controller
        const std::vector<double> qd_zero(6, 0.0);
        auto t0 = std::chrono::steady_clock::now();
        const int n_phases = (mode >= 3) ? 2 : 1;

        for (int phase = 0; phase < n_phases && keep_running; ++phase) {
            if (phase == 1) {
                rtde_c.speedStop(10.0);
                if (mode == 3) {
                    std::cout << "\nPhase B: payload set to 0 kg by the program..." << std::endl;
                    rtde_c.setPayload(0.0, {0.0, 0.0, 0.0});
                    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                } else {
                    std::cout << "\n\nPlace the extra mass now (e.g. close the gripper on the power bank)."
                                 "\nDo NOT zero the sensor. Take the hands off the robot and press ENTER...";
                    std::cin.get();
                    std::this_thread::sleep_for(std::chrono::milliseconds(2000));   // let the swing die out
                }
                Vector3d F1 = mean_force(rtde_c, rtde_r, 250);
                std::cout << (mode == 3 ? "Force with payload 0: [" : "Force with the extra mass: [") << F1.transpose() << "] N  |F| = " << F1.norm()
                          << " N  -> mass ~ " << F1.norm() / g << " kg" << std::endl;
            }
            std::cout << "Recording " << (mode >= 3 ? (phase == 0 ? "phase A " : "phase B ") : "")
                      << "for " << duration << " s. Do not touch the robot." << std::endl;
            auto phase_start = std::chrono::steady_clock::now();
            double next_print = 1.0;
            while (keep_running) {
                auto t_start = rtde_c.initPeriod();
                if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }   // SAFETY
                auto now = std::chrono::steady_clock::now();
                double tp = std::chrono::duration<double>(now - phase_start).count();
                if (tp >= duration) break;
                double t = std::chrono::duration<double>(now - t0).count();

                std::vector<double> pose  = rtde_r.getActualTCPPose();
                std::vector<double> speed = rtde_r.getActualTCPSpeed();
                std::vector<double> F_raw = rtde_r.getActualTCPForce();

                // wrench at the tip (same transformation as the controller)
                Vector3d r_base = control_utils::tool_offset_in_base(pose, r_tool_offset);
                std::vector<double> F_tcp = control_utils::wrench_at_tcp(F_raw, r_base);

                // 20 Hz filter; NOT reset between phases, so the transient to the offset is visible
                std::vector<double> F_filt = control_utils::lowpass_update(F_tcp, alpha_f, F_prev);

                rtde_c.speedJ(qd_zero, 4.0, dt);          // zero velocity command, as in the admittance loop
                log.push_back({ t, phase, F_tcp, F_filt, speed, pose });

                if (tp >= next_print) {
                    std::cout << "\r t = " << std::setw(5) << std::setprecision(1) << tp << " s   F_filt = ["
                              << std::setprecision(2) << F_filt[0] << ", " << F_filt[1] << ", " << F_filt[2] << "] N   "
                              << std::flush;
                    next_print += 1.0;
                }
                rtde_c.waitPeriod(t_start);
            }
        }
        rtde_c.speedStop();
        if (mode == 3) {
            std::cout << "\nRestoring the payload: " << payload_mass << " kg" << std::endl;
            rtde_c.setPayload(payload_mass, payload_cog);
        }
        rtde_c.stopScript();
    } catch (const std::exception& e) {
        std::cerr << "\nFatal error: " << e.what() << std::endl;
        if (mode == 3) std::cerr << "CHECK THE PAYLOAD ON THE TEACH PENDANT (it may still be 0 kg)." << std::endl;
    }

    if (log.empty()) return 0;

    // --- write CSV (never overwrite an existing file) ---
    std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "Filter_Validation";
    std::filesystem::create_directories(folder);
    const std::string base = (mode == 4) ? "Validation_Static_ExtraMass"
                           : (mode == 3) ? "Validation_Static_PayloadSwitch" : "Validation_Static_GripperOffset";
    std::filesystem::path path = folder / (base + ".csv");
    for (int n = 2; std::filesystem::exists(path); ++n)
        path = folder / (base + "_" + std::to_string(n) + ".csv");

    std::ofstream csv(path.string());
    csv << "Time,Phase,"
        << "Fx_raw,Fy_raw,Fz_raw,Tx_raw,Ty_raw,Tz_raw,"
        << "Fx_filt,Fy_filt,Fz_filt,Tx_filt,Ty_filt,Tz_filt,"
        << "Actual_VX,Actual_VY,Actual_VZ,Actual_VRx,Actual_VRy,Actual_VRz,"
        << "ActX,ActY,ActZ,ActRx,ActRy,ActRz\n";
    csv << std::fixed << std::setprecision(6);
    for (const auto& s : log) {
        csv << s.time << "," << s.phase;
        for (double v : s.F_raw)  csv << "," << v;
        for (double v : s.F_filt) csv << "," << v;
        for (double v : s.V_raw)  csv << "," << v;
        for (double v : s.tcp)    csv << "," << v;
        csv << "\n";
    }
    std::cout << "\nData written to " << path.string() << " (" << log.size() << " samples)" << std::endl;
    if (mode != 3) std::cout << "Remember to set the payload on the teach pendant back to the gripper value." << std::endl;
    else std::cout << "Check on the teach pendant that the payload is back to the gripper value." << std::endl;
    return 0;
}
