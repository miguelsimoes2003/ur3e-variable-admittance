// =============================================================================
// FT_sensor_reader.cpp -- Records 20 s of raw and low-pass filtered F/T data
//                         (no motion; utility for noise measurements)
//
// The robot is NOT commanded (no speedJ): it only tares the built-in F/T
// sensor and logs getActualTCPForce() at 500 Hz, raw and through the 20 Hz
// first-order low-pass (rounded coefficients 0.2222 / 0.7778). You may touch or
// tap the gripper to see the effect on the data.
//
// Output: data/raw/FT_noise/Ruido_Sensor_FT.csv
// (this was the source of the early sensor-noise analysis; the final Section
// 5.1 figures use Stationary_dynamic_Filters instead).
// =============================================================================
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>

#include "log_utils.h"
#include "robot_config.h"

using namespace ur_rtde;

struct SensorLog {
    double time;
    std::vector<double> f_raw;        // flange wrench [N, N*m]
    std::vector<double> f_filtered;   // 20 Hz low-pass
};

int main() {
    const std::string ROBOT_IP = robot_config::kRobotIp;

    try {
        std::cout << "Connecting to the robot for the F/T sensor test..." << std::endl;
        RTDEControlInterface rtde_c(ROBOT_IP);
        RTDEReceiveInterface rtde_r(ROBOT_IP);
        std::cout << "Connected!" << std::endl;

        rtde_c.zeroFtSensor();   // start from zero
        std::cout << "Sensor tared." << std::endl;

        // Keep the data in RAM during the loop; writing files inside a 500 Hz loop breaks the timing.
        std::vector<SensorLog> samples;
        samples.reserve(11000);   // 20 s * 500 Hz + margin

        std::vector<double> F_filtered_prev = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

        std::cout << "\n>>> RECORDING 20 SECONDS <<<" << std::endl;
        std::cout << "You may move or tap the gripper to see the effect on the data." << std::endl;

        auto system_start_time = std::chrono::steady_clock::now();
        double t_elapsed = 0.0;

        while (t_elapsed < 20.0) {
            auto t_start = rtde_c.initPeriod();
            t_elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - system_start_time).count();

            std::vector<double> F_raw = rtde_r.getActualTCPForce();
            std::vector<double> F_filtered(6, 0.0);
            for (int i = 0; i < 6; ++i) {
                F_filtered[i] = 0.2222 * F_raw[i] + 0.7778 * F_filtered_prev[i];   // ~20 Hz low-pass
                F_filtered_prev[i] = F_filtered[i];
            }

            samples.push_back({t_elapsed, F_raw, F_filtered});
            rtde_c.waitPeriod(t_start);
        }

        std::cout << "\n>>> DONE. Writing CSV... <<<" << std::endl;

        std::filesystem::path folder = std::filesystem::path(robot_config::kDataDir) / "FT_noise";
        std::filesystem::create_directories(folder);
        std::filesystem::path path = log_utils::unique_csv_path(folder, "Ruido_Sensor_FT");
        std::ofstream file(path.string());
        file << "Tempo,Raw_Fx,Raw_Fy,Raw_Fz,Raw_Tx,Raw_Ty,Raw_Tz,Filt_Fx,Filt_Fy,Filt_Fz,Filt_Tx,Filt_Ty,Filt_Tz\n";
        for (const auto& s : samples) {
            file << s.time << ",";
            for (int i = 0; i < 6; ++i) file << s.f_raw[i] << ",";
            for (int i = 0; i < 5; ++i) file << s.f_filtered[i] << ",";
            file << s.f_filtered[5] << "\n";
        }
        file.close();
        std::cout << "Saved " << path.string() << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Fatal error: " << e.what() << std::endl;
    }
    return 0;
}
