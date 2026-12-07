// =============================================================================
// robot_config.h -- Lab-specific settings shared by every program
//
// This is the ONLY file you should need to edit when the setup changes
// (new robot IP, different tool, different data folder). Every value here is
// exactly the value that was hard-coded in each program during the thesis
// experiments; centralising them did not change any of them.
//
// Controller gains (M, D, K), filter cut-offs, dead-zones and saturation limits
// are NOT here on purpose: they are experiment parameters and are kept at the
// top of each program in src/apps/, next to the test they belong to, so that
// each program still documents exactly what was run for its thesis section.
// =============================================================================
#pragma once

#include <string>
#include <Eigen/Dense>

namespace robot_config {

// IP address of the UR3e controller on the lab network (Human Robotics lab, IST).
// For URSim running in a VM use the VM address instead (e.g. 192.168.80.128).
inline const std::string kRobotIp = "192.168.122.97";

// Real-time loop: 500 Hz, i.e. one RTDE cycle every 2 ms. ur_rtde's
// initPeriod()/waitPeriod() pair keeps this period on Windows.
// SAFETY: the UR3e RTDE interface is designed for 500 Hz; speedJ() is called
// with this same value as its 'time' argument, so changing it changes how long
// each velocity command is held by the robot controller.
constexpr double kControlFrequency = 500.0;            // [Hz]
constexpr double kControlPeriod    = 1.0 / 500.0;      // [s]

// Position of the tool tip (gripper fingertip) relative to the tool flange,
// expressed in the TOOL frame [m]. The UR3e F/T sensor is built into the
// flange and, in this setup, getActualTCPForce() returns the wrench measured
// AT THE FLANGE (despite its name). This offset is used to move that wrench to
// the gripper tip and to map the tip twist back to the flange (the DH Jacobian
// in ur_kinematics ends at the flange, without the TCP offset).
// Value for the OnRobot RG2 gripper used in the thesis experiments.
inline const Eigen::Vector3d kToolOffset(0.0, 0.0, 0.1885);   // [m]

// SAFETY: bounds on the wrench fed to the admittance law in every program
// (the values the thesis already used in main_adm_var and robot_modes).
// Thesis interactions stayed well below them (pushes of 15-30 N, ~1 N*m).
constexpr double kMaxForce  = 45.0;   // [N]   per axis
constexpr double kMaxTorque = 4.0;    // [N*m] per axis

// Root folder for experiment logs. CMake defines UR_ADM_DATA_DIR as
// <repository>/data/raw, so logs always land inside the repository no matter
// where the executable is started from. data/raw/ is git-ignored.
#ifdef UR_ADM_DATA_DIR
inline const std::string kDataDir = UR_ADM_DATA_DIR;
#else
inline const std::string kDataDir = "data/raw";
#endif

}  // namespace robot_config
