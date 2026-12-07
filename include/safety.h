// =============================================================================
// safety.h -- Run-time safety helpers shared by every robot program
//
// Added after the thesis (REVIEW_NOTES.md items 1, 2, 3, 5). None of these
// changes the control law: they only stop the robot in situations the
// original code did not handle (exceptions, protective stops, lost RTDE
// connection, non-finite commands) and ask for confirmation before the first
// motion.
//
// Typical use in a program:
//
//   RTDEControlInterface rtde_c(ip);  RTDEReceiveInterface rtde_r(ip);
//   safety::MotionGuard motion_guard(rtde_c);         // stops on any exit path
//   safety::confirm_workspace_clear();                 // before the first moveJ
//   while (keep_running) {
//       auto t_start = rtde_c.initPeriod();
//       if (!safety::robot_ready(rtde_c, rtde_r)) { keep_running = false; break; }
//       ...
//       if (!safety::all_finite(qd_target)) { keep_running = false; break; }
//       rtde_c.speedJ(qd_target, acc, dt);
//       rtde_c.waitPeriod(t_start);
//   }
// =============================================================================
#pragma once

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>

namespace safety {

/// SAFETY: RAII guard. Its destructor runs on EVERY way out of the scope,
/// including an exception thrown inside the 500 Hz loop, and stops the arm
/// with speedStop() if the RTDE control script is still running. Declare it
/// right after the RTDEControlInterface so it is destroyed before it.
/// On the normal path the programs already call speedStop()/stopScript();
/// then the script is no longer running and the guard does nothing.
class MotionGuard {
public:
    explicit MotionGuard(ur_rtde::RTDEControlInterface& rtde_c) : rtde_c_(rtde_c) {}
    MotionGuard(const MotionGuard&) = delete;
    MotionGuard& operator=(const MotionGuard&) = delete;
    ~MotionGuard() {
        try {
            if (rtde_c_.isConnected() && rtde_c_.isProgramRunning()) {
                std::cerr << "\n[SAFETY] Leaving the program with the control script running: speedStop()." << std::endl;
                rtde_c_.speedStop();
            }
        } catch (...) {
            // Never throw from a destructor; the UR controller still has its own limits.
        }
    }
private:
    ur_rtde::RTDEControlInterface& rtde_c_;
};

/// SAFETY: true when it is safe to keep commanding the robot this cycle:
/// both RTDE connections are up, the ur_rtde control script is running and the
/// robot safety mode is NORMAL (1) or REDUCED (2). Anything else (protective
/// stop, safeguard stop, emergency stop, fault, script stopped from the
/// pendant, cable pulled) returns false and prints why, so that the loop can
/// stop instead of integrating the force into a growing velocity command.
/// The checks read values that ur_rtde already keeps in memory, so they are
/// cheap enough for the 500 Hz loop.
inline bool robot_ready(ur_rtde::RTDEControlInterface& rtde_c, ur_rtde::RTDEReceiveInterface& rtde_r) {
    if (!rtde_c.isConnected() || !rtde_r.isConnected()) {
        std::cerr << "\n[SAFETY] RTDE connection lost. Stopping the loop." << std::endl;
        return false;
    }
    if (!rtde_c.isProgramRunning()) {
        std::cerr << "\n[SAFETY] The ur_rtde control script is not running (stopped on the pendant?). Stopping the loop." << std::endl;
        return false;
    }
    const int safety_mode = rtde_r.getSafetyMode();
    if (safety_mode != 1 && safety_mode != 2) {   // 1 = NORMAL, 2 = REDUCED
        std::cerr << "\n[SAFETY] Robot safety mode " << safety_mode
                  << " (not NORMAL/REDUCED: protective or emergency stop?). Stopping the loop." << std::endl;
        return false;
    }
    return true;
}

/// SAFETY: true if every element is finite. Checked on the joint-velocity
/// command right before speedJ(): a NaN or Inf (e.g. from a bad sensor sample
/// or a numerical failure in the DLS) must never reach the robot. Note that the
/// min/max saturation would have turned a NaN into +limit.
inline bool all_finite(const std::vector<double>& v) {
    for (double x : v) {
        if (!std::isfinite(x)) {
            std::cerr << "\n[SAFETY] Non-finite joint velocity command. Stopping the loop." << std::endl;
            return false;
        }
    }
    return true;
}

/// SAFETY: asks the operator to confirm before the program moves the robot
/// (moveJ to the start configuration happens right after this).
/// @param discard_pending_line set true when the program has just read a value
///        with std::cin >> x, so the leftover end-of-line does not answer the
///        prompt by itself.
inline void confirm_workspace_clear(bool discard_pending_line = false) {
    if (discard_pending_line) std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    std::cout << "\n[SAFETY] The robot will now move to its start configuration.\n"
                 "         Check that the workspace is clear and the emergency stop is within reach.\n"
                 "         Press ENTER to continue (Ctrl+C to abort)..." << std::flush;
    std::string dummy;
    std::getline(std::cin, dummy);
}

}  // namespace safety
