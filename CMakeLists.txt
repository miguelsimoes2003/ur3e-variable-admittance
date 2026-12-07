# =============================================================================
# UR3e admittance control (fixed and force-dependent variable damping)
#
# Configure (Windows, Visual Studio 2022/2026, x64), from the repository root:
#   cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
#         -Dur_rtde_DIR="<ur_rtde build>/ur_rtde" ^
#         -DEIGEN3_INCLUDE_DIR="<path>/eigen3" ^
#         -DBOOST_ROOT="<path>/boost_1_84_0"
#   cmake --build build --config Release
#
# Without ur_rtde only the library-independent equivalence test is built
# (useful to check the code compiles on any machine with Eigen).
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(UR3eAdmittance CXX)

# C++17 everywhere (inline variables in config/robot_config.h, std::filesystem).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(POLICY CMP0167)
  cmake_policy(SET CMP0167 OLD)   # keep the classic FindBoost used by ur_rtde
endif()

option(UR_ADM_BUILD_TESTS "Build the refactor equivalence test" ON)

# ---------------------------------------------------------------------------
# Dependencies (paths are cache variables: pass them with -D, never hard-code)
# ---------------------------------------------------------------------------
set(EIGEN3_INCLUDE_DIR "" CACHE PATH "Folder that contains Eigen/Dense")
if(NOT EIGEN3_INCLUDE_DIR)
  find_package(Eigen3 3.3 QUIET NO_MODULE)
  if(TARGET Eigen3::Eigen)
    get_target_property(EIGEN3_INCLUDE_DIR Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
  endif()
endif()
if(NOT EIGEN3_INCLUDE_DIR)
  message(FATAL_ERROR "Eigen not found: pass -DEIGEN3_INCLUDE_DIR=<path to eigen3>")
endif()

set(BOOST_ROOT "" CACHE PATH "Boost root (headers are needed by the ur_rtde headers on Windows)")

find_package(ur_rtde QUIET)

if(WIN32)
  add_compile_definitions(_WIN32_WINNT=0x0601)   # Windows 7+ API level for Boost.Asio (ur_rtde)
endif()
# M_PI: every source that uses it starts with #define _USE_MATH_DEFINES

# Experiment logs always go to <repo>/data/raw, wherever the .exe is started.
set(UR_ADM_DATA_DIR "${PROJECT_SOURCE_DIR}/data/raw")

# ---------------------------------------------------------------------------
# Robot applications
# ---------------------------------------------------------------------------
if(ur_rtde_FOUND)
  add_library(ur_admittance_core STATIC
    src/common/admittance_controller.cpp
    src/common/control_utils.cpp
    src/common/robot_modes.cpp
    src/common/ur_kinematics.cpp)
  target_include_directories(ur_admittance_core PUBLIC
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/config
    ${EIGEN3_INCLUDE_DIR})
  if(BOOST_ROOT)
    target_include_directories(ur_admittance_core PUBLIC ${BOOST_ROOT})
    if(MSVC)
      target_link_directories(ur_admittance_core PUBLIC ${BOOST_ROOT}/lib64-msvc-14.3)
    endif()
  endif()
  target_compile_definitions(ur_admittance_core PUBLIC UR_ADM_DATA_DIR="${UR_ADM_DATA_DIR}")
  target_link_libraries(ur_admittance_core PUBLIC ur_rtde::rtde)

  # One executable per experiment (see README, "Programs").
  set(UR_ADM_APPS
    main_adm                     # interactive demo
    main_adm_var                 # 5.5  variable vs fixed damping
    Stationary_dynamic_Filters   # 5.1  filter validation (sine / static)
    Static_Offset_Filter_Test    # 5.1  static offset / extra mass
    FT_sensor_reader             #      raw F/T noise recording
    Limit_testing_Wn_HandForce   # 5.2.1 wn sweep
    Limit_testing_K_HandForce    # 5.2.2 / 5.2.3 K and xi sweeps
    Limit_testing_K_ZeroForce    # 5.3.1 coupled static compliance
    Limits_testing_Force         # 5.3.2 coupled manual interaction
    Test_singularity             # 5.3.3 DLS near singularity
    adm_speedj                   # 5.4  linear elastic trajectory
    adm_speedj_volta             # 5.4  linear convergence trajectory
    adm_speedj_circ              # 5.4  circular elastic trajectory
    Circular_Path)               # 5.4  circular convergence trajectory
  foreach(app ${UR_ADM_APPS})
    add_executable(${app} src/apps/${app}.cpp)
    target_link_libraries(${app} PRIVATE ur_admittance_core)
  endforeach()
else()
  message(WARNING "ur_rtde not found (set -Dur_rtde_DIR=...): only the equivalence test will be built.")
endif()

# ---------------------------------------------------------------------------
# Refactor equivalence test (needs only Eigen)
# ---------------------------------------------------------------------------
if(UR_ADM_BUILD_TESTS)
  add_executable(test_refactor_equivalence
    tests/test_refactor_equivalence.cpp
    src/common/admittance_controller.cpp
    src/common/control_utils.cpp
    src/common/ur_kinematics.cpp)
  target_include_directories(test_refactor_equivalence PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/config
    ${EIGEN3_INCLUDE_DIR})
endif()
