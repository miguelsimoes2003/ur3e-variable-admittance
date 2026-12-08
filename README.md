# Force-Dependent Variable Damping for Physical Human-Robot Interaction with a UR3e Cobot

C++ code, MATLAB analysis scripts and sample data from the MSc dissertation in
Mechanical Engineering (Instituto Superior Técnico, Universidade de Lisboa,
2026):

> Miguel Ângelo da Costa Simões, *Force-Dependent Variable Damping for Physical
> Human-Robot Interaction with a UR3e Cobot*, MSc Dissertation, IST, 2026.
> *(link to the IST repository: to be added)*

The robot is controlled with a Cartesian **admittance controller** running in a
**500 Hz RTDE loop** ([ur_rtde](https://sdurobotics.gitlab.io/ur_rtde/)).
The wrench measured by the UR3e is turned into a commanded tip twist through a
virtual mass-spring-damper. That twist is mapped to joint velocities with
**Damped Least Squares** (DLS) differential kinematics and sent with `speedJ`.
The thesis contribution is a **force-dependent variable damping** law. The
robot is critically damped at rest and becomes lighter (less damped) while the
operator pushes it.

> ⚠️ This code moves a real robot. Read [Safety](#safety) before running anything.

---

## Contents

- [Hardware and software](#hardware-and-software)
- [Repository layout](#repository-layout)
- [Build](#build)
- [Running a program](#running-a-program)
- [Programs and thesis sections](#programs-and-thesis-sections)
- [The controller in a nutshell](#the-controller-in-a-nutshell)
- [Main parameters and where to change them](#main-parameters-and-where-to-change-them)
- [Data and MATLAB figures](#data-and-matlab-figures)
- [Safety](#safety)
- [Known limitations and future work](#known-limitations-and-future-work)
- [Credits](#credits)

---

## Hardware and software

**Hardware used in the experiments**

| Item | Details |
|---|---|
| Robot | Universal Robots **UR3e**, mounted on an aluminium rail (Human Robotics lab, IST) |
| Force/torque sensing | UR3e **F/T sensor built into the tool flange**, read through RTDE (`getActualTCPForce`, tared with `zeroFtSensor`). Despite the function name, in this setup the wrench is measured **at the flange**; the code moves it to the gripper tip (see [The controller in a nutshell](#the-controller-in-a-nutshell)) |
| Tool | **OnRobot RG2** gripper; fingertip 0.1885 m from the flange along tool z (`config/robot_config.h`); payload 0.84 kg set by the OnRobot URCap |
| PC | Windows 10/11 x64, wired Ethernet to the robot controller |

**Software**

| Tool | Version used | Notes |
|---|---|---|
| ur_rtde (SDU Robotics) | latest release available in April 2026, built from source | provides `ur_rtde::rtde` |
| Eigen | 3.4 | header-only; `Eigen::Vector<double, 6>` needs ≥ 3.4 |
| Boost | 1.84.0 (MSVC 14.3 binaries) | needed by the ur_rtde headers |
| Compiler | MSVC 19.50 (Visual Studio 2026, x64) | any C++17 compiler should work |
| CMake | 4.3 (≥ 3.16 required) | |
| MATLAB | R2020a or newer | `tiledlayout`, `exportgraphics`; Section 5.3.2 tfest script needs the System Identification Toolbox |
| URSim | e-Series (UR3e) | strongly recommended for first tests |

---

## Repository layout

```
.
├── CMakeLists.txt          build of the library, the 14 programs and the test
├── config/
│   └── robot_config.h      robot IP, control period, tool offset, data folder
├── include/                headers of the shared library
│   ├── admittance_controller.h   admittance law (fixed / variable damping)
│   ├── control_utils.h           filters, frames, saturation, DLS
│   ├── log_utils.h               CSV file naming (never overwrite)
│   ├── robot_modes.h             one-cycle actions used by the demo
│   ├── safety.h                  motion guard, robot-state and NaN checks, start confirmation
│   └── ur_kinematics.h           UR3e DH model and Jacobian
├── src/
│   ├── common/             implementation of the shared library
│   └── apps/               one program per experiment (see table below)
├── tests/
│   └── test_refactor_equivalence.cpp   proves the cleanup did not change the numbers
├── matlab/                 thesis figure scripts + thesis_style.m / thesis_save.m
├── data/
│   ├── sample/             two small example logs (in the repository)
│   └── raw/                full experiment logs (NOT in the repository, git-ignored)
├── docs/                   original test plan (notes)
├── LICENSE                 MIT
└── REVIEW_NOTES.md         issues found in the cleanup: what was fixed and what is still open
```

---

## Build

1. Build **ur_rtde** from source (see its documentation) with the same compiler
   and Boost version.
2. Get **Eigen 3.4** (headers only) and **Boost 1.84** (headers plus MSVC
   binaries).
3. Configure and build from the repository root. Paths are passed on the
   command line; nothing is hard-coded:

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
      -Dur_rtde_DIR="C:/path/to/ur_rtde/out/build/x64-Release/ur_rtde" ^
      -DEIGEN3_INCLUDE_DIR="C:/path/to/eigen3" ^
      -DBOOST_ROOT="C:/local/boost_1_84_0"
cmake --build build --config Release
```

(Use `"Visual Studio 18 2026"` for VS 2026. On Linux, drop `-G`/`-A` and
`BOOST_ROOT` if Boost is installed system-wide.)

4. **Run the equivalence test once** (it does not need the robot):

```bat
build\Release\test_refactor_equivalence.exe
```

It must print `PASS`. It checks that the shared functions give bit-identical
results to the original code used in the thesis.

If CMake cannot find ur_rtde, only the test is built. That is still useful to
check that the code compiles.

The Boost DLLs (`boost_*-vc143-mt-x64-1_84.dll`) must be next to the `.exe`
files or on the `PATH`.

---

## Running a program

1. Turn on the robot, release the brakes and put it in **Remote Control**
   mode, or run URSim.
2. Check the IP in `config/robot_config.h` (`kRobotIp`) and rebuild if you
   changed it.
3. Check the **payload** on the teach pendant (RG2: 0.84 kg, set by the
   OnRobot URCap). The wrench is read at the flange and moved to the tip in
   code with `kToolOffset`; if you change the tool, update that offset.
4. Run from any folder, e.g. `build\Release\main_adm.exe`. Programs that move
   to a start configuration ask you to press ENTER first. Logs are written to
   `data/raw/<experiment>/`; an existing file is never overwritten (`_dup1`, …).
5. **Ctrl+C** ends the loop cleanly (`speedStop`, `stopScript`, then the CSV is
   written).

A good first program is **`main_adm`** (interactive demo). Push the tool, let
go, and the virtual spring brings it back home.

---

## Programs and thesis sections

| Program (`src/apps/`) | Thesis | What it does | Log folder (`data/raw/`) |
|---|---|---|---|
| `main_adm` | – | Interactive demo: admittance / return home / hold | `demo/` |
| `FT_sensor_reader` | 5.1 (early) | 20 s of raw and filtered F/T data, no motion | `FT_noise/` |
| `Stationary_dynamic_Filters` | 5.1 | Static or known sine motion (Z/X); raw vs. filtered force and speed | `Filter_Validation/` |
| `Static_Offset_Filter_Test` | 5.1 | Gripper weight, payload switch, extra mass | `Filter_Validation/` |
| `Limit_testing_Wn_HandForce` | 5.2.1 | ωn sweep on one free axis, hand push and release | `Wn_Testes/` |
| `Limit_testing_K_HandForce` | 5.2.2, 5.2.3 | K / ξ sweep on one free axis, hand push and release | `Xi_Teste/` |
| `Limit_testing_K_ZeroForce` | 5.3.1 | Coupled 6-DOF, Kp/Ko sweeps, nobody touching | `Limit_testing_Coupled/` |
| `Limits_testing_Force` | 5.3.2 | Coupled 6-DOF manual guidance and recovery | `Limit_testing_Coupled_Recovery/` |
| `Test_singularity` | 5.3.3 | Pull the arm into the elbow singularity; logs manipulability and λ | `Singularity_Tests/` |
| `adm_speedj` | 5.4 | 45° straight-line path, elastic | `Path_test/` |
| `adm_speedj_volta` | 5.4 | Straight line with force pause + convergence gate | `Path_test/` |
| `adm_speedj_circ` | 5.4 | 90° arc, elastic | `Path_test/` |
| `Circular_Path` | 5.4 | 90° arc with debounced force pause + convergence gate | `Path_test/` |
| `main_adm_var` | 5.5 | Variable vs. fixed damping, trials T1–T4C | `VarAdm_test/` |

Every program has a header comment with the exact procedure, parameters,
signal path and output file names. Experiment parameters (gains, test lists,
durations) are at the top of each program, as they were when the thesis data
were recorded.

---

## The controller in a nutshell

One 500 Hz cycle (`initPeriod` … `waitPeriod`):

```
getActualTCPForce (flange) ─► wrench moved to the tool tip ─► low-pass 20 Hz ─► dead-zone ─► clamp ±45 N/±4 N·m
                                                                         │
getActualTCPPose/Speed ───────────────────────────────────────┐          ▼
                                                              ├─► AdmittanceController::step / step_variable
                                                              │          │  tip twist
                                                              │          ▼
getActualQ ─► Jacobian J(q) ─► DLS: qd = Jᵀ(JJᵀ + λ²I)⁻¹ v ◄── flange twist (v - ω×r) + saturation
                                     │
                                     ▼  joint saturation
                                  speedJ(qd, a, dt)
```

**Admittance law**, per axis, in base-frame axes (`src/common/admittance_controller.cpp`):

```
M ẍ + D ẋ + K (x − x_ref) = F_ext                     translation
M_o ω̇ + D_o ω + K_o (−e) = τ_ext,  e = log(R_ref R_currentᵀ)   rotation
```

`x`, `ẋ`, `ω` are measured. The measured speed is low-pass filtered at 12 Hz
because of the ~12 Hz resonance of the rail mounting. The virtual acceleration
is integrated once with forward Euler into the commanded twist,
`v[k] = v[k−1] + a[k]·dt`, which is norm-limited to 0.25 m/s and 2 rad/s.
Parameters are usually set from (K, ωn, ξ): `M = K/ωn²`, `D = 2ξ√(KM)`.

**Force-dependent variable damping** (`update_variable_damping`), per axis i:

```
D_i(F) = D_min + (D_crit − D_min) · exp(−β |F_i|),   D_crit = 2√(K_i M_i),  D_min = ξ_min D_crit
```

With no contact force the robot is critically damped. It is stable at rest and
rejects sensor noise. As the operator pushes, the damping decays towards
`D_min`, so the robot feels lighter. Thesis values: ξ_min = 0.25,
β = 0.08 N⁻¹ (translation); ξ_min = 0.75, β = 0.5 (N·m)⁻¹ (rotation).

**DLS** (`control_utils::dls_joint_velocities`): λ = 0 while the Yoshikawa
manipulability w = √|det(JJᵀ)| ≥ 0.02. Below that threshold λ grows linearly
up to 0.1, which bounds the joint velocities near singularities.

---

## Main parameters and where to change them

| Parameter | Value(s) in the thesis | Where |
|---|---|---|
| Robot IP | 192.168.122.97 (lab network) | `config/robot_config.h` → `kRobotIp` |
| Loop frequency | 500 Hz | `config/robot_config.h` → `kControlPeriod` (do not change) |
| Tool offset (flange → tip) | (0, 0, 0.1885) m | `config/robot_config.h` → `kToolOffset` |
| K, ωn, ξ per axis | per experiment | top of each `src/apps/*.cpp` |
| Variable damping ξ_min, β | 0.25 / 0.08, 0.75 / 0.5 | `main_adm_var.cpp` (`XI_MIN_*`, `BETA_*`) |
| Force filter cut-off | 20 Hz | each program (`lowpass_alpha(20.0, dt)`) |
| Velocity filter cut-off | 12 Hz | `AdmittanceController` (`set_velocity_filter_fc`) |
| Dead-zone | 2.5 N / 0.2 N·m (per axis) or 3.5 N / 0.25 N·m (norm, `main_adm_var`) | each program |
| Wrench clamp before the controller | ±45 N / ±4 N·m | `config/robot_config.h` → `kMaxForce`, `kMaxTorque` |
| DLS w_threshold, λ_max | 0.02, 0.1 | each program (`dls_joint_velocities(..., 0.02, 0.1)`) |
| Twist / joint saturation, speedJ acceleration | see `REVIEW_NOTES.md` #4 | each program |

---

## Data and MATLAB figures

- **Full logs** (about 1.6 GB) are **not public**: they are kept by the
  author. Ask him if you need them. The folder `data/raw/` is git-ignored; the
  scripts expect the logs in `data/raw/<folder>/` with the folder names listed
  above, and new runs of the programs write there too.
- **`data/sample/`** has two small logs to try the scripts and see the CSV
  format:
  - `VarAdm_T1_VAR_r1.csv`: Section 5.5, trial T1, variable damping;
  - `NormalInercia_RecoveryTest_Xi_Y_K2_Wn8_Xi400.csv`: single-axis recovery
    test.
- **MATLAB:** open any `matlab/section_*.m` and press Run. Paths are relative
  to the script. Figures are written to `matlab/figures/<section>/`, which is
  git-ignored. Each script's header names the thesis figure(s) it makes and
  the log(s) it reads. `thesis_style.m` and `thesis_save.m` give all figures
  the same look.

---

## Safety

- **Test first in URSim**, then on the real robot at reduced speed (set the
  speed slider on the pendant to 10–30 % for the first runs).
- **Keep the emergency stop within reach** of the person at the robot. Someone
  other than the operator should watch the PC.
- Configure **safety limits on the teach pendant** (joint/TCP speed, force,
  momentum, restricted planes). They are the real safety layer; the
  saturations in this code are not.
- Every program does a **`moveJ` to its start configuration immediately**
  after connecting. Make sure the workspace is clear before starting.
- `zeroFtSensor()` is called at the start of each trial. **Do not touch the
  tool** while the sensor is being tared.
- Built-in software safeguards (`include/safety.h`, added after the thesis):
  the arm is stopped on any exit path including exceptions, the loop stops on a
  protective/emergency stop or lost RTDE connection, a non-finite command is
  never sent, and the wrench fed to the controller is clamped. They do **not**
  replace the pendant safety configuration or the emergency stop.
- The saturation limits and `speedJ` accelerations still differ between
  programs (they are part of each experiment, `REVIEW_NOTES.md` #4); the ur_rtde
  watchdog is not enabled yet (#2).

---

## Known limitations and future work

- **Linear rail (guia linear) not integrated:** the robot is mounted on an
  aluminium rail but the rail axis is not part of the controller. Integrating it
  would add one redundant degree of freedom, e.g. with null-space control as in
  Palmelão's work.
- **External F/T sensor at the base not integrated:** all experiments use the
  UR3e built-in flange sensor. A base-mounted F/T sensor was planned but not
  connected.
- **Mounting resonance at ~12 Hz:** the measured speed is filtered with a
  first-order 12 Hz low-pass. A stiffer mounting would remove the 12 Hz peak,
  and the filter could then be raised to a higher order (or the cut-off moved).
- **Variable damping with K = 0:** the law uses D_crit = 2√(K·M), so an axis
  configured as a pure mass-damper (K = 0, free hand guiding) would get D = 0
  (no damping at all). Future work: define D_crit from a reference stiffness or
  from M and a target ωn, or impose a minimum damping (`REVIEW_NOTES.md` #13).
  No thesis trial used K = 0.
- ur_rtde watchdog not enabled (`REVIEW_NOTES.md` #2).
- The DLS damping and the variable-damping parameters were tuned on one robot
  pose set; other workspaces may need retuning.

---

## Credits

- **Author:** Miguel Ângelo da Costa Simões, MSc in Mechanical Engineering,
  Instituto Superior Técnico.
- **Base admittance controller with ur_rtde, filters and initial tests:**
  developed together with **Pedro Palmelão**. See his MSc dissertation,
  *Admitance Control with Null-Space Redundancy Resolution for a UR3e
  Colaborative Robot* (IST).
- **Initial parameters:** based on the MSc dissertation of **Samuel Vaz** (IST,
  2025).
- **Supervisors:** Prof. Jorge Martins and Prof. Rui Valejo Coelho.
- **Laboratory:** Human Robotics lab, Instituto Superior Técnico.
- **Libraries:** [ur_rtde](https://gitlab.com/sdurobotics/ur_rtde) (SDU
  Robotics), [Eigen](https://eigen.tuxfamily.org), [Boost](https://www.boost.org).

**License:** [MIT](LICENSE).
