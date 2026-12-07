# Review notes: open questions and suspected bugs

These issues came up during the code cleanup (December 2026). **None of them
was fixed.** As agreed, behaviour that reaches the robot was left exactly as it
was in the thesis experiments, and the shared code is checked to be
bit-identical to the original (`tests/test_refactor_equivalence.cpp`).
Each entry gives the file, line, problem and a suggestion. The author or
whoever continues the project decides what to change. Re-validate on the robot
after any change.

Severity: **[S]** safety-relevant · **[B]** probable bug · **[Q]** question / design choice · **[M]** minor / housekeeping

---

## Safety

### 1. [S] The exception path skips `speedStop()`
- **Where:** every program in `src/apps/`, e.g. `src/apps/main_adm_var.cpp:388`.
- **Problem:** the loop runs inside `try { ... }`. If an exception is thrown
  inside the loop (RTDE error, `std::vector` out of range, ...), control jumps
  straight to `catch`, which only prints the message. `speedStop()`/`stopScript()`
  are not called. What the robot does next depends on what the
  `RTDEControlInterface` destructor and the UR controller do when the client
  disappears. The last `speedJ` may be held for some time.
- **Suggestion:** call `rtde_c.speedStop()` in the `catch` block (inside its own
  `try`), or use a small RAII guard whose destructor calls `speedStop()`.
  Test the behaviour on URSim by throwing on purpose.

### 2. [S] No connection or program-state check inside the 500 Hz loop, and no watchdog
- **Where:** all loops in `src/apps/`.
- **Problem:** the loops never check `rtde_c.isProgramRunning()`,
  `rtde_c.isConnected()` / `rtde_r.isConnected()`, or the robot/safety mode.
  After a protective stop, or a stop from the pendant, the program keeps
  computing and sending `speedJ` commands. The admittance integrator also keeps
  integrating the force, so the commanded velocity can build up (up to the
  0.25 m/s limit) and is sent as soon as the robot becomes available again.
- **Suggestion:** each cycle, check `isProgramRunning()` and the safety mode
  (`rtde_r.getSafetyMode()`). Break the loop or call `reset_velocities()` when
  they are not normal. Consider `rtde_c.setWatchdog()` plus `kickWatchdog()`.

### 3. [S] `NaN` joint velocities become the maximum velocity
- **Where:** `src/common/control_utils.cpp:107` (`saturate_joints_minmax`). It
  is used by `main_adm_var`, `adm_speedj*`, `Circular_Path` and
  `Stationary_dynamic_Filters`.
- **Problem:** `std::max(-L, std::min(L, NaN))` returns `+L`. If the DLS ever
  produces a `NaN` (bad Jacobian, `NaN` from the sensor), each joint would be
  commanded at +1.5 rad/s. The other programs use `saturate_joints_if`, which
  leaves `NaN` as `NaN`. The test `tests/test_refactor_equivalence.cpp`
  documents both behaviours.
- **Suggestion:** before `speedJ`, check `qd.allFinite()`. If it fails, send
  zero velocity or call `speedStop()` and stop.

### 4. [S] Inconsistent safety limits between programs
- **Where:** see the table. The values come from the code.

  | Program | Wrench clamp | Cartesian clamp (flange) | Joint clamp | speedJ accel. |
  |---|---|---|---|---|
  | `robot_modes` (demo) | ±45 N / ±4 N·m | 0.25 m/s, 1 rad/s | 3 rad/s | 40 rad/s² |
  | `main_adm_var` | ±45 N / ±4 N·m | 0.25 m/s, 1 rad/s | 1.5 rad/s | 4 rad/s² |
  | `Limit_testing_*`, `Test_singularity` | **none** | 0.25 m/s, 1 rad/s | 3 rad/s | 40 rad/s² |
  | `Limits_testing_Force` | **none** | 0.25 m/s, 1 rad/s | 3 rad/s | 5 rad/s² |
  | `adm_speedj*`, `Circular_Path` | **none** | **0.5 m/s**, 1 rad/s | 1.5 rad/s | 5 rad/s² |

  The controller also applies a norm limit of 0.25 m/s and 2 rad/s
  (`src/common/admittance_controller.cpp:108,114`). The flange clamp of
  1 rad/s is the one that actually acts.
- **Problem:** 40 rad/s² of joint acceleration is very high for hand guiding.
  Without a wrench clamp, a collision spike goes straight into the admittance
  law.
- **Suggestion:** define one safety policy in `config/robot_config.h` (limits
  plus acceleration) and use it everywhere. Values to agree with the
  supervisors.

### 5. [S] The robot moves as soon as a program starts
- **Where:** `moveJ` at the start of almost every program, e.g.
  `src/apps/main_adm_var.cpp:205`.
- **Problem:** `moveJ` to the start configuration at 1.05 rad/s runs without
  any confirmation. The "skip if already there" test (`allclose`, 0.001 rad)
  hides this when the robot is already in place.
- **Suggestion:** print the target and ask for ENTER before `moveJ`.

---

## Probable bugs

### 6. [B] Out-of-range write for a rotational test about Rz
- **Where:** `src/apps/Limit_testing_K_HandForce.cpp:181`.
- **Problem:** the rotational branch ("XY" variant) writes `M_o[axis-2]`,
  `K_o[axis-2]`, `D_o[axis-2]`. For `axis = 5` (Rz) that is index 3 of a
  `Vector3d`, which is undefined behaviour (no bounds check in Release). For
  `axis = 3` (Rx) the code also frees Ry, and for `axis = 4` (Ry) it also frees
  Rz. This was probably intentional for the last runs, but it is not obvious
  from the parameters or the file name.
- **Suggestion:** decide whether the "two free axes" variant is wanted. If yes,
  write it explicitly (e.g. a second axis field in `TestParams`); if not, go
  back to opening only `axis-3`.

### 7. [B] Column `Actual_V_Filt_*` holds the unfiltered speed
- **Where:** `src/apps/Limit_testing_K_ZeroForce.cpp:262` (header) and the
  write loop right after it.
- **Problem:** the program writes `log.current_vel` (the raw RTDE speed) twice:
  once as `Actual_V*` and once as `Actual_V_Filt_*`. The thesis data in
  `data/raw/Limit_testing_Coupled/` have this issue. `section_5_3_1` does not
  read the column, so the thesis figures are not affected.
- **Suggestion:** store `current_vel_filtered` in the telemetry and write it to
  that column.

### 8. [B] The measured speed is filtered twice in `Limit_testing_K_ZeroForce`
- **Where:** `src/apps/Limit_testing_K_ZeroForce.cpp:197`.
- **Problem:** this is the only admittance program that passes an
  already-filtered speed (12 Hz) to `step()`, which filters it again at 12 Hz.
  The damping term then sees a second-order filter, with about twice the phase
  lag of the other trials. This may explain part of the rotational chatter in
  the 5.3.1 results. In `adm_speedj_circ` the same option exists but is off
  (`USE_VEL_FILTER = false`).
- **Suggestion:** confirm whether this was intended. If not, pass
  `current_tcp_speed` as the other programs do, and repeat the 5.3.1 trials.

### 9. [B] Telemetry vectors grow during the real-time loop
- **Where:**
  - `src/apps/Limits_testing_Force.cpp:126`: `reserve(10000)`, about 20 s, but
    `TRIAL_DURATION = 200 s` (line 71);
  - `src/apps/main_adm.cpp:106`: `reserve(50000)`, about 100 s, and the demo
    has no time limit;
  - the trajectory programs: `reserve(50000)`.
- **Problem:** once the reserve is used up, `push_back` reallocates and copies
  the whole log inside the 500 Hz loop. That gives timing spikes of several
  milliseconds that grow with the log size. Section 5.1 already found that slow
  calls in the loop break the 500 Hz timing.
- **Suggestion:** `reserve(duration / dt + margin)`, as `main_adm_var` already
  does, or write the log in blocks from another thread.

### 10. [B] Most programs overwrite an existing CSV
- **Where:** `Limit_testing_*`, `Limits_testing_Force`, `Test_singularity`,
  `adm_speedj*`, `Circular_Path`, `FT_sensor_reader`, `main_adm`.
- **Problem:** if a trial is run again with the same settings, the previous data
  file is lost. Only `main_adm_var` (`_dupN`), `Static_Offset_Filter_Test`
  (`_n`) and `Stationary_dynamic_Filters` (`_old_<timestamp>`) protect against
  this.
- **Suggestion:** move one "never overwrite" helper into `control_utils` and use
  it in every program.

---

## Questions and design choices to confirm

### 11. [Q] Pendant TCP vs. `kToolOffset`: make sure the offset is not counted twice
- **Where:** `config/robot_config.h` (`kToolOffset = (0, 0, 0.1885)`),
  `control_utils::wrench_at_tcp` and `tcp_twist_to_flange`.
- **Problem:** the code moves the wrench from the flange to the tip, and the
  tip twist back to the flange, with `kToolOffset`. It also uses
  `getActualTCPPose()` and `getActualTCPSpeed()` as the tip pose and speed.
  This is only consistent if the **TCP set on the teach pendant** matches these
  assumptions. If the pendant TCP is at the gripper tip, RTDE already reports
  pose, speed and wrench at the tip, and the extra 0.1885 m shift is applied a
  second time. Old code also had commented-out alternatives (0.2286 m and
  (-0.0013, -0.00075, 0.23687) m).
- **Suggestion:** write down the pendant TCP used in the thesis trials in the
  README. Verify on URSim with a known force applied at the tip.

### 12. [Q] Velocity filter: a first-order 12 Hz low-pass placed on a ~12 Hz resonance
- **Where:** `src/common/admittance_controller.cpp:36`.
- **Problem:** a first-order low-pass with fc = 12 Hz only attenuates a 12 Hz
  component by 3 dB (to about 0.71×) and adds 45° of phase lag at that
  frequency. If the aim is to reject the mounting resonance, a notch filter or
  a second-order filter with a lower cut-off would attenuate it much more. For
  comparison, the 20 Hz alternative attenuates 12 Hz by only about 1.3 dB.
- **Suggestion:** the trade-off chosen in the thesis (lag vs. rejection) should
  be stated in one sentence in the README / thesis.

### 13. [Q] Variable damping gives D = 0 on axes with K = 0
- **Where:** `src/common/admittance_controller.cpp:146,152`.
- **Problem:** D_crit = 2·√(K·M), so an axis set up as pure mass-damper
  (K = 0, typical for free hand guiding) gets D_crit = 0. The variable law
  then gives D = 0, i.e. a pure mass with no dissipation. All thesis trials
  had K > 0, so this was never triggered.
- **Suggestion:** if free-space axes are planned, define D_crit from a
  reference stiffness or set a minimum D.

### 14. [Q] Thesis data recorded by an older state of the code
- **Problem:** several test programs were edited after their data were
  recorded. The code reproduces the **last** configuration that was run, not
  necessarily the one behind each data folder:
  - `Limit_testing_K_HandForce.cpp`: its current `test_suite` is the ξ sweep.
    The K-sweep data (`Limit_testing_K_Recovery_finalizado`, July 2026) used
    other values and another output folder.
  - `Limit_testing_Wn_HandForce.cpp`: it wrote to
    `Limit_testing_Wn_Recovery/`; the data in `Wn_Testes/` were renamed by hand
    (`..._RecoveryTest_Wn_<axis>_...`).
  - `main_adm_var.cpp`: it wrote to `VarAdm_test_videos/`; the thesis data are
    in `VarAdm_test/`.
- **Suggestion:** write the full parameter set as a comment line at the top of
  each CSV, so every data file documents how it was produced.

### 15. [Q] Rounded filter coefficients in two programs
- **Where:** `src/apps/Limit_testing_Wn_HandForce.cpp:174` and
  `src/apps/FT_sensor_reader.cpp`.
- **Problem:** these two programs use 0.2222 / 0.7778. The exact value is
  α = 1 − e^(−2π·20·0.002) ≈ 0.22232. The difference is negligible, but the
  coefficients do not sum to exactly 1 and differ from the other programs.
  They were kept as-is to stay bit-identical.

---

## Minor / housekeeping

16. [M] `src/apps/Test_singularity.cpp:245`: the program does not call
    `rtde_c.stopScript()` at the end, unlike the others. It is left as it was.
17. [M] The DH parameters in `src/common/ur_kinematics.cpp` are the UR3e
    nominal values, not the robot's own calibration. This is fine for
    velocity-level control. Use the calibrated values if the Jacobian is ever
    used for accurate positioning.
18. [M] The base-frame convention is assumed, not documented. The Jacobian
    (DH base frame) and the RTDE base frame are assumed to coincide. This
    worked in the experiments; state it in the docs if someone ports the code
    to ROS (`base_link` is rotated 180° about z there).
19. [M] `Limits_testing_Force.cpp` is configured with the test name
    `"Teste_teste"` and a 200 s duration, which was the last debug run. Choose
    a name before running a real trial.
20. [M] **Compilation not verified after the cleanup.** Eigen and ur_rtde were
    not available on the machine used for the cleanup. Build on the lab PC and
    run `test_refactor_equivalence` (see README, "Build"). It must print
    `PASS` before the robot programs are used.
