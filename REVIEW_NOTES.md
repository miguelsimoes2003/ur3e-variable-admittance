# Review notes

Issues found during the code cleanup (December 2026) and what was done with
each one. Items marked **FIXED** were corrected after the thesis, with the
author's approval. Items marked **OPEN** or **KEPT** are left for whoever
continues the project. Re-validate on the robot (URSim first) after any change.

Severity: **[S]** safety · **[B]** bug · **[Q]** question / design choice · **[M]** minor

| # | Item | Status |
|---|---|---|
| 1 | [S] Exception inside the loop skipped `speedStop()` | **FIXED** |
| 2 | [S] No check for protective stop / lost connection | **FIXED** (watchdog still OPEN) |
| 3 | [S] `NaN` command became +limit | **FIXED** |
| 4 | [S] Safety limits differ between programs | **PARTLY FIXED** (wrench clamp everywhere) |
| 5 | [S] `moveJ` without confirmation | **FIXED** |
| 6 | [B] Out-of-range index for a rotational test about Rz | **FIXED** |
| 7 | [B] `Actual_V_Filt_*` held the raw speed | **FIXED** |
| 8 | [B] Speed filtered twice in `Limit_testing_K_ZeroForce` | **FIXED** |
| 9 | [B] Log vectors reallocated inside the 500 Hz loop | **FIXED** |
| 10 | [B] CSV files overwritten | **FIXED** |
| 11 | [Q] Tool offset vs. pendant TCP | **CLARIFIED** |
| 12 | [Q] First-order 12 Hz filter on a 12 Hz resonance | **KEPT** (future work) |
| 13 | [Q] Variable damping gives D = 0 when K = 0 | **FUTURE WORK** (README) |
| 14 | [Q] Thesis data recorded with older code states | **OPEN** (documented) |
| 15 | [Q] Rounded filter coefficients in two programs | **KEPT** |
| 16–20 | [M] Minor items | see below |

---

## Fixed after the thesis

Shared changes: `include/safety.h`, `include/log_utils.h`,
`control_utils::saturate_wrench`, `config/robot_config.h`
(`kMaxForce`, `kMaxTorque`). In every program the added lines are marked
`// SAFETY`.

**None of these fixes changes the control law** (M, D, K, filters, DLS,
saturation limits, speedJ accelerations, loop rate and order of operations).
There are three exceptions:
- item 4, where the wrench clamp is new in nine programs;
- item 6, which changes which axes are opened in rotational trials;
- item 8, which changes the speed fed to the controller in one program.

### 1. [S] Exception inside the loop skipped `speedStop()`: FIXED
`safety::MotionGuard` is created right after the RTDE interfaces in every
program that moves the robot. Its destructor runs on every exit path,
including exceptions. It calls `speedStop()` if the control script is still
running. On the normal path the programs already stop the arm, so the guard
does nothing.

### 2. [S] No check for protective stop or lost connection: FIXED
Each cycle starts with `safety::robot_ready(rtde_c, rtde_r)`. It checks both
RTDE connections, that the control script is running, and that the safety mode
is NORMAL or REDUCED. If any check fails, the loop stops (`keep_running = false`)
and the program goes through its normal stop path.
- **OPEN:** the ur_rtde watchdog (`setWatchdog`/`kickWatchdog`) is **not**
  enabled. It would stop the robot if the PC stalls. Most programs wait for
  ENTER between trials, and the watchdog would trigger during those waits.
  Enabling it needs a restructure: arm it only around the loop, or kick it
  while waiting.

### 3. [S] `NaN` became the maximum joint velocity: FIXED
Before every `speedJ`, `safety::all_finite(qd_target)` stops the loop if the
command contains `NaN` or `Inf`. In `robot_modes::run_admittance_cycle` it
throws instead, because that function cannot leave the loop; the guard then
stops the arm. The min/max saturation itself is unchanged; the test still
documents both forms.

### 4. [S] Safety limits differ between programs: PARTLY FIXED
- **Fixed:** every admittance program now clamps the wrench fed to the
  controller to ±45 N / ±4 N·m (`kMaxForce`, `kMaxTorque`). These are the
  values already used by `main_adm_var` and `robot_modes`. The thesis
  interactions stayed well below them, so the thesis results are not affected.
- **Kept on purpose:** the Cartesian and joint saturations and the `speedJ`
  accelerations (40, 5 or 4 rad/s²) still differ per program. They are part
  of the dynamics measured in each thesis section, and changing them would
  change the results.

  | Program | Cartesian clamp (flange) | Joint clamp | speedJ accel. |
  |---|---|---|---|
  | `robot_modes` (demo), `Limit_testing_*`, `Test_singularity` | 0.25 m/s, 1 rad/s | 3 rad/s | 40 rad/s² |
  | `Limits_testing_Force` | 0.25 m/s, 1 rad/s | 3 rad/s | 5 rad/s² |
  | `main_adm_var` | 0.25 m/s, 1 rad/s | 1.5 rad/s | 4 rad/s² |
  | `adm_speedj*`, `Circular_Path` | 0.5 m/s, 1 rad/s | 1.5 rad/s | 5 rad/s² |

- **Suggestion for new work:** start from the `main_adm_var` set
  (1.5 rad/s, 4 rad/s²). Also configure the safety limits on the teach
  pendant; those are the real safety layer.

### 5. [S] `moveJ` without confirmation: FIXED
`safety::confirm_workspace_clear()` asks for ENTER before the first motion of
every program that moves to a start configuration. `Static_Offset_Filter_Test`
already asked. In the automatic batch (`Limit_testing_K_ZeroForce`) the
confirmation is asked once, at the start.

### 6. [B] Out-of-range index for a rotational test about Rz: FIXED
In `Limit_testing_K_HandForce.cpp`, a rotational trial now opens only the
tested axis, as the translational trials and `Limit_testing_Wn_HandForce` do.
The old "XY" variant also wrote index `axis-2`, which was out of range for Rz
(undefined behaviour), and it opened a second axis for Rx/Ry. If both axes
must be free in a future test, add an explicit second-axis field to
`TestParams`.

### 7. [B] `Actual_V_Filt_*` held the raw speed: FIXED
`Limit_testing_K_ZeroForce` now logs the 12 Hz filtered speed in those
columns. The thesis files in `Limit_testing_Coupled/` still have the raw speed
there. `section_5_3_1` does not read the column.

### 8. [B] Speed filtered twice in `Limit_testing_K_ZeroForce`: FIXED
This program now passes the raw measured speed to `step()`, which filters it
at 12 Hz, like every other program. **New 5.3.1 runs will therefore differ**
from the thesis data, which were recorded with the double filter (about twice
the phase lag in the damping term). This is noted in the header of the program.

### 9. [B] Log vectors reallocated inside the 500 Hz loop: FIXED
The reserves now match the trial length:
- `Limits_testing_Force`: `TRIAL_DURATION/dt`;
- `Test_singularity`: 20 s;
- trajectories: 5 min;
- demo: 10 min.

Each `push_back` only runs while there is reserved capacity. If a run is
longer than that, logging stops but control continues, so there is never a
reallocation spike.

### 10. [B] CSV files overwritten: FIXED
`log_utils::unique_csv_path` keeps the original file name for the first run,
which is the name the MATLAB scripts expect. Later runs are written as
`_dup1`, `_dup2`, … This is used everywhere except
`Stationary_dynamic_Filters`, which keeps its own `_old_<timestamp>` backup,
and `Static_Offset_Filter_Test`, which already numbered its files.

---

## Clarified / kept

### 11. [Q] Tool offset vs. pendant TCP: CLARIFIED
In this setup the wrench from `getActualTCPForce()` is **measured at the
flange**, even though the function name says "TCP". The UR3e F/T sensor is
built into the flange. That is why every program moves it to the gripper tip
with `kToolOffset` (0.1885 m along tool z) and maps the tip twist back to the
flange for the Jacobian. This is documented in `config/robot_config.h` and in
the README. If the tool or the TCP configured on the pendant changes, check
this assumption again.

### 12. [Q] First-order 12 Hz filter on the ~12 Hz mounting resonance: KEPT
The filter is kept as in the thesis. The thesis notes that a stiffer mounting
would remove the 12 Hz peak, and that the filter could be raised to a higher
order. Both are listed as future work in the README. For reference: a
first-order filter at fc = 12 Hz attenuates 12 Hz by 3 dB with 45° of lag.

### 15. [Q] Rounded coefficients 0.2222 / 0.7778: KEPT
These are in `Limit_testing_Wn_HandForce` and `FT_sensor_reader`. The exact
value is α ≈ 0.22232. The difference is negligible, and the coefficients were
kept to reproduce the thesis runs.

---

## Still open

### 13. [Q] Variable damping gives D = 0 on axes with K = 0 (FUTURE WORK)
`src/common/admittance_controller.cpp`, `update_variable_damping`:
D_crit = 2·√(K·M) is 0 when K = 0, so the axis has no damping at all. No
thesis trial used K = 0. If free-space (pure mass-damper) axes are planned,
define D_crit from a reference stiffness or set a minimum D.

### 14. [Q] Thesis data recorded with older code states
The programs reproduce the **last** configuration run, not necessarily the one
behind each data folder:
- `Limit_testing_K_HandForce`: K-sweep data from July 2026 used other
  `test_suite` values. Rotational trials then used the two-axis variant
  (item 6).
- `Limit_testing_Wn_HandForce`: it wrote to `Limit_testing_Wn_Recovery/`; the
  files were renamed by hand into `Wn_Testes/`.
- `main_adm_var`: it wrote to `VarAdm_test_videos/`.
- `Limit_testing_K_ZeroForce`: see item 8.

Suggestion: write the full parameter set to a small `.json`/`.txt` file next
to each CSV. Putting it inside the CSV would break the MATLAB `readtable`
calls.

## Minor

16. [M] `Test_singularity` now calls `stopScript()` at the end, like the other
    programs. **FIXED.**
17. [M] The DH parameters in `ur_kinematics.cpp` are the UR3e nominal values,
    which is enough for velocity control. Use the calibrated ones for accurate
    positioning.
18. [M] The Jacobian base frame (DH) is assumed to coincide with the RTDE base
    frame. In ROS, `base_link` is rotated 180° about z.
19. [M] `Limits_testing_Force` still has `TEST_NAME = "Teste_teste"` and a
    200 s duration from the last debug run. Set them before a real trial;
    files are no longer overwritten.
20. [M] **Compilation not verified** on the machine used for the cleanup (no
    Eigen or ur_rtde available). Build on the lab PC, run
    `test_refactor_equivalence` (must print `PASS`) and do a first run on URSim.
