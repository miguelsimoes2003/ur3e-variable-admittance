# Original test plan (summary)

This is an English summary of the planning notes written during the experiments
(July 2026). The original Portuguese text, with the full parameter lists, is in
`docs/test_plan_original_pt.txt`. It was previously stored as
`Testes a Realizar.cpp`, but it is not code.

## Goals

1. **ωn study first:** for a fixed K, vary the natural frequency ωn to find the
   best range. Use it for the remaining tests (→ thesis Section 5.2.1,
   `Limit_testing_Wn_HandForce`).
2. **Stiffness sweeps per axis** (→ Section 5.2.2,
   `Limit_testing_K_HandForce`). Run each in the *NormalInercia* and
   *HighInercia* start configurations:
   - translational axes: K from 50 to 2000 N/m (e.g. 50, 75, 100, 120, 140,
     180, 200, 220, …);
   - rotational axes Rx, Ry, Rz: K from 0.5 to 15 N·m/rad (0.5, 1, 1.5, …,
     10, 15);
   - with ωn = 6 rad/s and ξ = 1 by default. Repeat each sweep with
     ξ = 0.8 and 1.2 (→ Section 5.2.3) and with ωn = 4 and 8 rad/s.
3. **System identification:** load the recorded responses in MATLAB and use
   `tfest` to identify the real mass, damping and stiffness. Compare them with
   the values set in the controller, to choose the parameters that give the
   fastest and most accurate response (→ Section 5.3.2,
   `matlab/section_5_3_2_parameter_validation_tfest.m`).
4. **Trajectory with a disturbance:** run a pick-and-place-like trajectory with
   the best parameters and disturb it by hand to check the response
   (→ Section 5.4, `adm_speedj*`, `Circular_Path`).

Each sweep is written as a `test_suite` list of
`{K, Wn, Xi, axis, "NormalInercia"/"HighInercia"}` entries, with
axis = 0..5 for X, Y, Z, Rx, Ry, Rz. That is the format used in the test
programs.
