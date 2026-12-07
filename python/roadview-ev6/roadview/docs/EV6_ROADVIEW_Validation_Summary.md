# Kia EV6 Dynamometer-to-ROADVIEW Vehicle Dynamics Validation

**Project:** Mobility Systems Controls Lab — Kia EV6 longitudinal dynamics  
**Report status:** Preliminary, reproducible 180-second comparison  
**Prepared:** October 12, 2026  
**Data:** EV6 dynamometer recordings 003 and 004

## 1. Objective

Evaluate whether the open-source ROADVIEW `vehicle-dynamics` Python model reproduces Kia EV6 longitudinal vehicle-speed and wheel-speed behavior when driven by torque histories extracted from dynamometer test recordings. Distinguish **numerical agreement** from **physical parameter identification**.

## 2. Input data and simulation method

- Dynamometer source recordings: `standards_test_08142026_003.mat` and `standards_test_08142026_004.mat`, converted to 100 Hz CSV files `results/ev6_data/ev6_run_003_100Hz.csv` and `results/ev6_data/ev6_run_004_100Hz.csv`.
- Comparison window: first **180 s** of each recording; simulation integration frequency **1000 Hz**.
- The Python audit bypasses the model's original BMW powertrain and applies measured front/rear axle torque sums, split equally between the left and right wheels on each axle.
- Current baseline configuration: `ev6_inertia_test_1p5.yaml`; simulation entry point: `ev6_simulation_wheel_audit.py`.
- Reported error: simulated chassis longitudinal speed minus the `VEH_vEgo` reference signal; speed RMSE is calculated over the 180-second simulation window.
- The run-004 recording is a **cross-run consistency comparison**, not an untouched holdout, because both recordings informed earlier exploratory diagnostics.

### Baseline parameters

| Parameter | Baseline | Interpretation / status |
|---|---:|---|
| Mass | 2042.08 kg | Assumed minimum AWD curb mass, **not verified test mass** |
| Aerodynamic coefficient, \(C_d\) | 0.28 | Vehicle assumption |
| Frontal area, \(A\) | 2.25 m² | Inherited BMW reference value in YAML, **not verified for EV6** |
| Air density | 1.20 kg/m³ | Assumption |
| Drag area, \(C_d A\) | 0.630 m² | Product used in conventional aerodynamic drag |
| External effective rolling-resistance coefficient | 0.006 | Empirically chosen; **not measured dynamometer road load** |
| Effective front wheel inertia | 3.0 kg·m² per wheel | Assumed effective value |
| Effective rear wheel inertia | 3.5 kg·m² per wheel | Assumed effective value |
| Wheel dynamic radius | ~0.3595–0.3596 m | Model values |

ROADVIEW uses `aerodynamics_front = Cd * front_area * air_density` and the chassis equation

\[
 a_x = \frac{\sum F_{x,\mathrm{wheel}} - \tfrac12\rho C_d A v_x^2}{m}.
\]

The aerodynamic formula is conventional for forward motion. The external rolling-resistance term is applied separately by the audit code. The current dynamometer test road-load settings are unknown.

## 3. Baseline simulation results

| Metric (180 s) | Run 003 | Run 004 |
|---|---:|---:|
| Speed RMSE | **0.08910 m/s** | **0.08625 m/s** |
| Speed mean error (approximately) | +0.06086 m/s | +0.06022 m/s |
| Four-wheel RPM RMSE | ~2.353 RPM | ~2.271 RPM |
| Final speed error | +0.29331 m/s | +0.27532 m/s |

The baseline reproduces the measured speed trajectory to approximately 0.09 m/s RMSE over the tested window, but ends with a positive bias. This is **not** a claim of full-drive-cycle or independent validation.

### Error concentration

| Time window | Run 003 speed RMSE | Run 004 speed RMSE |
|---|---:|---:|
| 0–30 s | 0.03293 m/s | 0.03351 m/s |
| 30–60 s | 0.05384 m/s | 0.05475 m/s |
| 60–90 s | 0.07099 m/s | 0.06263 m/s |
| 90–120 s | 0.07334 m/s | 0.07469 m/s |
| 120–150 s | 0.06786 m/s | 0.06625 m/s |
| **150–180 s** | **0.16920 m/s** | **0.16314 m/s** |

The final 30 s contribute roughly 60% of the total squared speed error in both runs. Large short-duration residuals also occur near restarts. Positive drift after 155 s occurs during both positive and negative torque.

## 4. Controlled aerodynamic sensitivity experiment

Only `aerodynamics.air_drag_coefficient` was varied in temporary YAML copies. Mass, effective rolling resistance, wheel inertia, torque histories, and simulation code were unchanged. The source YAML and ROADVIEW files were not modified.

| \(C_d\) | \(C_d A\) (m²) | Run 003 RMSE (m/s) | Run 004 RMSE (m/s) |
|---:|---:|---:|---:|
| 0.24 | 0.540 | 0.10423 | 0.10020 |
| **0.28 (baseline)** | **0.630** | **0.08910** | **0.08625** |
| 0.32 | 0.720 | 0.07495 | 0.07334 |
| **0.36 (exploratory)** | **0.810** | **0.06230** | **0.06201** |

The exploratory `Cd = 0.36` setting reduces full-window RMSE by approximately **30.1%** (run 003) and **28.1%** (run 004) relative to the baseline.

| Metric | Run 003: baseline → exploratory | Run 004: baseline → exploratory |
|---|---|---|
| Late 155–180 s speed RMSE | 0.18129 → 0.10659 m/s | 0.17389 → 0.10498 m/s |
| Late 155–180 s error change | +0.22797 → +0.11538 m/s | +0.20468 → +0.09654 m/s |
| Final speed error | +0.29331 → +0.17261 m/s | +0.27532 → +0.16011 m/s |

**Interpretation:** Additional effective speed-squared resistance improves the fit. This **does not establish that the EV6 physical drag coefficient is 0.36**. Only the product \(C_d A\) enters the ROADVIEW aerodynamic expression; other missing resistances or model mismatches could also be compensated by changing this product. A sweep ending at 0.36 does not establish the global optimum.

## 5. Force residual analysis

Acceleration residual is defined as `simulated acceleration − recorded acceleration`, after equal temporal smoothing of simulated and measured speed. At speeds above 8 m/s, positive acceleration residuals were observed in several torque categories. During the final 155–180 s, the mean residual was approximately +0.008 m/s² in both traction and negative-torque segments of both runs. An illustrative equivalent force is \(m\Delta a\), approximately 16–18 N for the assumed 2042.08 kg mass.

This **is not a directly measured missing force**: it can reflect resistance, torque interpretation, timing, wheel/tire dynamics, or measurement differences.

## 6. Identification limits and cautions

1. **True dyno test mass unknown.** The assumed curb mass may differ from the mass present during the recording.
2. **Test road load unknown.** Road-load coefficients, dynamometer mode, and applied losses have not been independently verified.
3. **Torque measurement location unknown.** The recorded wheel-named torque signals have plausible electrical/mechanical power consistency, but exact physical measurement/estimation points are undocumented.
4. **Inherited parameters.** ROADVIEW's 2.25 m² frontal area is labeled BMW technical data; tire, suspension, and other values may also require EV6 verification.
5. **Signal independence and timing.** `ActVehSp_kph` matches an average wheel-speed RPM signal numerically despite its name; `VEH_vEgo` is used as the chassis speed reference. The channel definitions and possible estimation delays require verification.
6. **Cross-run generalization.** Runs 003 and 004 show repeatability but are similar and were used during exploration; independent drive cycles and longer windows are still needed.
7. **Parameter identifiability.** Improving fit by changing a single parameter does not prove that the corresponding physical property has been measured accurately.

## 7. Requested information from lab advisor / dyno team

- Actual test vehicle configuration and **test mass**, including instrumentation and occupants.
- Dynamometer type, mode, and **road-load settings** (for example \(F=A+Bv+Cv^2\), if used), including speed units and whether aerodynamic drag was modeled separately.
- Definitions, units, sign convention, and physical location (measured vs estimated) of `ActTqFL`, `ActTqFR`, `ActTqRL`, `ActTqRR` channels.
- Source/algorithm for `VEH_vEgo`, wheel RPM channels, and any filtering, sampling offsets, or speed estimate delays.
- EV6-specific aerodynamic area or drag-area measurement and tire/wheel properties, if available.
- Availability of an independent drive cycle or an as-yet-unexamined recording for holdout evaluation.

## 8. Recommended next milestone

**Freeze** `ev6_inertia_test_1p5.yaml` (`Cd = 0.28`) as the original baseline. Keep `Cd = 0.36` clearly labeled as an **exploratory effective-resistance sensitivity case**, not an EV6 property correction. Obtain dynamometer metadata before changing the physical model. Then reproduce the comparison on an independent cycle, extend the evaluated time interval, and review high-speed and restart-specific residuals.

## 9. Reproducibility and artifacts

### Main source files

- `ev6_simulation_wheel_audit.py`
- `ev6_inertia_test_1p5.yaml`
- `ev6_aero_sensitivity_check.py`
- `ev6_force_residual_audit.py`
- `ev6_residual_speed_time_check.py`

### Recorded result tables

- `results/ev6_validation/aero_sensitivity/ev6_cd_sensitivity.csv`
- `results/ev6_validation/run003_error_timeline.csv`
- `results/ev6_validation/run004_error_timeline.csv`
- `results/ev6_validation/force_residual/run003_torque_mode_residuals.csv`
- `results/ev6_validation/force_residual/run004_torque_mode_residuals.csv`
- `results/ev6_validation/force_residual/run003_matched_speed_time_residual.csv`
- `results/ev6_validation/force_residual/run004_matched_speed_time_residual.csv`

### Suggested figures

Copy the existing figures into `docs/figures/` and then uncomment these Markdown references if publishing in GitHub:

<!-- ![Run 003 force and speed residual diagnostics](figures/run003_force_residual_diagnostic.png) -->
<!-- ![Run 004 force and speed residual diagnostics](figures/run004_force_residual_diagnostic.png) -->
<!-- ![Run 003 error timeline](figures/run003_error_timeline.png) -->
<!-- ![Run 004 error timeline](figures/run004_error_timeline.png) -->

### Original vehicle specification reference

Kia, *2023 EV6 specifications* (use to document the nominal vehicle variant and curb mass, **not** as evidence for the actual test mass):  
https://www.kiamedia.com/us/en/models/ev6/2023/specifications

---

**Bottom line:** ROADVIEW exhibits close and repeatable EV6 speed agreement over the tested 180-second segments; the residual is sensitive to effective speed-squared resistance. The physical origin of that resistance is not yet identified because the frontal area and dynamometer road load have not been independently established.
