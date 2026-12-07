# Kia EV6 / ROADVIEW longitudinal validation — research status

**Date:** October 15, 2026  
**Project:** UGA Mobility Systems Controls Laboratory  
**Vehicle:** 2023 Kia EV6 Wind AWD (test-trim verification pending)  
**Simulation:** ROADVIEW Python `vehicle-dynamics` model; open-loop application of recorded front/rear torque channels  
**Status:** Internal consistency checked; physical calibration limited by unverified dynamometer and torque metadata

## Executive finding

ROADVIEW's force balance is internally consistent, and tire forces derived from the logged wheel torques and wheel-speed derivatives closely track ROADVIEW's own tire forces **under shared, unverified assumptions**. Sustained highway operation remains overpredicted. Increasing the exploratory drag coefficient from 0.28 to 0.36 reduces the mean highway acceleration residual by approximately 60%, but **does not establish the physical EV6 drag coefficient, dynamometer road load, or the source of the remaining discrepancy**. A targeted search of MAT metadata and the supplied Simulink/Bolt project has not revealed authoritative torque measurement-point or road-load configuration information.

## Data and comparison setup

- Original source recordings: `standards_test_08142026_001.mat` through `_004.mat`; each includes 34 logged channels. The recording metadata reference dSPACE ControlDesk 24.1, a SCALEXIO platform, and `Standards.sdf` / `Standards.rta`; wheel torque channels are labeled `ActTqLF_Nm`, `ActTqLR_Nm`, `ActTqRF_Nm`, and `ActTqRR_Nm`, with empty channel description and units metadata. Channel names do **not** establish sensor position or calibration.
- Main high-speed comparison: Runs **001 and 002**, simulated from time zero through 330 s to retain state history, analyzed over **215–300 s**, using 100 Hz saved force data and one-second aggregates for selected diagnostics.
- Model assumptions: chassis mass **2042.08 kg**, tire radii approximately **0.3596 m**, front/rear wheel inertia **3.0/3.5 kg m² per wheel**, effective external rolling-resistance coefficient **0.006** (about **120.2 N** at assumed mass), frontal area **2.25 m²** carried over from a BMW-oriented reference, air density **1.2 kg/m³**, Cd test settings **0.28** and **0.36**. These are not a verified test-vehicle parameter set.
- Torque signals are split evenly left/right by axle and applied directly in wheel rotational dynamics, bypassing the donor-vehicle powertrain. The current wheel rotational-inertia denominator contains zero gearbox and driveshaft inertias; consequently donor gearbox ratios do not add reflected inertia in this configuration.

## 1. ROADVIEW internal longitudinal force balance

Mean quantities in the 215–300 s interval:

| Run | Cd | Longitudinal wheel force (N) | Aerodynamic force (N) | Net force (N) | Model-minus-recorded acceleration (m/s²) |
|---|---:|---:|---:|---:|---:|
| 001 | 0.28 | 311.08 | 261.43 | 49.65 | +0.03137 |
| 001 | 0.36 | 312.99 | 302.09 | 10.90 | +0.01239 |
| 002 | 0.28 | 330.71 | 259.49 | 71.22 | +0.03168 |
| 002 | 0.36 | 332.63 | 300.40 | 32.23 | +0.01259 |

Logged `wheel_force - aero_drag - mass × model_acceleration` was approximately zero at reporting precision. This confirms the implementation and logger agree with ROADVIEW's equations; it is **not** a physical validation of those equations' parameter values.

Changing Cd from 0.28 to 0.36 changed mean wheel force only about **+1.9 N**, while mean modeled aerodynamic force increased approximately **+40.7 to +40.9 N**, reducing mean net forward force about **39 N**. The acceleration-residual reduction was approximately **60%** in both runs. Aerodynamic forces in this table use each configuration's *simulated* vehicle speed, so their difference should not be equated with a fixed-speed drag calculation.

## 2. Wheel rotational-dynamics consistency

For each wheel, the conditional calculation uses

`Fx_inferred = (T_logged - J_assumed × angular_acceleration_logged) / radius_assumed - rolling_resistance_assumed`.

The measured wheel RPM was differentiated with Gaussian smoothing; the force estimates share torque and model assumptions with the ROADVIEW simulation and are therefore **not independent force measurements**.

| Run | Cd | Mean force difference (N) | Force RMSE (N) | Force MAE (N) | Correlation |
|---|---:|---:|---:|---:|---:|
| 001 | 0.28 | +3.17 | 8.64 | 6.82 | 0.9998 |
| 001 | 0.36 | +1.26 | 7.86 | 6.16 | 0.9998 |
| 002 | 0.28 | +3.18 | 8.73 | 6.79 | 0.9997 |
| 002 | 0.36 | +1.26 | 7.95 | 6.13 | 0.9997 |

The **mean** inferred force was insensitive to tested smoothing scales of 0.25, 0.5, and 1.0 s. That does not prove instantaneous differentiation is noise-free. The high correlations support consistent internal torque-to-force bookkeeping, **conditional on torque-channel semantics, radii, inertias, and alignment**.

## 3. Effective residual diagnostics; NOT independent dyno load

The offline conditional residual was defined as

`F_residual = F_tire,inferred - F_aero(recorded speed) - assumed mass × recorded acceleration`.

This differs from the mass-scaled simulation acceleration bias, because the latter incorporates aerodynamic force at *simulated* rather than recorded speed. The two measures must not be used interchangeably.

For Cd = 0.36, the conditional residual averages were **50.431 N** (Run 001) and **50.482 N** (Run 002), over the 215–300 s segment. A constant-plus-speed-squared residual description improved between-run one-second prediction RMSE only modestly relative to a constant: **25.230 → 24.707 N** (trained on 001, evaluated on 002) and **26.555 → 25.863 N** (trained on 002, evaluated on 001). Fitted v² slopes **0.122** and **0.101 N/(m/s)²** are *descriptive*, not physically identified drag coefficients; the data span only ~22–25 m/s and speed covaries with operating history.

At matched 22–24 m/s, mean residual by one-second torque regime:

| Run | Positive torque (N; blocks) | Near-zero torque (N; blocks) | Difference (N) |
|---|---|---|---:|
| 001 | 51.40; n=27 | 41.04; n=17 | +10.37 |
| 002 | 50.28; n=19 | 44.29; n=13 | +5.99 |

The residual's presence at near-zero torque is consistent with a baseline discrepancy, but does not isolate its source. Negative-torque coverage is too small (3 and 1 one-second blocks in this speed range) to draw robust regenerative conclusions.

## 4. Provenance and documentation audit

1. **Original MAT metadata:** All four recordings identify `Model Root/CDLogging`; descriptions and separate unit metadata for the four `ActTq*` signals are empty. Hence the measurement point (motor shaft, wheel, model estimate, etc.) remains unverified.
2. **MATLAB/Bolt processing scripts:** `genDrivingCycleDyno_batch.m` references total/front/rear dynamometer traction and loading force columns from `./TestScenario/Bolt_Dyno_data/*.csv`. The source CSV directory was **not found**; no evidence ties these Bolt references to the physical EV6 experiment.
3. **EV6 data directory:** Contains MAT recordings, user-created LUT scripts/models, results and simulation caches—not an identified original EV6 dyno test sheet or logged loading-force file.
4. **Local parameter reference:** `ev6_parameter_reference.yaml` leaves actual test mass, wheel inertia, torque measurement location and dynamometer road-load coefficients as `null`. Its resistance coefficient `0.006` is explicitly marked **fitted diagnostic assumption**, developed on Run 003 and checked on Run 004.
5. **Simulink dictionary:** `DdDriveCycleSrc.sldd` has precisely four top-level Design Data entries: `TestScnrioDriveCycleStructs`, `TestScnrioCycleNum`, `Ref_speed`, and `Ref_time`. None is a top-level physical road-load or torque-calibration definition. The first contains drive-cycle structures; without separate source evidence, it should not be treated as a dynamometer calibration record.
6. **Original dSPACE `Standards` model and configuration:** Not located in the directories inspected.

**Provenance gate: not passed.** Current results support a documented model-consistency and sensitivity study, **not** identified physical EV6/dynamometer resistance coefficients.

## 5. Recommended next actions and decision gates

**A. Request primary-source information (highest priority).** Ask the test owner/lab for:

- dSPACE `Standards` model or signal mapping for `ActTqLF_Nm`, `ActTqLR_Nm`, `ActTqRF_Nm`, `ActTqRR_Nm`, including location, units, estimated-vs-measured status, sign convention and any conversion/final drive;
- August 14, 2026 dynamometer test sheet/controller configuration: load coefficients, simulated inertia, roll radius, road-load mode, grade and coastdown settings;
- actual vehicle test mass, tire configuration and pressure, and if available tire effective radius / measured rotational inertia;
- confirmation of vehicle model year/trim and source of aerodynamic geometry.

**B. Freeze and label two model variants.** Keep Cd=0.28 as inherited baseline and Cd=0.36 as exploratory increased-drag configuration. Do not rename the latter 'physical EV6 Cd'. Preserve the existing `c_rr=0.006` as a fitted diagnostic input, not a verified coefficient.

**C. Continue only with assumption-labeled tests while documentation is pending.** A future offline uncertainty budget can vary mass, wheel inertia, torque scale/measurement location, rolling resistance, and CdA over *justified plausible bounds*; it should report non-identifiability rather than choose a single 'best' physical parameter set from the same cycles.

**D. Revalidate only after a documented change.** Apply one source-supported physical change at a time, repeat short tests then whole-cycle checks, and evaluate all four records; note that Run 004 was used in development of other Simulink calibrations and is not an untouched validation set for every claim.

## Advisor-ready summary

> Completed an EV6-to-ROADVIEW longitudinal validation and an internal wheel-force audit on two sustained highway dynamometer recordings. The simulator's internal force balance closes to numerical precision, and conditional force estimates from logged wheel torques and RPM match simulated tire forces with approximately 8 N RMSE and correlation above 0.9997. Raising exploratory Cd from 0.28 to 0.36 reduces mean highway acceleration overprediction by about 60%, primarily through added modeled aerodynamic resistance. The remaining ~50 N **model-dependent** conditional force residual cannot be identified as measured dyno road load. Source inspection found no documented EV6 dynamometer loading coefficients, actual test mass, or authoritative torque-signal measurement location. The next gate is obtaining the original dSPACE signal mapping and dyno test configuration before changing physics parameters.
