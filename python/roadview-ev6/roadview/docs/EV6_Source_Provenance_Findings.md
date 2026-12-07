# Kia EV6 / ROADVIEW — Original dSPACE Source Provenance Audit

**Audit date:** 2026-10-15  
**Purpose:** Identify original experimental torque-channel definitions and dynamometer configuration before changing ROADVIEW physics or fitting extra road load.

## 1. Directly confirmed from four original HDF5 MAT recordings

| Recording | Embedded acquisition date/time | Samples | Last logged time (s) | Signal channels |
|---|---|---:|---:|---:|
| `standards_test_08142026_001.mat` | 2026-08-14 11:50:05 AM | 1,433,737 | 1433.793 | 34 |
| `standards_test_08142026_002.mat` | 2026-08-14 2:07:16 PM | 1,428,146 | 1428.202 | 34 |
| `standards_test_08142026_003.mat` | 2026-08-14 2:36:24 PM | 621,577 | 621.601 | 34 |
| `standards_test_08142026_004.mat` | 2026-08-14 2:48:14 PM | 619,377 | 619.401 | 34 |

All four carry the same acquisition provenance under `Description/General/Origin`:

```
Software revision: Standards.sdf, Standards.rta
Variable description: Standards.sdf
    Platform / Device: Platform [SCALEXIO Platform, assigned to 'SCALEXIO']
ControlDesk version: 24.1
```

All four also contain the four original torque channels:

`ActTqLF_Nm`, `ActTqLR_Nm`, `ActTqRF_Nm`, `ActTqRR_Nm`

and the wheel-speed channels:

`ActSpLF_rpm`, `ActSpLR_rpm`, `ActSpRF_rpm`, `ActSpRR_rpm`.

The original logged paths for these channels are `Model Root/CDLogging` and their device is `Platform`. **Each of the four torque channels has an empty `Description` and empty `Unit` metadata field.** The name suffix `_Nm` implies intended units, but not torque-measurement position or calibration.

**Confirmed only:** Signals were logged from a dSPACE real-time application identified as `Standards`, not that they are directly measured wheel-side torques.

## 2. What the MAT files do *not* establish

- Whether `ActTq*` is transducer-measured wheel torque, a calculated wheel/roller torque, a motor-shaft torque, a command, or a derived estimate.
- Whether the values include a gear ratio, sensor calibration, rolling resistance, dynamometer drum inertia, or transmission loss.
- Which road-load coefficients or dyno control mode were active during each test.
- Actual test mass, tire rolling radius under load, tire pressures, or the measured vehicle frontal area.
- Whether wheel-speed signals are independent measurements, processed estimates, or coupled with `VEH_vEgo`.

## 3. Required source artifact or contact — prioritized

1. **Locate the original `Standards` real-time model** and the `CDLogging` subsystem that outputs `ActTqLF_Nm`, `ActTqLR_Nm`, `ActTqRF_Nm`, `ActTqRR_Nm`. Trace each one upstream to its sensor, model calculation, or output command. Request the matching Simulink `.slx`/`.mdl` project when possible; `Standards.sdf` and associated variable description/build files can help identify the logged signals.
2. **Obtain the August 14, 2026 dynamometer test sheet** or controller configuration (coastdown/road-load coefficients, target inertia, operating mode and test mass).
3. **Get signal definitions and sensor calibration information** (wheel/roller vs motor shaft, actual vs commanded torque, sign conventions, gear ratio, per-corner units).
4. **Confirm the vehicle's physical conditions** (mass with driver/equipment, tire radius and pressures, aerodynamic data if measured).

## 4. ROADVIEW baseline to preserve

- Original exploratory aero baseline: `Cd=0.28`, assumed frontal area `2.25 m²` (not EV6-verified).
- Experimental sensitivity case: `Cd=0.36`, with the same assumed area.
- Current assumed mass `2042.08 kg`, external rolling coefficient `0.006`, wheel inertias `[3.0,3.5,3.0,3.5] kg m²`.
- Direct injection of measured `ActTq*` inputs to ROADVIEW wheels is **conditional on correct torque location and sign**.
- Runs 001/002 highway (215–300s), `Cd=0.36` conditional external residual ~`50.43/50.48 N`; **this is not measured dynamometer resistance**.
- The torque-derived and simulated tire forces share model assumptions. Their agreement is a valuable consistency test, not independent physical calibration.

**Gate before changing vehicle physics:** Obtain authoritative torque-channel mapping or dyno metadata, or clearly document that any resulting model is an *effective empirical fit* rather than a physically identified EV6 model.

## 5. Local reproducibility

Run the included source audit at the `vehicle-dynamics` repository root:

```powershell
.\.venv\Scripts\python.exe ev6_source_provenance_audit.py
```

It inspects original MAT metadata from `data/ev6_raw/` (or project root), searches nearby project source files for relevant signal names and dSPACE artifacts, and writes manifest, channel metadata, and search-hits CSVs to:

```
results\ev6_validation\source_provenance\
```

The search does not interpret a filename match as proof of torque location. It never modifies source recordings or ROADVIEW vehicle physics.
