# Kia EV6 ROADVIEW longitudinal validation

Research code and documentation for an open-loop, measured-torque-driven longitudinal validation of a **2023 Kia EV6 Wind AWD** using the [ROADVIEW vehicle-dynamics Python implementation](https://github.com/roadview-project/vehicle-dynamics). This folder accompanies the existing UGA MSC Lab Simulink calibration work in the parent `shao-lab-uga/ev6-model-calibration` repository.

> **Research status:** These scripts constitute an exploratory, assumption-labeled validation workflow, **not** a fully calibrated EV6 digital twin. The original dyno road-load coefficients, programmed inertia, test mass, and the physical meaning of the `ActTq*` channels remain unverified. `Cd=0.36` is a diagnostic sensitivity case, not an identified drag coefficient.

## Project contents

- `ev6_simulation.py`, `ev6_simulation_wheel_audit.py`, `ev6_simulation_four_torque.py`: torque-driven simulation runners and alternative torque-input diagnostic.
- `ev6_wheel_force_balance_audit.py`, `ev6_force_residual_audit.py`, and other `ev6_*.py` scripts: wheel-speed, force-balance, and resistance investigations. The additional scripts document exploratory runs; not every one is required for the baseline.
- `ev6_inertia_test_1p5.yaml`: **modified BMW M8-derived working configuration**, not a fully EV6-specific parameter set. ROADVIEW's donor combustion powertrain is bypassed in the torque-injection scripts.
- `report/main.tex` and `report/media/`: advisor-reviewed report source and figures; `report/EV6_ROADVIEW_Reviewed_Report.pdf` is a rendered reference.
- `tools/audit_EV6_simulink_parameters.m`: offline XML-based `.slx` parameter exploration (stored values, not compiled active parameters).
- `docs/`: status and source-provenance investigation notes.
- `results/summaries/`: curated numerical results only; full time-series arrays are excluded.

## Prerequisites and running locally

1. Obtain the ROADVIEW `vehicle-dynamics` package from its upstream repository (not bundled here). Install the dependencies using its upstream setup; a development environment typically also needs `numpy`, `pandas`, `scipy`, `matplotlib`, `plotly`, and `pyyaml`.
2. Copy these `roadview/` files into the root of your local ROADVIEW clone, **or** install that clone as an editable Python package and run from this folder. Scripts generally locate input CSVs relative to their own directory.
3. Prepare your **locally held, authorized** EV6 recordings as `results/ev6_data/ev6_run_001_100Hz.csv` through `ev6_run_004_100Hz.csv`, with columns `time_s`, `speed_mps`, `torque_front_Nm`, `torque_rear_Nm`, `wheel_speed_fl_rpm`, `wheel_speed_rl_rpm`, `wheel_speed_fr_rpm`, `wheel_speed_rr_rpm`, and `accel_mps2_0p5s_smooth`. Data-export and torque-provenance procedures must be verified before publication.
4. Run the baseline wheel-audit experiment from the directory containing the Python scripts:

   ```powershell
   .\.venv\Scripts\python.exe ev6_simulation_wheel_audit.py --run 001 --duration 330 --tag ev6_run001_wheel_validation_330s
   ```

   If your Python environment lives elsewhere, replace `.\.venv\Scripts\python.exe` with your interpreter's path.
5. For force-balance instrumentation:

   ```powershell
   .\.venv\Scripts\python.exe ev6_wheel_force_balance_audit.py --help
   ```

The source MAT recordings, preprocessed measurement time series, all full simulation outputs, virtual environments, and third-party ROADVIEW source files are **not included**. Do not override the data exclusions without laboratory approval.

## Select results (330 s)

| Run | Driving regime | Cd=0.28 speed RMSE (m/s) | Cd=0.36 sensitivity RMSE (m/s) |
| --- | --- | ---: | ---: |
| 001 | Highway | 1.7422 | 0.7456 |
| 002 | Highway | 1.7261 | 0.7407 |
| 003 | Lower-speed | 0.1809 | 0.0920 |
| 004 | Lower-speed | 0.2137 | 0.1182 |

During 215–300 s, the highway runs have mean acceleration residuals near +0.0315 m/s² for Cd=0.28 and +0.0125 m/s² for Cd=0.36. This ~60% reduction demonstrates resistance sensitivity, **not** independent identification of physical vehicle drag.

## Python–Simulink comparison caveats

The offline audit found stored Simulink entries (e.g., mass near 2040 kg, aerodynamic drag area near 0.600 m², wheel inertia around 0.78–0.80 kg·m²), but the active compiled vehicle variant and external tire/dictionary settings still require confirmation. A stored unloaded tire radius is not equivalent to ROADVIEW's effective dynamic radius. `EV6_FinalDriveRatio=10.65` in the Simulink initialization is not directly comparable to ROADVIEW's unused donor powertrain gear ratios.

## Reproducibility and permission boundaries

- Raw dynamometer MAT files and derived row-level measurement CSVs are excluded intentionally; obtain permission from the lab before distributing them.
- No credentials, absolute Windows paths, virtual environment, or large per-timestep NPZ outputs are intended to be tracked.
- Scripts are exploratory research artifacts, not a clean-clone-tested software release.
- Keep the upstream ROADVIEW repository attribution and its original license separate from this EV6-specific work. Do not relicense third-party source by copying it here.
