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
- `requirements.txt` and `requirements-lock.txt`: pinned direct dependencies (including upstream ROADVIEW source) and a record of the original Python package environment.

## Prerequisites and running locally

1. Use **Python 3.11** and install the [pinned project dependencies](requirements.txt), which include ROADVIEW from its specified upstream Git commit. ROADVIEW source is **not** bundled in this repository.
2. Run the scripts directly from this `roadview/` directory in a virtual environment installed from `requirements.txt`. You may alternatively use a compatible separately installed ROADVIEW checkout. Scripts generally locate input CSVs relative to their own directory.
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

## Reproducibility verification — December 7, 2026

The EV6 wheel-audit simulation was verified using the original working Python environment and a **fresh Python 3.11.9 virtual environment** installed from the [pinned requirements](requirements.txt). The upstream ROADVIEW package is `vehicle_dynamics==1.0.6`, with its source pinned to commit `050e92ac440c529cf4c600cc18b4705881770c65`. The [environment snapshot](requirements-lock.txt) records packages installed in the original environment.

The tests used the locally held, authorized `results/ev6_data/ev6_run_003_100Hz.csv` dataset, `ev6_inertia_test_1p5.yaml`, the runner's default effective rolling-resistance parameter (`--c-rr 0.006`), and the default **1,000 Hz** simulation frequency. Measurement data and full time-series output files remain excluded from Git.

### Ten-second environment-to-environment comparison

Both environments completed the **10-second Run003** experiment with **10,001 samples**. The complete simulated vehicle-speed and four-wheel RPM arrays were compared element by element.

| Metric | Original environment | Fresh environment |
| --- | ---: | ---: |
| Speed RMSE | 0.0355 m/s | 0.0355 m/s |
| Speed MAE | 0.0305 m/s | 0.0305 m/s |
| Braking-phase speed RMSE | 0.0445 m/s | 0.0445 m/s |
| Maximum simulated vehicle-speed array difference | — | **0.0 m/s** |
| Maximum simulated four-wheel RPM array difference | — | **0.0 RPM** |

**The simulated arrays matched exactly**, rather than merely agreeing in rounded summary metrics. The acceleration-phase speed RMSE was `NaN` during this short interval because no samples met the acceleration-phase criterion.

### Full 330-second fresh-environment simulation

The fresh environment also completed the **330-second Run003** experiment, producing simulated and measured four-wheel RPM arrays with shape `(330001, 4)`.

| Metric | Fresh-environment result |
| --- | ---: |
| Speed RMSE | **0.1809 m/s** |
| Speed MAE | 0.1299 m/s |
| Moving-only speed RMSE | 0.1952 m/s |
| Braking-phase speed RMSE | 0.2131 m/s |
| Acceleration-phase speed RMSE | 0.1796 m/s |

*Terminology:* The script prints `Acceleration RMSE`, but this is **vehicle-speed error during accelerating periods** (m/s), not RMSE of physical acceleration in m/s².

The full-duration speed RMSE **matches the previously reported Run003 baseline of 0.1809 m/s to four decimal places**. An element-by-element comparison with an earlier 330-second output has **not** been performed.

### Reproduction commands (Windows PowerShell)

From this `roadview/` directory, with the authorized Run003 CSV placed locally as specified above:

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -c "from vehicle_dynamics.VehicleDynamics import VehicleDynamics; print('ROADVIEW import successful')"
.\.venv\Scripts\python.exe .\ev6_simulation_wheel_audit.py --run 003 --duration 10 --tag fresh_environment_run003_10s
.\.venv\Scripts\python.exe .\ev6_simulation_wheel_audit.py --run 003 --duration 330 --tag fresh_environment_run003_330s
```

**Verification boundary:** These tests establish exact reproduction of the **10-second simulated arrays** in two Python environments and consistency of the **330-second Run003 baseline speed RMSE** in a fresh environment. A separate clean-clone test, full-duration array comparison, and independent experimental validation remain outstanding. This remains an exploratory model, not a fully identified EV6 digital twin.

## Reproducibility and permission boundaries

- Raw dynamometer MAT files and derived row-level measurement CSVs are excluded intentionally; obtain permission from the lab before distributing them.
- No credentials, absolute Windows paths, virtual environment, or large per-timestep NPZ outputs are intended to be tracked.
- Scripts are exploratory research artifacts, not a clean-clone-tested software release.
- Keep the upstream ROADVIEW repository attribution and its original license separate from this EV6-specific work. Do not relicense third-party source by copying it here.
