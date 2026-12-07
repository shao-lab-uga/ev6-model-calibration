# Kia EV6 Vehicle Model Calibration and Validation

**Sam Lim · University of Georgia · Mobility Systems Controls Laboratory**

Research on a **2023 Kia EV6 Wind AWD** using two complementary vehicle-dynamics modeling approaches: a **MATLAB/Simulink model** calibrated against dynamometer measurements and a **Python model built on the ROADVIEW vehicle-dynamics framework**.

The Simulink work focuses on front/rear torque distribution, battery representation, power correction, and validation. The Python work uses measured torque inputs to investigate longitudinal motion, wheel-speed response, road-load sensitivity, and differences between modeling assumptions. These are **separate implementations** with different architectures; agreement is evaluated rather than assumed.

> **Repository status:** Both implementations, calibration and analysis scripts, selected validation summaries, figures, documentation, and technical reports are available here. Original dynamometer recordings, derived row-level measurement files, large simulation outputs, and local Python environments are deliberately excluded. **Neither implementation has yet been demonstrated as a fully self-contained, clean-clone-tested release.**

## Model implementations

| Implementation | Main entry point | Focus |
| --- | --- | --- |
| **MATLAB/Simulink** | [Final EV6 model (`.slx`)](models/final/EV6_LUT_FourWheel_EV6Battery77p4kWh_PowerCorrected.slx) | Torque-distribution LUTs, vehicle dynamics, battery and power calibration |
| **Python / ROADVIEW** | [EV6 Python project](python/roadview-ev6/roadview/) · [Python README](python/roadview-ev6/roadview/README.md) | Measured-torque-driven longitudinal simulation, wheel dynamics, force balance, and sensitivity analysis |

### MATLAB/Simulink model

Starting from a supplied Mach-E-based vehicle model, the workflow established valid inputs and a baseline, introduced EV6 front/rear torque allocation, calibrated mechanical response, corrected the equivalent battery representation, investigated residual electrical-power bias, and documented the final development-validation results.

**Final Simulink results**

| Comparison | Metric | Before | After |
| --- | --- | ---: | ---: |
| True pre-LUT → calibrated torque model | Four-wheel torque MAE | 152.23 N·m | 91.373 N·m |
| True pre-LUT → calibrated torque model | Four-wheel torque RMSE | 252.63 N·m | 143.79 N·m |
| True pre-LUT → calibrated torque model | Vehicle-speed RMSE | 1.2511 m/s | 0.33211 m/s |
| Uncorrected 77.4-kWh → power-corrected model | Battery-current MAE | 1.2219 A | 0.97128 A |
| Uncorrected 77.4-kWh → power-corrected model | Battery-power MAE | 0.88796 kW | 0.70579 kW |
| Uncorrected 77.4-kWh → power-corrected model | Absolute net-energy error | 22.965% | 1.8076% |

For Run004, final battery-current correlation was **0.9784**. Relative to the uncorrected 77.4-kWh model, the power correction changed vehicle speed by only **4.975 × 10⁻⁵ m/s RMSE** and wheel torque by **0.1665 N·m RMSE**.

**Validation boundary:** Runs001–003 supported calibration. Run004 also influenced selection of the final power-map scale, so the reported figures are **development-validation results**, not results from an untouched independent test set.

### Python ROADVIEW model

The [Python project](python/roadview-ev6/roadview/) contains EV6-specific simulation runners, torque and wheel-force investigations, aerodynamic and road-load sensitivity studies, data-processing utilities, numerical summaries, and a [technical report](python/roadview-ev6/roadview/report/main.tex).

The simulations inject recorded front/rear axle torque into the ROADVIEW wheel/body dynamics rather than using the framework's original combustion-engine powertrain. The working [YAML configuration](python/roadview-ev6/roadview/ev6_inertia_test_1p5.yaml) retains some **BMW-derived donor parameters** and is not a fully identified EV6 parameter set.

**Illustrative Python speed-validation results (330-second intervals)**

| Dyno run | Driving regime | Baseline `Cd = 0.28` RMSE | Diagnostic `Cd = 0.36` RMSE |
| --- | --- | ---: | ---: |
| Run001 | Highway | 1.7422 m/s | 0.7456 m/s |
| Run002 | Highway | 1.7261 m/s | 0.7407 m/s |
| Run003 | Lower-speed | 0.1809 m/s | 0.0920 m/s |
| Run004 | Lower-speed | 0.2137 m/s | 0.1182 m/s |

The `Cd = 0.36` scenario is a **diagnostic sensitivity case**, **not** an independently identified physical drag coefficient. Original dynamometer road-load settings, test mass, programmed inertia, and the exact physical meaning of the measured torque channels still require verification. See the [Python README](python/roadview-ev6/roadview/README.md) and [validation notes](python/roadview-ev6/roadview/docs/EV6_ROADVIEW_Validation_Summary.md) for methods, assumptions, and limitations.

## Navigate the repository

**Simulink development and validation**

- [Final Simulink model](models/final/EV6_LUT_FourWheel_EV6Battery77p4kWh_PowerCorrected.slx)
- [Initialization script](scripts/initialization/init_EV6_model.m)
- [Chronological development history](docs/01-development-history.md): what changed, why, and what was learned
- [Model architecture and parameters](docs/02-model-architecture.md): signal paths, units, and calibration decisions
- [Validation results](docs/03-validation-results.md): baselines, metrics, and limitations
- [Reproduction guide](docs/04-reproduction.md): environment, loading sequence, and portability checks
- [File-placement guide](docs/05-file-placement.md): project file mapping
- [Simulink next steps](docs/06-next-steps.md): independent validation and deployment preparation
- [Simulink LaTeX report](report/EV6_Model_Calibration_and_Validation_Report.tex)

**Python development and validation**

- [Python project and setup instructions](python/roadview-ev6/roadview/README.md)
- [Measured-torque simulation](python/roadview-ev6/roadview/ev6_simulation.py)
- [Wheel-speed validation runner](python/roadview-ev6/roadview/ev6_simulation_wheel_audit.py)
- [Dyno data-loading utility](python/roadview-ev6/roadview/load_ev6_data.py)
- [Python validation summary](python/roadview-ev6/roadview/docs/EV6_ROADVIEW_Validation_Summary.md)
- [Python technical report](python/roadview-ev6/roadview/report/main.tex)
- [Curated numerical summaries](python/roadview-ev6/roadview/results/summaries/)

## Development at a glance

| Stage | Work completed | Purpose |
| --- | --- | --- |
| 1 | Inspected EV6 dyno data and the supplied Simulink model | Establish signals, units, and starting assumptions |
| 2 | Developed speed/acceleration and then signed-torque LUTs | Represent changing front/rear torque allocation |
| 3 | Integrated traction/regen paths and debugged driver routing | Make the controller operate on valid commands |
| 4 | Verified active speed demand and true pre-LUT baseline | Make comparisons meaningful |
| 5 | Compared LUT-only and torque-gain candidates | Separate allocation improvements from torque scaling |
| 6 | Diagnosed battery voltage architecture | Explain the voltage mismatch |
| 7 | Tested 84-kWh, then finalized 77.4-kWh equivalent pack | Match the confirmed vehicle specification |
| 8 | Audited power integration and stationary demand | Investigate residual energy disagreement |
| 9 | Added a speed/mode residual power correction | Reduce sustained electrical bias |
| 10 | Checked energy components and dynamics preservation | Verify electrical improvements without materially changing motion |
| 11 | Organized the Simulink package and documented results | Preserve the development workflow |
| 12 | Explored ROADVIEW-based EV6 longitudinal dynamics in Python | Compare speed, wheel dynamics, and road-load assumptions |
| 13 | Documented Python force-balance, sensitivity, and validation findings | Identify model discrepancies and remaining unknowns |

## Repository structure

| Path | Contents |
| --- | --- |
| `models/final/` | Final power-corrected Simulink `.slx` model |
| `scripts/initialization/` | MATLAB initialization script |
| `scripts/archive/` | MATLAB development, calibration, and validation scripts |
| `calibration/` | Torque, battery, and related calibration assets |
| `docs/` | Simulink methodology, results, reproduction, and next steps |
| `results/validation/` | Selected Simulink validation summaries |
| `figures/` | Exported Simulink figures |
| `report/` | Editable Simulink LaTeX report |
| `python/roadview-ev6/roadview/` | Python EV6 scripts, configuration, report, and curated results |

Original dyno recordings and full per-timestep outputs are **not present in this public repository**. Some MATLAB scripts may still rely on the original `Bolt_EV` directory structure or other local dependencies, so simply cloning the repository does not guarantee reproducibility.

## Software, reproduction, and scope

**MATLAB/Simulink:** Development used **R2024a Update 9**. Required toolboxes, custom libraries, bus objects, data dictionaries, and RealSim/HIL dependencies must be verified on a clean installation. Desktop model update succeeded in the original working environment; clean-clone execution and HIL deployment remain unverified. Start with the [Simulink reproduction guide](docs/04-reproduction.md).

**Python/ROADVIEW:** The EV6 scripts depend on the upstream [ROADVIEW `vehicle-dynamics` project](https://github.com/roadview-project/vehicle-dynamics), which is **not bundled** here. Follow the [Python README](python/roadview-ev6/roadview/README.md) to install ROADVIEW and the required Python libraries, provide locally authorized measurements, and run the simulation. The precise tested Python environment and ROADVIEW commit should be recorded before claiming a reproducible release.

**Model limitations:** The Simulink battery topology is an **equivalent 192s2p representation**, not a verified production-cell architecture. Its residual power correction is empirical rather than a separation of individual motor, inverter, and accessory losses. The Python model is an exploratory measured-torque longitudinal simulation, not a fully calibrated EV6 digital twin. The two approaches have different control, parameterization, and integration assumptions, and should not be treated as interchangeable without a controlled comparison.

## Attribution, data access, and licensing

The original vehicle model and dynamometer recordings were provided through the laboratory research workflow. Their provenance and distribution permissions must be respected; raw data should not be published without laboratory authorization.

The Python implementation builds on the [ROADVIEW vehicle-dynamics project](https://github.com/roadview-project/vehicle-dynamics), which is released under the **MIT License**. The upstream package is not redistributed in this repository. This repository does not assign a new license to supplied research models, measurements, or other third-party dependencies.
