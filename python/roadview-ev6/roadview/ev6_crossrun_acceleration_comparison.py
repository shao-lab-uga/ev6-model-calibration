r"""Compare longitudinal acceleration residuals at Cd=0.28 versus 0.36.

Reuses existing ROADVIEW simulation; changes only Cd in temporary YAML copies.
Run from the ROADVIEW repository root:
    .\.venv\Scripts\python.exe ev6_crossrun_acceleration_comparison.py
"""
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
import pandas as pd
import yaml
from scipy.ndimage import gaussian_filter1d

from ev6_simulation_wheel_audit import simulate

BASE = Path("ev6_inertia_test_1p5.yaml")
OUTPUT = Path("results/ev6_validation/cross_run")
OUTPUT.mkdir(parents=True, exist_ok=True)

RUNS = ("001", "002")
CD_VALUES = (0.28, 0.36)
FREQUENCY = 1000
DURATION_S = 180
SMOOTH_SIGMA_S = 0.5

with BASE.open("r", encoding="utf-8") as handle:
    base_config = yaml.safe_load(handle)

rows = []
for cd in CD_VALUES:
    config = yaml.safe_load(yaml.safe_dump(base_config))
    config["aerodynamics"]["air_drag_coefficient"] = cd

    with NamedTemporaryFile(
        mode="w", suffix=".yaml", dir=Path.cwd(),
        delete=False, encoding="utf-8"
    ) as handle:
        yaml.safe_dump(config, handle)
        config_file = Path(handle.name)

    try:
        for run in RUNS:
            print(f"\nSimulating run {run}, Cd={cd:.2f} ...", flush=True)
            csv_file = Path(f"results/ev6_data/ev6_run_{run}_100Hz.csv")
            source = pd.read_csv(csv_file)
            output = simulate(
                dataset=csv_file,
                config=config_file,
                duration=DURATION_S,
                frequency=FREQUENCY,
                c_rr=0.006,
                verbose=False,
            )

            measured = np.asarray(output.reference_speed_mps, dtype=float)
            simulated = np.asarray(output.simulated_speed_mps, dtype=float)
            if measured.shape != simulated.shape:
                raise ValueError("Reference and simulated speed lengths do not match")
            t = np.arange(len(measured), dtype=float) / FREQUENCY
            torque = np.interp(
                t, source["time_s"].to_numpy(dtype=float),
                source["torque_total_Nm"].to_numpy(dtype=float),
            )
            error = simulated - measured
            smooth_error = gaussian_filter1d(
                error, sigma=SMOOTH_SIGMA_S * FREQUENCY
            )
            residual_acc = np.gradient(smooth_error, 1.0 / FREQUENCY)

            time_mask = (t >= 30) & (t < 120)
            masks = {
                "all_30_120": time_mask,
                "above_8mps_all_torque": time_mask & (measured >= 8),
                "above_8mps_positive_torque": time_mask & (measured >= 8) & (torque > 100),
                "above_8mps_near_zero_torque": time_mask & (measured >= 8) & (np.abs(torque) <= 100),
                "above_8mps_negative_torque": time_mask & (measured >= 8) & (torque < -100),
            }
            for group, mask in masks.items():
                n = int(mask.sum())
                if n == 0:
                    continue
                e = error[mask]
                rows.append({
                    "run": run,
                    "cd": cd,
                    "group": group,
                    "duration_s": n / FREQUENCY,
                    "mean_speed_mps": float(measured[mask].mean()),
                    "mean_torque_Nm": float(torque[mask].mean()),
                    "mean_accel_residual_mps2": float(residual_acc[mask].mean()),
                    "speed_rmse_mps": float(np.sqrt(np.mean(e**2))),
                    "mean_speed_error_mps": float(e.mean()),
                })
    finally:
        config_file.unlink(missing_ok=True)

results = pd.DataFrame(rows)
filename = OUTPUT / "crossrun_acceleration_cd_comparison.csv"
results.to_csv(filename, index=False)

print("\n=== ACCELERATION RESIDUAL COMPARISON (30-120 s) ===")
cols = ["run", "cd", "group", "duration_s", "mean_speed_mps", "mean_accel_residual_mps2", "speed_rmse_mps"]
print(results[cols].to_string(index=False, float_format=lambda x: f"{x:.5f}"))
print(f"\nSaved: {filename}")
print("Cd=0.36 is a diagnostic configuration, NOT a measured drag coefficient.")
