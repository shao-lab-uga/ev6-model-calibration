r"""ROADVIEW EV6 high-speed validation, keeping full simulated history from t=0.

Run from the ROADVIEW repository root:
  .\.venv\Scripts\python.exe -m py_compile ev6_high_speed_validation.py
  .\.venv\Scripts\python.exe ev6_high_speed_validation.py

No original YAML or ROADVIEW source files are modified.
"""
from pathlib import Path
from tempfile import NamedTemporaryFile

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

from ev6_simulation_wheel_audit import simulate

CONFIG = Path("ev6_inertia_test_1p5.yaml")
OUT = Path("results/ev6_validation/high_speed")
OUT.mkdir(parents=True, exist_ok=True)
RUNS = ("001", "002")
CD_VALUES = (0.28, 0.36)
DURATION_S = 330.0
FREQUENCY_HZ = 1000
C_RR = 0.006

with CONFIG.open("r", encoding="utf-8") as f:
    baseline_yaml = yaml.safe_load(f)

assert abs(baseline_yaml["aerodynamics"]["air_drag_coefficient"] - 0.28) < 1e-8, (
    "Unexpected baseline Cd; inspect YAML before continuing."
)

rows = []


def summarise(run, cd, label, mask, time, speed_measured, error):
    indices = np.flatnonzero(mask)
    if len(indices) == 0:
        print(f"  {label}: no valid samples")
        return
    e = error[indices]
    v = speed_measured[indices]
    row = {
        "run": run,
        "cd": cd,
        "segment": label,
        "start_s": float(time[indices[0]]),
        "end_s": float(time[indices[-1]]),
        "duration_s": float(len(indices) / FREQUENCY_HZ),
        "mean_measured_speed_mps": float(np.mean(v)),
        "max_measured_speed_mps": float(np.max(v)),
        "speed_rmse_mps": float(np.sqrt(np.mean(e**2))),
        "mean_speed_error_mps": float(np.mean(e)),
        "start_error_mps": float(e[0]),
        "end_error_mps": float(e[-1]),
        "error_change_mps": float(e[-1] - e[0]),
        "max_abs_error_mps": float(np.max(np.abs(e))),
    }
    rows.append(row)
    print(
        f"  {label:17s}: RMSE={row['speed_rmse_mps']:.4f} m/s, "
        f"bias={row['mean_speed_error_mps']:+.4f} m/s, "
        f"delta_error={row['error_change_mps']:+.4f} m/s, "
        f"n={len(indices):,}"
    )


for run in RUNS:
    dataset = Path(f"results/ev6_data/ev6_run_{run}_100Hz.csv")
    if not dataset.exists():
        raise FileNotFoundError(dataset)
    print(f"\n========== RUN {run} ==========")
    fig, (ax_speed, ax_error) = plt.subplots(
        2, 1, figsize=(12, 8), sharex=True, constrained_layout=True
    )
    fig_zoom, ax_zoom = plt.subplots(figsize=(11, 4.5), constrained_layout=True)
    plotted_measured = False

    for cd in CD_VALUES:
        config = yaml.safe_load(yaml.safe_dump(baseline_yaml))
        config["aerodynamics"]["air_drag_coefficient"] = cd
        with NamedTemporaryFile(
            mode="w", suffix=".yaml", dir=str(Path.cwd()),
            delete=False, encoding="utf-8"
        ) as f:
            yaml.safe_dump(config, f)
            temp_yaml = Path(f.name)
        try:
            print(f"Simulating Run {run}, Cd={cd:.2f}, 0-{DURATION_S:.0f}s ...")
            result = simulate(
                dataset=dataset,
                config=temp_yaml,
                duration=DURATION_S,
                frequency=FREQUENCY_HZ,
                c_rr=C_RR,
                verbose=False,
            )
        finally:
            temp_yaml.unlink(missing_ok=True)

        measured = np.asarray(result.reference_speed_mps, dtype=float)
        simulated = np.asarray(result.simulated_speed_mps, dtype=float)
        if len(measured) != len(simulated):
            raise ValueError("Measured/simulated speed arrays have different lengths")
        time = np.arange(len(measured)) / FREQUENCY_HZ
        if len(time) == 0 or time[-1] < 329.0:
            raise ValueError("Simulation output is shorter than expected 330 seconds")
        if not np.all(np.isfinite(measured)) or not np.all(np.isfinite(simulated)):
            raise ValueError("Nonfinite vehicle speed detected")

        error = simulated - measured
        full_mask = (time >= 0) & (time < 330)
        early_mask = (time >= 0) & (time < 180)
        approach_mask = (time >= 180) & (time < 205)
        high_mask = (time >= 200) & (time <= 315) & (measured >= 20)
        core_mask = (time >= 215) & (time < 300) & (measured >= 20)
        after_mask = (time >= 310) & (time < 330)
        for label, mask in (
            ("full_0_330", full_mask),
            ("early_0_180", early_mask),
            ("approach_180_205", approach_mask),
            ("measured_ge20", high_mask),
            ("core_215_300", core_mask),
            ("after_310_330", after_mask),
        ):
            summarise(run, cd, label, mask, time, measured, error)

        plot_step = 10
        if not plotted_measured:
            ax_speed.plot(time[::plot_step], measured[::plot_step], color="black", lw=1.5, label="Recorded EV6")
            plotted_measured = True
        ax_speed.plot(time[::plot_step], simulated[::plot_step], lw=1.1, label=f"ROADVIEW Cd={cd:.2f}")
        ax_error.plot(time[::plot_step], error[::plot_step], lw=1.1, label=f"Cd={cd:.2f}")
        zoom_mask = (time >= 195) & (time <= 320)
        ax_zoom.plot(time[zoom_mask][::plot_step], error[zoom_mask][::plot_step], lw=1.2, label=f"Cd={cd:.2f}")

    for ax in (ax_speed, ax_error, ax_zoom):
        ax.axvspan(206.0, 309.5, color="gray", alpha=0.10, label=None)
        ax.grid(True, alpha=0.25)
        ax.legend()
    ax_error.axhline(0, color="black", lw=0.7)
    ax_zoom.axhline(0, color="black", lw=0.7)
    ax_speed.set_ylabel("Vehicle speed (m/s)")
    ax_error.set_ylabel("Simulated - recorded (m/s)")
    ax_error.set_xlabel("Recording time (s)")
    ax_zoom.set_ylabel("Speed error (m/s)")
    ax_zoom.set_xlabel("Recording time (s)")
    ax_zoom.set_xlim(195, 320)
    ax_speed.set_title(f"EV6 Run {run} | 330-second high-speed validation")
    ax_zoom.set_title(f"EV6 Run {run} | High-speed error detail")
    full_plot = OUT / f"run{run}_330s_cd_comparison.png"
    zoom_plot = OUT / f"run{run}_high_speed_error.png"
    fig.savefig(full_plot, dpi=160)
    fig_zoom.savefig(zoom_plot, dpi=160)
    plt.close(fig)
    plt.close(fig_zoom)
    print(f"Saved: {full_plot}")
    print(f"Saved: {zoom_plot}")

summary = pd.DataFrame(rows)
out_csv = OUT / "ev6_high_speed_330s_comparison.csv"
summary.to_csv(out_csv, index=False)
print("\n=== HIGH-SPEED SEGMENTS ===")
sel = summary.loc[summary["segment"].isin(["measured_ge20", "core_215_300"])]
print(sel.to_string(index=False, float_format=lambda x: f"{x:.5f}"))
print(f"\nSaved table: {out_csv}")
print("The original model configuration and physics were not changed.")
