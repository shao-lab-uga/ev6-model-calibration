r"""Read-only phase audit of completed EV6 ROADVIEW Run 001/002 sensitivity tests.

Place this file in the vehicle-dynamics repository root and run:
    .\.venv\Scripts\python.exe ev6_crossrun_error_growth_audit.py

No ROADVIEW simulations are launched; the script reads saved 100-Hz traces.
Shows how much speed error exists at 215 s and how much accumulates during 215-300 s.
"""
from __future__ import annotations

from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
BASE = ROOT / "results/ev6_validation/high_speed/parameter_sensitivity/full_roadview"
OUT = BASE / "crossrun_error_growth"
CASES = (
    "A_baseline_Cd028",
    "B_area_2p50",
    "C_external_Crr_0p008",
    "D_previous_Cd036",
)
WINDOWS = (
    ("initial_0_30", 0, 30),
    ("early_30_120", 30, 120),
    ("middle_120_215", 120, 215),
    ("highway_215_300", 215, 300),
    ("late_300_330", 300, 330),
    ("full_0_330", 0, 330),
)


def read_run(run: str) -> pd.DataFrame:
    folder = BASE if run == "001" else BASE / "run002"
    path = folder / f"run{run}_full_sensitivity_traces_100Hz.csv"
    if not path.is_file():
        raise FileNotFoundError(f"Missing completed Run {run} traces: {path}")
    needed = ["time_s", "recorded_speed_mps"] + [f"{name}_speed_mps" for name in CASES]
    data = pd.read_csv(path)
    missing = sorted(set(needed).difference(data.columns))
    if missing:
        raise ValueError(f"Missing columns in {path}: {missing}")
    data = data[needed].copy()
    if not np.isfinite(data.to_numpy(dtype=float)).all():
        raise ValueError(f"Non-finite values found in {path}")
    t = data["time_s"].to_numpy(dtype=float)
    if len(t) < 100 or np.any(np.diff(t) <= 0) or t[0] > 0.02 or t[-1] < 329.9:
        raise ValueError(f"Unexpected Run {run} time coverage: {t[0]:.5f}–{t[-1]:.5f}")
    # Independent reference-speed provenance check (prevents another 001/002 routing mix-up).
    source_path = ROOT / f"results/ev6_data/ev6_run_{run}_100Hz.csv"
    if not source_path.is_file():
        raise FileNotFoundError(f"Missing source recording for run check: {source_path}")
    source = pd.read_csv(source_path, usecols=["time_s", "speed_mps"])
    source_time = source["time_s"].to_numpy(dtype=float)
    source_time -= source_time[0]
    if t[0] < source_time[0] - 0.01 or t[-1] > source_time[-1] + 0.01:
        raise ValueError(f"Run {run}: trace time exceeds source recording")
    ref_check = np.interp(t, source_time, source["speed_mps"].to_numpy(dtype=float))
    source_rmse = float(np.sqrt(np.mean((ref_check - data["recorded_speed_mps"].to_numpy(dtype=float))**2)))
    print(f"Run {run}: {path.name}, {len(t):,} points, reference check RMSE {source_rmse:.6f} m/s")
    if source_rmse > 0.05:
        raise ValueError(f"Run {run} traces appear inconsistent with source recording (RMSE={source_rmse:.3f} m/s)")
    return data


def phase_rows(run: str, df: pd.DataFrame) -> list[dict]:
    t = df["time_s"].to_numpy(dtype=float)
    ref = df["recorded_speed_mps"].to_numpy(dtype=float)
    results = []
    for case in CASES:
        error = df[f"{case}_speed_mps"].to_numpy(dtype=float) - ref
        for phase, begin, end in WINDOWS:
            mask = (t >= begin) & (t < end)
            indices = np.flatnonzero(mask)
            if len(indices) < 2:
                raise ValueError(f"Missing {run}/{case}/{phase} data")
            e = error[indices]
            results.append({
                "run": run,
                "case": case,
                "phase": phase,
                "n_samples": len(e),
                "error_start_mps": float(e[0]),
                "error_end_mps": float(e[-1]),
                "error_growth_mps": float(e[-1] - e[0]),
                "mean_error_mps": float(np.mean(e)),
                "speed_rmse_mps": float(np.sqrt(np.mean(e**2))),
                "mean_recorded_speed_mps": float(np.mean(ref[indices])),
            })
    return results


def make_plots(run: str, df: pd.DataFrame) -> None:
    t = df["time_s"].to_numpy(dtype=float)
    ref = df["recorded_speed_mps"].to_numpy(dtype=float)
    fig, ax = plt.subplots(figsize=(11, 5.5))
    for case in CASES:
        ax.plot(t, df[f"{case}_speed_mps"].to_numpy(dtype=float) - ref, label=case, linewidth=1.3)
    for boundary in (30, 120, 215, 300):
        ax.axvline(boundary, linestyle="--", linewidth=0.7, alpha=0.5)
    ax.axhline(0, linewidth=0.8, alpha=0.6)
    ax.set(xlim=(0, 330), xlabel="Elapsed time (s)", ylabel="Simulated − recorded speed (m/s)",
           title=f"EV6 Run {run}: full 330-s accumulated speed error")
    ax.grid(alpha=0.22)
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / f"run{run}_full_error_growth.png", dpi=160)
    plt.close(fig)


def main() -> None:
    frames = {run: read_run(run) for run in ("001", "002")}
    OUT.mkdir(parents=True, exist_ok=True)
    phase = pd.DataFrame([row for run, df in frames.items() for row in phase_rows(run, df)])
    phase.to_csv(OUT / "crossrun_phase_error_metrics.csv", index=False)
    for run, df in frames.items():
        make_plots(run, df)

    highway = phase.loc[phase["phase"] == "highway_215_300"].copy()
    highway = highway[["run", "case", "error_start_mps", "error_end_mps", "error_growth_mps", "speed_rmse_mps"]]
    highway.to_csv(OUT / "crossrun_highway_error_growth.csv", index=False)
    print("\n=== ERROR ALREADY PRESENT AT 215 s VS ADDED THROUGH 300 s ===")
    print(highway.to_string(index=False, float_format=lambda x: f"{x:.4f}"))

    print("\n=== PHASE RMSE (0–330 s) ===")
    table = phase.pivot(index=["run", "case"], columns="phase", values="speed_rmse_mps")
    show = ["initial_0_30", "early_30_120", "middle_120_215", "highway_215_300", "late_300_330", "full_0_330"]
    print(table[show].to_string(float_format=lambda x: f"{x:.4f}"))

    print("\nInterpretation: error_growth_mps is the measured change in simulated-minus-recorded")
    print("speed error within the time window, NOT a new force measurement or local fit.")
    print(f"\nSaved CSV reports and two figures to: {OUT}")


if __name__ == "__main__":
    main()
