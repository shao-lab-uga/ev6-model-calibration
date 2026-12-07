r"""Time-resolved EV6 ROADVIEW speed-error comparison for two Cd cases.

Run from the vehicle-dynamics repository root:
    .\.venv\Scripts\python.exe ev6_crossrun_error_diagnostics.py

Uses ev6_simulation_wheel_audit.simulate() without editing the original YAML
or ROADVIEW physics. The temporary YAML is deleted after each run.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from tempfile import NamedTemporaryFile

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

from ev6_simulation_wheel_audit import simulate

BASE_CONFIG = Path("ev6_inertia_test_1p5.yaml")
DATA_DIR = Path("results/ev6_data")
OUTPUT_DIR = Path("results/ev6_validation/cross_run")
CD_VALUES = (0.28, 0.36)
FREQUENCY_HZ = 1000
C_RR = 0.006


def get_windows(duration_s: float) -> list[tuple[float, float]]:
    """Separate initialization from subsequent 30-second windows."""
    boundaries = [0, 5, 30, 60, 90, 120, 150]
    boundaries = [t for t in boundaries if t < duration_s]
    boundaries.append(duration_s)
    return list(zip(boundaries[:-1], boundaries[1:]))


def run_one(run: str, cd: float, duration_s: float, base_config: dict):
    config = yaml.safe_load(yaml.safe_dump(base_config))
    config["aerodynamics"]["air_drag_coefficient"] = cd

    # A file in the repo root keeps relative YAML paths resolvable.
    with NamedTemporaryFile(
        mode="w",
        suffix=".yaml",
        prefix="ev6_cd_temp_",
        dir=Path.cwd(),
        delete=False,
        encoding="utf-8",
    ) as handle:
        yaml.safe_dump(config, handle)
        temporary_yaml = Path(handle.name)

    try:
        result = simulate(
            dataset=DATA_DIR / f"ev6_run_{run}_100Hz.csv",
            config=temporary_yaml,
            duration=duration_s,
            frequency=FREQUENCY_HZ,
            c_rr=C_RR,
            verbose=False,
        )
    finally:
        temporary_yaml.unlink(missing_ok=True)

    measured = np.asarray(result.reference_speed_mps, dtype=float).reshape(-1)
    simulated = np.asarray(result.simulated_speed_mps, dtype=float).reshape(-1)
    if measured.shape != simulated.shape or len(measured) == 0:
        raise ValueError("Recorded/simulated speed arrays have incompatible shapes.")
    if not (np.isfinite(measured).all() and np.isfinite(simulated).all()):
        raise ValueError("Recorded/simulated speed arrays contain NaN or infinity.")

    time = np.arange(len(measured), dtype=float) / FREQUENCY_HZ
    return time, measured, simulated


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=180.0)
    parser.add_argument("--runs", nargs="+", choices=("001", "002"), default=("001", "002"))
    args = parser.parse_args()

    if args.duration <= 0:
        parser.error("--duration must be positive")

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with BASE_CONFIG.open("r", encoding="utf-8") as handle:
        original_config = yaml.safe_load(handle)

    windows = get_windows(args.duration)
    records = []

    for run in args.runs:
        csv_path = DATA_DIR / f"ev6_run_{run}_100Hz.csv"
        if not csv_path.exists():
            raise FileNotFoundError(f"Missing input dataset: {csv_path}")
        torque_df = pd.read_csv(csv_path, usecols=["time_s", "torque_total_Nm"])
        if not np.isfinite(torque_df["torque_total_Nm"].to_numpy()).all():
            raise ValueError(f"Nonfinite measured torque in {csv_path}")

        print(f"\n========== RUN {run} ==========")
        fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True,
                                 gridspec_kw={"height_ratios": [1.15, 1.5, 1]})
        plotted_measured = False

        for cd in CD_VALUES:
            print(f"\nCd = {cd:.2f}")
            time, measured, simulated = run_one(run, cd, args.duration, original_config)
            error = simulated - measured
            subset_step = max(1, int(FREQUENCY_HZ / 100))

            if not plotted_measured:
                axes[0].plot(time[::subset_step], measured[::subset_step],
                             color="black", linewidth=1.6, label="Recorded EV6")
                plotted_measured = True

            axes[0].plot(time[::subset_step], simulated[::subset_step],
                         linewidth=1.1, label=f"ROADVIEW Cd={cd:.2f}")
            axes[1].plot(time[::subset_step], error[::subset_step],
                         linewidth=1.2, label=f"Cd={cd:.2f}")

            for start, end in windows:
                # Endpoint excluded: no samples are counted twice.
                mask = (time >= start) & (time < end)
                if not np.any(mask):
                    continue
                e = error[mask]
                v = measured[mask]
                t = time[mask]
                peak_local_index = int(np.argmax(np.abs(e)))
                record = {
                    "run": run,
                    "cd": cd,
                    "window_s": f"{start:g}-{end:g}",
                    "samples": len(e),
                    "rmse_mps": float(np.sqrt(np.mean(e ** 2))),
                    "mean_error_mps": float(np.mean(e)),
                    "signed_peak_error_mps": float(e[peak_local_index]),
                    "peak_error_time_s": float(t[peak_local_index]),
                    "mean_measured_speed_mps": float(np.mean(v)),
                    "max_measured_speed_mps": float(np.max(v)),
                }
                records.append(record)
                print(
                    f"{record['window_s']:>8} s | "
                    f"RMSE={record['rmse_mps']:.5f} | "
                    f"bias={record['mean_error_mps']:+.5f} | "
                    f"peak={record['signed_peak_error_mps']:+.5f} "
                    f"at {record['peak_error_time_s']:.2f} s"
                )

            print(f"Overall 0-{args.duration:g} s RMSE = "
                  f"{np.sqrt(np.mean(error**2)):.5f} m/s")

        axes[1].axhline(0, linewidth=0.8, color="black")
        axes[2].plot(torque_df["time_s"], torque_df["torque_total_Nm"],
                     color="gray", linewidth=0.9, label="Measured total wheel torque")
        axes[2].axhline(0, linewidth=0.7, color="black")
        axes[0].set_ylabel("Vehicle speed (m/s)")
        axes[1].set_ylabel("Simulated - measured (m/s)")
        axes[2].set_ylabel("Signed torque (Nm)")
        axes[2].set_xlabel("Recording time (s)")
        axes[0].set_title(f"EV6 Run {run} | ROADVIEW validation, Cd sensitivity")
        for axis in axes:
            axis.set_xlim(0, args.duration)
            axis.grid(True, alpha=0.25)
            axis.legend(loc="best")
        for boundary in (5, 30, 60, 90, 120, 150):
            if boundary < args.duration:
                axes[1].axvline(boundary, color="gray", linestyle="--", alpha=0.2)
        fig.tight_layout()
        plot_path = OUTPUT_DIR / f"run{run}_cd_error_comparison.png"
        fig.savefig(plot_path, dpi=160)
        plt.close(fig)
        print(f"Saved graph: {plot_path}")

    results = pd.DataFrame.from_records(records)
    csv_output = OUTPUT_DIR / "crossrun_error_windows.csv"
    results.to_csv(csv_output, index=False)
    print("\n===== ALL ERROR WINDOWS =====")
    print(results.to_string(index=False, float_format=lambda number: f"{number:.5f}"))
    print(f"\nSaved table: {csv_output}")
    print("Original YAML and ROADVIEW source files were not modified.")


if __name__ == "__main__":
    main()
