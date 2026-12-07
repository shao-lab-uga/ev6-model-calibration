"""Two targeted full ROADVIEW EV6 simulations, compared to saved baseline runs.

Run from the vehicle-dynamics repository root:
    .\\.venv\\Scripts\\python.exe ev6_targeted_full_sensitivity.py

Runs two 330-s simulations on EV6 Run 002 at 1000 Hz:
  B: Cd=0.28, area=2.50 m^2, external Crr=0.006
  C: Cd=0.28, area=2.25 m^2, external Crr=0.008

Compares speed tracking against previously saved Run 002 force-balance
CSV results for Cd=0.28 and Cd=0.36, when present. The source data are
an interpolation of the same 100-Hz EV6 recording in all configurations.

This is a diagnostic sensitivity study, not physical parameter identification.
"""
from __future__ import annotations

import csv
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

from ev6_simulation_wheel_audit import simulate


ROOT = Path(__file__).resolve().parent
RUN = "002"
DATA = ROOT / f"results/ev6_data/ev6_run_{RUN}_100Hz.csv"
BASE_YAML = ROOT / "ev6_inertia_test_1p5.yaml"
FORCE_DIR = ROOT / "results/ev6_validation/high_speed/force_balance"
OUTPUT = ROOT / "results/ev6_validation/high_speed/parameter_sensitivity/full_roadview/run002"
FREQUENCY = 1000
DURATION = 330.0


def validate_baseline_config(p: dict) -> None:
    aero = p["aerodynamics"]
    expected = {
        "air_drag_coefficient": 0.28,
        "front_area": 2.25,
    }
    for key, target in expected.items():
        value = float(aero[key])
        if not np.isclose(value, target):
            raise ValueError(
                f"Expected original YAML {key}={target}, but found {value}. "
                "Preserve baseline and inspect before proceeding."
            )
    if not np.isclose(float(p["tire"]["rolling_resistance_coefficient"]), 0.0):
        raise ValueError("Expected built-in tire rolling resistance=0; examine configuration first.")


def load_saved_case(path: Path) -> tuple[np.ndarray, np.ndarray] | None:
    """Read historical 100-Hz speed trace without extrapolating its time range."""
    if not path.is_file():
        print(f"  Historical result not found, skipping: {path}")
        return None
    df = pd.read_csv(path, usecols=["time_s", "speed_before_mps"])
    time = df["time_s"].to_numpy(dtype=float)
    speed = df["speed_before_mps"].to_numpy(dtype=float)
    if (len(time) < 2 or not np.all(np.isfinite(time))
            or not np.all(np.isfinite(speed)) or np.any(np.diff(time) <= 0)):
        raise ValueError(f"Invalid or non-monotonic historical time/speed: {path}")
    print(f"  Historical {path.name}: {time[0]:.5f}–{time[-1]:.5f} s, {len(time):,} rows")
    return time, speed


def evaluate_case(label: str, time: np.ndarray, ref: np.ndarray, sim: np.ndarray, measured_accel: np.ndarray) -> list[dict]:
    error = sim - ref
    # Same 100-Hz finite-difference method for historical and new cases.
    # This is a derived acceleration residual, not ROADVIEW's logged body-force acceleration.
    derived_accel_residual = np.gradient(sim, time) - measured_accel
    windows = [("full_common_overlap", 0.0, 330.0),
               ("early_30_120", 30.0, 120.0),
               ("highway_215_300", 215.0, 300.0)]
    rows = []
    for window, start, stop in windows:
        mask = (time >= start) & (time < stop)
        if not np.any(mask):
            raise ValueError(f"No data in {window} for {label}")
        e = error[mask]
        rows.append({
            "case": label, "interval": window, "sample_count": int(mask.sum()),
            "speed_rmse_mps": float(np.sqrt(np.mean(e**2))),
            "speed_mae_mps": float(np.mean(np.abs(e))),
            "mean_speed_error_mps": float(np.mean(e)),
            "end_speed_error_mps": float(e[-1]),
            "mean_recorded_speed_mps": float(np.mean(ref[mask])),
            "mean_derived_accel_residual_mps2": float(np.mean(derived_accel_residual[mask])),
        })
    return rows


def main() -> None:
    expected_source = f"ev6_run_{RUN}_100Hz.csv"
    if DATA.name != expected_source:
        raise RuntimeError(
            f"Data routing error: expected {expected_source}, got {DATA.name}"
        )
    print(f"Source dataset: {DATA.resolve()}", flush=True)
    for f in (DATA, BASE_YAML):
        if not f.is_file():
            raise FileNotFoundError(f"Missing required file: {f}")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with BASE_YAML.open("r", encoding="utf-8") as f:
        baseline = yaml.safe_load(f)
    validate_baseline_config(baseline)
    source = pd.read_csv(DATA, usecols=["time_s", "speed_mps", "accel_mps2_0p5s_smooth"])
    t0 = float(source["time_s"].iloc[0])
    time = source["time_s"].to_numpy(dtype=float) - t0
    speed = source["speed_mps"].to_numpy(dtype=float)
    mask = (time >= 0) & (time < DURATION)
    measured_accel = source["accel_mps2_0p5s_smooth"].to_numpy(dtype=float)[mask]
    time, speed = time[mask], speed[mask]
    print(
        f"Recorded Run {RUN}: {len(time):,} samples; "
        f"speed {float(np.min(speed)):.3f}–{float(np.max(speed)):.3f} m/s", 
        flush=True,
    )
    if not len(time) or time[-1] < 300:
        raise ValueError("Recorded Run 002 does not cover the analysis interval")

    # Historical force-balance CSVs can finish one 100-Hz sample before the
    # source recording (e.g., 329.98 vs. 329.99 s). Compare ONLY on the
    # genuine shared time interval; do not silently extrapolate the last value.
    history: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for label, cd in (("A_baseline_Cd028", "0p28"),
                      ("D_previous_Cd036", "0p36")):
        path = FORCE_DIR / f"run002_cd{cd}_force_balance_100Hz.csv"
        prior = load_saved_case(path)
        if prior is not None:
            htime, _ = prior
            if htime[0] > 30 or htime[-1] < 299.98:
                print(f"  Skipping {label}: does not cover the full 215–300 s highway window")
            else:
                history[label] = prior

    missing_history = {"A_baseline_Cd028", "D_previous_Cd036"} - history.keys()
    if missing_history:
        missing_paths = [str(FORCE_DIR / f"run002_cd{cd}_force_balance_100Hz.csv")
                         for cd in ("0p28", "0p36")]
        raise FileNotFoundError(
            "Run 002 four-case comparison requires BOTH saved historical baselines. "
            f"Missing/insufficient: {sorted(missing_history)}. Expected locations: {missing_paths}. "
            "No new full ROADVIEW simulations have started."
        )

    shared_start = max([float(time[0])] + [float(x[0][0]) for x in history.values()])
    shared_end = min([float(time[-1])] + [float(x[0][-1]) for x in history.values()])
    if shared_end < 299.98 or shared_start > 30:
        raise ValueError(
            f"Historical/source time overlap is {shared_start:.4f}–{shared_end:.4f} s; "
            "cannot compare the specified windows. Inspect input time stamps."
        )
    common = (time >= shared_start) & (time <= shared_end)
    time, speed, measured_accel = time[common], speed[common], measured_accel[common]
    print(f"  Common comparison grid: {time[0]:.5f}–{time[-1]:.5f} s, "
          f"{len(time):,} recorded samples")

    cases: dict[str, np.ndarray] = {}
    # Guard against accidental Run-001/Run-002 mixing. The historical force
    # audit saves the original reference speed at each recorded 100-Hz time.
    # Validate it independently against the selected dataset before reuse.
    for label, cd in (("A_baseline_Cd028", "0p28"),
                      ("D_previous_Cd036", "0p36")):
        csv_path = FORCE_DIR / f"run{RUN}_cd{cd}_force_balance_100Hz.csv"
        src = pd.read_csv(csv_path, usecols=["time_s", "recorded_speed_mps"])
        old_t = src["time_s"].to_numpy(dtype=float)
        old_v = src["recorded_speed_mps"].to_numpy(dtype=float)
        reference_delta = np.interp(time, old_t, old_v) - speed
        reference_rmse = float(np.sqrt(np.mean(reference_delta**2)))
        print(
            f"  Reference provenance check {label}: "
            f"recorded speed RMSE={reference_rmse:.6f} m/s",
            flush=True,
        )
        if reference_rmse > 0.05:
            raise ValueError(
                f"Recorded reference data for {label} are inconsistent "
                f"with {DATA.name}: RMSE={reference_rmse:.4f} m/s. "
                "Stop rather than combine results from different runs."
            )

    for label, (htime, hspeed) in history.items():
        # A tiny FP-only tolerance is okay, but clipping outside actual data is not.
        if time[0] < htime[0] - 1e-8 or time[-1] > htime[-1] + 1e-8:
            raise ValueError(f"Historical overlap alignment failed for {label}")
        cases[label] = np.interp(time, htime, hspeed)

    # Each candidate uses its own temporary YAML copy. No input YAML or ROADVIEW
    # source file is modified. Crr is passed to simulate(), not stored in YAML.
    scenarios = [
        ("B_area_2p50", 2.50, 0.006),
        ("C_external_Crr_0p008", 2.25, 0.008),
    ]
    pd.DataFrame([
        {"case": "A_baseline_Cd028", "Cd": 0.28, "area_m2": 2.25, "external_Crr": 0.006, "source": "saved force-balance CSV"},
        {"case": "B_area_2p50", "Cd": 0.28, "area_m2": 2.50, "external_Crr": 0.006, "source": "full ROADVIEW simulation"},
        {"case": "C_external_Crr_0p008", "Cd": 0.28, "area_m2": 2.25, "external_Crr": 0.008, "source": "full ROADVIEW simulation"},
        {"case": "D_previous_Cd036", "Cd": 0.36, "area_m2": 2.25, "external_Crr": 0.006, "source": "saved force-balance CSV"},
    ]).to_csv(OUTPUT / "scenario_parameters.csv", index=False)
    with tempfile.TemporaryDirectory(prefix="ev6_sens_", dir=OUTPUT) as folder:
        tempdir = Path(folder)
        for label, area, c_rr in scenarios:
            config_data = yaml.safe_load(yaml.safe_dump(baseline))
            config_data["aerodynamics"]["front_area"] = area
            config_path = tempdir / f"{label}.yaml"
            config_path.write_text(yaml.safe_dump(config_data, sort_keys=False), encoding="utf-8")
            print(f"\nRunning {label}: Cd=0.28, frontal area={area:.2f} m^2, external Crr={c_rr:.3f}", flush=True)
            result = simulate(
                dataset=DATA, config=config_path, duration=DURATION,
                frequency=FREQUENCY, c_rr=c_rr, tag=f"run002_{label}_330s",
                verbose=False,
            )
            model_speed = np.asarray(result.simulated_speed_mps, dtype=float)
            # simulate() integrates on a 1000-Hz time grid from source_time[0].
            model_time = np.arange(len(model_speed), dtype=float) / FREQUENCY
            if model_time[-1] < time[-1] - 0.001:
                raise ValueError(f"{label} simulation shorter than required time range")
            cases[label] = np.interp(time, model_time, model_speed)
            print(f"  Completed {label}", flush=True)

    rows = []
    for name, model in cases.items():
        rows.extend(evaluate_case(name, time, speed, model, measured_accel))
    summary = pd.DataFrame(rows)
    order = ["A_baseline_Cd028", "B_area_2p50", "C_external_Crr_0p008", "D_previous_Cd036"]
    summary["case"] = pd.Categorical(summary["case"], categories=order, ordered=True)
    summary = summary.sort_values(["interval", "case"])
    path = OUTPUT / "run002_full_sensitivity_speed_metrics.csv"
    summary.to_csv(path, index=False)

    print("\n=== RUN 002: HIGHWAY 215-300s, MATCHED 100-Hz SPEED METRICS ===")
    cols = ["case", "speed_rmse_mps", "speed_mae_mps", "mean_speed_error_mps", "end_speed_error_mps", "mean_derived_accel_residual_mps2"]
    print(summary.loc[summary["interval"] == "highway_215_300", cols].to_string(index=False, float_format=lambda x: f"{x:.5f}"))
    print("\nNote: Error = simulated vehicle speed minus recorded speed.")
    print("Candidate areas and Crr values are hypothetical sensitivity scenarios, NOT verified EV6 values.")

    # Store compact matching traces for later comparative plots or derivative audits.
    traces = pd.DataFrame({"time_s": time, "recorded_speed_mps": speed,
                           "recorded_accel_mps2": measured_accel})
    for name, model in cases.items():
        traces[name + "_speed_mps"] = model
        traces[name + "_speed_error_mps"] = model - speed
        traces[name + "_derived_accel_residual_mps2"] = np.gradient(model, time) - measured_accel
    traces.to_csv(OUTPUT / "run002_full_sensitivity_traces_100Hz.csv", index=False)

    high = (time >= 215) & (time < 300)
    fig, ax = plt.subplots(figsize=(11, 5.5))
    for name in order:
        if name in cases:
            ax.plot(time[high], (cases[name] - speed)[high], label=name, linewidth=1.4)
    ax.axhline(0, color="black", alpha=0.5, linewidth=0.8)
    ax.set(xlabel="Time (s)", ylabel="Simulated − recorded speed (m/s)",
           title="EV6 Run 002: Full ROADVIEW parameter sensitivity, highway interval")
    ax.legend(loc="best")
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(OUTPUT / "run002_highway_speed_error_comparison.png", dpi=170)
    plt.close(fig)
    print(f"\nSaved metrics, traces and figure to:\n  {OUTPUT}")
    # Optional cross-run comparison: use exactly the same saved per-interval
    # metrics as the previous Run 001 report. This is descriptive, not proof
    # of transfer across independent drive cycles.
    run001_file = OUTPUT.parent / "run001_full_sensitivity_speed_metrics.csv"
    if not run001_file.is_file():
        print(f"\nRun 001 summary not found at {run001_file}; Run 002 results are complete.")
        return

    previous = pd.read_csv(run001_file)
    current = pd.read_csv(path)
    frames = []
    for run, frame in (("001", previous), ("002", current)):
        if not {"case", "interval", "speed_rmse_mps"}.issubset(frame.columns):
            raise ValueError(f"Unexpected metrics columns for Run {run}")
        frame = frame.loc[frame["interval"] == "highway_215_300", [
            "case", "speed_rmse_mps", "speed_mae_mps", "mean_speed_error_mps",
            "end_speed_error_mps", "mean_derived_accel_residual_mps2"
        ]].copy()
        frame["run"] = run
        ref = frame.loc[frame["case"] == "A_baseline_Cd028", "speed_rmse_mps"]
        if len(ref) != 1:
            raise ValueError(f"Run {run} baseline row missing or duplicated")
        frame["rmse_reduction_vs_baseline_pct"] = (
            100.0 * (1.0 - frame["speed_rmse_mps"] / float(ref.iloc[0]))
        )
        frames.append(frame)
    crossrun = pd.concat(frames, ignore_index=True)
    combined_file = OUTPUT.parent / "run001_run002_highway_case_comparison.csv"
    crossrun.to_csv(combined_file, index=False)
    print("\n=== RUN 001 vs 002: HIGHWAY 215-300s SPEED RMSE ===")
    print(crossrun[["run", "case", "speed_rmse_mps", "rmse_reduction_vs_baseline_pct"]]
          .to_string(index=False, float_format=lambda x: f"{x:.4f}"))
    print(f"\nSaved cross-run comparison: {combined_file}")


if __name__ == "__main__":
    main()
