r"""ROADVIEW EV6: controlled aerodynamic-drag sensitivity (no permanent edits).

Run from ROADVIEW repository root:
    .\.venv\Scripts\python.exe ev6_aero_sensitivity_check.py

The existing simulation function and its torque/resistance physics stay unchanged.
This is a diagnostic sweep, NOT identification of physical EV6 drag coefficient.
"""

import argparse
import tempfile
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

from ev6_simulation_wheel_audit import simulate

ROOT = Path(__file__).resolve().parent
OUTPUT_DIR = ROOT / "results" / "ev6_validation" / "aero_sensitivity"


def find_drag_fields(obj, prefix=()):
    """Find YAML keys called air_drag_coefficient, including nested mappings."""
    matches = []
    if isinstance(obj, dict):
        for key, value in obj.items():
            path = prefix + (str(key),)
            if str(key) == "air_drag_coefficient":
                matches.append(path)
            matches.extend(find_drag_fields(value, path))
    elif isinstance(obj, list):
        for index, value in enumerate(obj):
            matches.extend(find_drag_fields(value, prefix + (index,)))
    return matches


def set_at_path(obj, path, value):
    current = obj
    for item in path[:-1]:
        current = current[item]
    current[path[-1]] = float(value)


def select_summary(run, cd, result, hz):
    error = np.asarray(result.error_mps, dtype=float)
    t = np.arange(len(error), dtype=float) / hz
    early = (t >= 0) & (t < 150)
    late = (t >= 155) & (t <= 180)
    if not late.any():
        raise RuntimeError("No late interval samples. Use --duration 180.")
    e0 = float(np.interp(155.0, t, error))
    e1 = float(np.interp(180.0, t, error))
    return {
        "run": run,
        "cd": float(cd),
        "overall_rmse_mps": float(result.metrics["speed_rmse_mps"]),
        "early_0_150_rmse_mps": float(np.sqrt(np.mean(error[early] ** 2))),
        "late_155_180_rmse_mps": float(np.sqrt(np.mean(error[late] ** 2))),
        "late_mean_error_mps": float(np.mean(error[late])),
        "late_error_change_mps": e1 - e0,
        "final_error_mps": e1,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--yaml", default="ev6_inertia_test_1p5.yaml")
    parser.add_argument("--cd", nargs="+", type=float, default=[0.24, 0.28, 0.32, 0.36])
    parser.add_argument("--runs", nargs="+", choices=["003", "004"], default=["003", "004"])
    parser.add_argument("--duration", type=float, default=180.0)
    parser.add_argument("--frequency", type=int, default=1000)
    parser.add_argument("--c-rr", type=float, default=0.006)
    args = parser.parse_args()

    if args.duration < 180.0:
        parser.error("Use at least 180 seconds for the defined late-error comparison.")
    if any(not np.isfinite(x) or x <= 0 for x in args.cd):
        parser.error("All drag coefficients must be positive finite numbers.")

    yaml_path = ROOT / args.yaml
    with yaml_path.open("r", encoding="utf-8") as handle:
        baseline = yaml.safe_load(handle)
    fields = find_drag_fields(baseline)
    if len(fields) != 1:
        raise RuntimeError(
            f"Expected one 'air_drag_coefficient' field in {yaml_path}, found {len(fields)}. "
            "Do not guess the field; inspect your YAML."
        )
    key_path = fields[0]
    current = baseline
    for key in key_path:
        current = current[key]
    original_cd = float(current)
    print("YAML Cd path:", ".".join(map(str, key_path)))
    print("Original Cd:", original_cd)
    print("Mass and c_rr are unchanged. Temporary YAML copies only.\n")

    records = []
    for cd in args.cd:
        # YAML re-read each time to prevent in-memory changes carrying over.
        with yaml_path.open("r", encoding="utf-8") as handle:
            candidate = yaml.safe_load(handle)
        set_at_path(candidate, key_path, cd)

        with tempfile.TemporaryDirectory(prefix="roadview_ev6_cd_") as temp_dir:
            temporary_yaml = Path(temp_dir) / "candidate.yaml"
            with temporary_yaml.open("w", encoding="utf-8") as handle:
                yaml.safe_dump(candidate, handle, sort_keys=False)
            for run in args.runs:
                print(f"Run {run}: Cd={cd:.3f} ...", flush=True)
                result = simulate(
                    dataset=f"results/ev6_data/ev6_run_{run}_100Hz.csv",
                    config=temporary_yaml,
                    duration=args.duration,
                    frequency=args.frequency,
                    c_rr=args.c_rr,
                    verbose=False,
                )
                record = select_summary(run, cd, result, args.frequency)
                records.append(record)
                print(
                    f"  overall RMSE={record['overall_rmse_mps']:.5f} m/s; "
                    f"late RMSE={record['late_155_180_rmse_mps']:.5f} m/s; "
                    f"late drift={record['late_error_change_mps']:+.5f} m/s"
                )

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    dataframe = pd.DataFrame.from_records(records)
    output_path = OUTPUT_DIR / "ev6_cd_sensitivity.csv"
    dataframe.to_csv(output_path, index=False)
    print("\n=== RESULTS ===")
    print(dataframe.to_string(index=False, float_format=lambda v: f"{v:.5f}"))
    print("\nSaved:", output_path)
    print("Original YAML and ROADVIEW physics code were not modified.")
    print("Lower error does not establish physically correct Cd or dyno road load.")


if __name__ == "__main__":
    main()
