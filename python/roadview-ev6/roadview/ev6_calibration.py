"""Sweep *experimental equivalent* wheel inertia on EV6 run 003.

Uses one manufacturer-candidate YAML and makes temporary independent YAML
copies for each inertia offset. Neither the input YAML nor ROADVIEW is edited.
This is a sensitivity study, not a physical wheel-inertia measurement.
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np
import yaml

from ev6_simulation import RESULTS_DIR, project_path, simulate


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", choices=("001", "002", "003", "004"), default="003")
    parser.add_argument("--base-yaml", default="ev6_manufacturer_candidate.yaml")
    parser.add_argument("--offsets", type=float, nargs="+", default=[0.0, 1.0, 1.5],
                        help="Add to each of the 4 wheel inertias in kg m^2")
    parser.add_argument("--baseline-yaml", default=None,
                        help="Optional existing unmodified diagnostic YAML to compare")
    parser.add_argument("--duration", type=float, default=75)
    parser.add_argument("--frequency", type=int, default=1000)
    parser.add_argument("--c-rr", type=float, default=0.006)
    parser.add_argument("--out", default="results/ev6_validation")
    args = parser.parse_args()

    out = project_path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    temp_dir = out / "generated_yaml"
    temp_dir.mkdir(parents=True, exist_ok=True)

    base_path = project_path(args.base_yaml)
    if not base_path.is_file():
        raise FileNotFoundError(base_path)
    with base_path.open(encoding="utf-8") as f:
        base = yaml.safe_load(f)
    base_inertia = np.asarray(base["tire"]["inertia"], dtype=float)
    if base_inertia.shape != (4,):
        raise ValueError("Expected four tire.inertia values in YAML")

    csv_path = f"results/ev6_data/ev6_run_{args.run}_100Hz.csv"
    rows: list[dict] = []
    saved_files: list[Path] = []

    configs: list[tuple[str, Path]] = []
    if args.baseline_yaml:
        configs.append(("original_diagnostic", project_path(args.baseline_yaml)))

    for offset in args.offsets:
        label = f"ev6_inertia_plus_{offset:g}".replace(".", "p").replace("-", "minus")
        # Build a fresh YAML each time. Do not mutate the in-memory base dict.
        import copy
        candidate = copy.deepcopy(base)
        candidate["tire"]["inertia"] = (base_inertia + offset).tolist()
        yaml_path = temp_dir / f"{label}.yaml"
        yaml_path.write_text(yaml.safe_dump(candidate, sort_keys=False), encoding="utf-8")
        configs.append((label, yaml_path))

    for label, config_path in configs:
        tag = f"run{args.run}_{label}_{args.duration:g}s".replace(".", "p")
        print(f"\nRunning {label}: {config_path.name}", flush=True)
        result = simulate(
            dataset=csv_path, config=config_path,
            duration=args.duration, frequency=args.frequency,
            c_rr=args.c_rr, tag=tag,
        )
        path = result.save(out)
        saved_files.append(path)
        record = {"label": label, "run": args.run, "yaml": str(config_path),
                  "mass_kg": result.meta["mass_kg"], "cd": result.meta["cd"],
                  "wheel_inertia_kgm2": str(result.meta["wheel_inertia_kgm2"]),
                  **result.metrics}
        rows.append(record)
        print(f"  RMSE: {record['speed_rmse_mps']:.4f} m/s | "
              f"moving: {record['moving_rmse_mps']:.4f} m/s | "
              f"braking: {record['braking_rmse_mps']:.4f} m/s | "
              f"acceleration: {record['acceleration_rmse_mps']:.4f} m/s", flush=True)

    summary_csv = out / f"run{args.run}_inertia_sweep_metrics.csv"
    with summary_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print("\nSaved summary:", summary_csv)

    # Dashboard generation is optional to keep core simulation independent
    # of plotly availability. The HTML contains all JS and is shareable offline.
    try:
        from ev6_plotly_dashboard import build_dashboard
        html = out / f"run{args.run}_inertia_sweep_interactive.html"
        build_dashboard(saved_files, html)
        print("Saved interactive Plotly dashboard:", html)
    except ImportError:
        print("Plotly not installed: pip install plotly")
        print("You can still use the CSV and .npz results.")


if __name__ == "__main__":
    main()
