"""ROADVIEW EV6: exploratory vehicle-mass and rolling-resistance sensitivity.

Does not modify original YAML or ROADVIEW source and reuses
`ev6_simulation_wheel_audit.simulate()` without altering its integration order.

Run:
    python -m py_compile ev6_mass_roadload_sensitivity.py
    python ev6_mass_roadload_sensitivity.py --duration 10 --masses 2042.08 --rr 0.006
    python ev6_mass_roadload_sensitivity.py --duration 180
"""

import argparse
import copy
import tempfile
import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

from ev6_simulation_wheel_audit import simulate

ROOT = Path(__file__).resolve().parent
DEFAULT_MASSES = (1900.0, 1950.0, 2000.0, 2042.08, 2100.0, 2150.0)
DEFAULT_RR = (0.004, 0.006, 0.008, 0.010)
BASELINE_MASS = 2042.08
BASELINE_RR = 0.006


def locate_body_mass(config):
    """Require an unambiguous mass parameter whose immediate parent is 'body'."""
    matches = []

    def walk(node, path=()):
        if isinstance(node, dict):
            for key, value in node.items():
                next_path = path + (key,)
                if str(key).lower() == 'mass' and len(path) > 0 and str(path[-1]).lower() == 'body':
                    matches.append(next_path)
                walk(value, next_path)
        elif isinstance(node, list):
            for i, value in enumerate(node):
                walk(value, path + (i,))

    walk(config)
    if len(matches) != 1:
        raise ValueError(
            f"Expected exactly one YAML field called body.mass; found {matches}. "
            "Inspect your YAML structure before running the sweep."
        )
    return matches[0]


def replace_at_path(config, path, value):
    node = config
    for key in path[:-1]:
        node = node[key]
    node[path[-1]] = float(value)


def evaluate(run, mass, rr, duration, hz, yaml_path, output_dir):
    dataset = ROOT / 'results' / 'ev6_data' / f'ev6_run_{run}_100Hz.csv'
    if not dataset.is_file():
        raise FileNotFoundError(f'Missing input CSV: {dataset}')

    result = simulate(
        dataset=dataset,
        config=yaml_path,
        duration=duration,
        frequency=hz,
        c_rr=rr,
        tag=f'sensitivity_run{run}_m{mass:g}_rr{rr:g}',
        verbose=False,
    )
    observed = np.asarray(result.reference_speed_mps, dtype=float)
    simulated = np.asarray(result.simulated_speed_mps, dtype=float)
    if observed.shape != simulated.shape or observed.size == 0:
        raise ValueError('Simulation/reference speed arrays do not align')

    speed_error = simulated - observed
    metrics = {
        'run': run,
        'mass_kg': mass,
        'c_rr': rr,
        'duration_requested_s': duration,
        'frequency_hz': hz,
        'speed_rmse_mps': float(np.sqrt(np.mean(speed_error ** 2))),
        'speed_bias_mps': float(np.mean(speed_error)),
        'speed_mae_mps': float(np.mean(np.abs(speed_error))),
    }

    wheel_measured = np.asarray(result.measured_wheel_rpm, dtype=float)
    wheel_sim = np.asarray(result.simulated_wheel_rpm, dtype=float)
    if wheel_measured.shape == wheel_sim.shape and wheel_measured.size:
        wheel_error = wheel_sim - wheel_measured
        metrics['wheel_rmse_rpm'] = float(np.sqrt(np.mean(wheel_error ** 2)))
    else:
        metrics['wheel_rmse_rpm'] = float('nan')
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--yaml', default='ev6_inertia_test_1p5.yaml')
    parser.add_argument('--duration', type=float, default=180.0)
    parser.add_argument('--frequency', type=int, default=1000)
    parser.add_argument('--masses', nargs='+', type=float, default=list(DEFAULT_MASSES))
    parser.add_argument('--rr', nargs='+', type=float, default=list(DEFAULT_RR))
    parser.add_argument('--output-dir', default='results/ev6_validation/mass_roadload_sweep')
    parser.add_argument('--skip-run004', action='store_true', help='Do not compare best and baseline on run 004')
    args = parser.parse_args()

    if args.duration <= 0 or args.frequency <= 0:
        parser.error('--duration and --frequency must be positive')
    if any(m <= 0 for m in args.masses) or any(r < 0 for r in args.rr):
        parser.error('Mass must be positive and rolling resistance nonnegative')
    masses = list(dict.fromkeys(args.masses))
    rr_values = list(dict.fromkeys(args.rr))

    source_yaml = ROOT / args.yaml
    if not source_yaml.is_file():
        raise FileNotFoundError(f'Missing input YAML: {source_yaml}')
    with source_yaml.open('r', encoding='utf-8') as fh:
        source_config = yaml.safe_load(fh)
    mass_path = locate_body_mass(source_config)
    original = source_config
    for key in mass_path:
        original = original[key]
    print(f'Mass YAML path: {".".join(map(str, mass_path))}; current value: {original}')

    output_dir = ROOT / args.output_dir
    output_dir.mkdir(parents=True, exist_ok=True)
    results = []
    n = len(masses) * len(rr_values)
    started = time.perf_counter()
    try:
        with tempfile.TemporaryDirectory(prefix='_ev6_sensitivity_', dir=ROOT) as tmp:
            tmpdir = Path(tmp)
            for j, mass in enumerate(masses):
                candidate = copy.deepcopy(source_config)
                replace_at_path(candidate, mass_path, mass)
                candidate_path = tmpdir / f'ev6_mass_{j}.yaml'
                with candidate_path.open('w', encoding='utf-8') as fh:
                    yaml.safe_dump(candidate, fh, sort_keys=False)

                for rr in rr_values:
                    print(f'[{len(results)+1}/{n}] Run 003: mass={mass:g} kg, c_rr={rr:.4f}', flush=True)
                    row = evaluate('003', mass, rr, args.duration, args.frequency,
                                   candidate_path, output_dir)
                    results.append(row)
                    print(f'    speed RMSE={row["speed_rmse_mps"]:.6f} m/s, '
                          f'bias={row["speed_bias_mps"]:+.6f} m/s, '
                          f'wheel RMSE={row["wheel_rmse_rpm"]:.5f} rpm', flush=True)

            df = pd.DataFrame(results).sort_values('speed_rmse_mps')
            out_csv = output_dir / 'run003_mass_roadload_sweep.csv'
            df.to_csv(out_csv, index=False)
            print('\nRun 003 top combinations (exploratory, not physically identified):')
            print(df[['mass_kg', 'c_rr', 'speed_rmse_mps', 'speed_bias_mps',
                      'wheel_rmse_rpm']].head(10).to_string(index=False))
            print(f'Saved: {out_csv}')

            heatmap = (df.pivot(index='mass_kg', columns='c_rr', values='speed_rmse_mps')
                       .reindex(index=masses, columns=rr_values))
            fig, ax = plt.subplots(figsize=(9, 5))
            im = ax.imshow(heatmap.to_numpy(), aspect='auto', origin='lower')
            ax.set_xticks(range(len(rr_values)), labels=[f'{v:.3f}' for v in rr_values])
            ax.set_yticks(range(len(masses)), labels=[f'{v:g}' for v in masses])
            ax.set_xlabel('External effective rolling-resistance coefficient')
            ax.set_ylabel('Vehicle body mass (kg)')
            ax.set_title(f'Run 003 speed RMSE, first {args.duration:g} seconds (m/s)')
            fig.colorbar(im, ax=ax, label='Speed RMSE (m/s)')
            fig.tight_layout()
            heatmap_file = output_dir / 'run003_speed_rmse_heatmap.png'
            fig.savefig(heatmap_file, dpi=160)
            plt.close(fig)
            print(f'Saved: {heatmap_file}')

            if not args.skip_run004:
                best = df.iloc[0]
                comparisons = [('baseline', BASELINE_MASS, BASELINE_RR),
                               ('best_run003_rmse', float(best['mass_kg']), float(best['c_rr']))]
                validated = []
                for label, mass, rr in comparisons:
                    candidate = copy.deepcopy(source_config)
                    replace_at_path(candidate, mass_path, mass)
                    candidate_path = tmpdir / f'ev6_validation_{label}.yaml'
                    with candidate_path.open('w', encoding='utf-8') as fh:
                        yaml.safe_dump(candidate, fh, sort_keys=False)
                    print(f'Run 004 comparison: {label} (mass={mass:g}, c_rr={rr:g})', flush=True)
                    row = evaluate('004', mass, rr, args.duration,
                                   args.frequency, candidate_path, output_dir)
                    row['configuration'] = label
                    validated.append(row)
                validation_df = pd.DataFrame(validated)
                validation_file = output_dir / 'run004_fixed_comparison.csv'
                validation_df.to_csv(validation_file, index=False)
                print('\nRun 004 comparison (not an untouched holdout):')
                print(validation_df[['configuration', 'mass_kg', 'c_rr',
                                     'speed_rmse_mps', 'speed_bias_mps',
                                     'wheel_rmse_rpm']].to_string(index=False))
                print(f'Saved: {validation_file}')
    finally:
        print(f'Elapsed wall time: {(time.perf_counter() - started)/60:.2f} min')
        print('Original YAML and ROADVIEW source were not edited.')


if __name__ == '__main__':
    main()
