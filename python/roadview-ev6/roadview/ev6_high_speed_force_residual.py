"""EV6 ROADVIEW: inspect longitudinal acceleration residuals at highway speeds.

Runs unchanged vehicle dynamics with temporary Cd configurations. No calibration.
Run from repository root:
  .\\.venv\\Scripts\\python.exe -m py_compile ev6_high_speed_force_residual.py
  .\\.venv\\Scripts\\python.exe ev6_high_speed_force_residual.py

Generated files: results/ev6_validation/high_speed/force_residual_*.csv
"""
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
import pandas as pd
import yaml
from scipy.ndimage import gaussian_filter1d

from ev6_simulation_wheel_audit import simulate

ROOT = Path(__file__).resolve().parent
BASE = ROOT / 'ev6_inertia_test_1p5.yaml'
OUT = ROOT / 'results' / 'ev6_validation' / 'high_speed'
RUNS = ('001', '002')
CD_VALUES = (0.28, 0.36)
HZ = 1000
DURATION = 330.0
C_RR = 0.006
SIGMA_S = 0.5


def describe(mask, group, run, cd, time, speed, error, acc_resid, torque, rpm_error):
    n = int(mask.sum())
    if n < 2 * HZ:
        return None
    return {
        'run': run,
        'cd': cd,
        'group': group,
        'duration_s': n / HZ,
        'mean_measured_speed_mps': float(speed[mask].mean()),
        'mean_torque_Nm': float(torque[mask].mean()),
        'mean_accel_residual_mps2': float(acc_resid[mask].mean()),
        'speed_rmse_mps': float(np.sqrt(np.mean(error[mask] ** 2))),
        'mean_speed_error_mps': float(error[mask].mean()),
        'wheel_rpm_rmse': float(np.sqrt(np.mean(rpm_error[mask, :] ** 2))),
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    with BASE.open('r', encoding='utf-8') as f:
        baseline = yaml.safe_load(f)
    if abs(baseline['aerodynamics']['air_drag_coefficient'] - 0.28) > 1e-8:
        raise ValueError('Original Cd is not 0.28; check baseline YAML first.')
    aero = baseline['aerodynamics']
    area = float(aero['front_area'])
    density = float(aero['air_density'])
    mass = float(baseline['body']['mass'])

    rows = []
    interval_rows = []
    for run in RUNS:
        csv = ROOT / 'results' / 'ev6_data' / f'ev6_run_{run}_100Hz.csv'
        for cd in CD_VALUES:
            modified = yaml.safe_load(yaml.safe_dump(baseline))
            modified['aerodynamics']['air_drag_coefficient'] = cd
            with NamedTemporaryFile(mode='w', suffix='.yaml', prefix='ev6_aero_tmp_',
                                    dir=ROOT, delete=False, encoding='utf-8') as f:
                yaml.safe_dump(modified, f)
                tmp_path = Path(f.name)
            try:
                print(f'Run {run}, Cd={cd:.2f}, 0-{DURATION:.0f} s ...', flush=True)
                result = simulate(dataset=csv, config=tmp_path, duration=DURATION,
                                  frequency=HZ, c_rr=C_RR, verbose=False)
            finally:
                tmp_path.unlink(missing_ok=True)

            t = np.asarray(result.elapsed_s, dtype=float)
            observed = np.asarray(result.reference_speed_mps, dtype=float)
            simulated = np.asarray(result.simulated_speed_mps, dtype=float)
            torque = (np.asarray(result.front_torque_Nm, dtype=float) +
                      np.asarray(result.rear_torque_Nm, dtype=float))
            wheel_error = (np.asarray(result.simulated_wheel_rpm, dtype=float) -
                           np.asarray(result.measured_wheel_rpm, dtype=float))
            if not (len(t) == len(observed) == len(simulated) == len(torque)
                    == wheel_error.shape[0]):
                raise ValueError('Simulation outputs have incompatible lengths')
            if t[-1] < 329.9 or not all(np.all(np.isfinite(arr))
                for arr in (t, observed, simulated, torque, wheel_error)):
                raise ValueError('Incomplete or non-finite simulation data')
            dt = float(np.median(np.diff(t)))
            if abs(dt - 1 / HZ) > 1e-5:
                raise ValueError('Unexpected integration frequency')

            error = simulated - observed
            # Derivative of smoothed error == acceleration difference after
            # equal smoothing of both measured and simulated speed signals.
            smooth_error = gaussian_filter1d(error, sigma=SIGMA_S / dt, mode='nearest')
            acc_resid = np.gradient(smooth_error, dt)
            core = (t >= 215.0) & (t < 300.0) & (observed >= 20.0)
            high = (t >= 206.0) & (t < 310.0) & (observed >= 20.0)
            masks = {'highway_ge20': high, 'core_215_300': core}
            for lo, hi in ((20, 22), (22, 24), (24, 26)):
                masks[f'core_{lo}_{hi}mps'] = core & (observed >= lo) & (observed < hi)
            for mode, selection in (
                ('positive_gt100Nm', torque > 100),
                ('near_zero_pm100Nm', np.abs(torque) <= 100),
                ('negative_ltminus100Nm', torque < -100),
            ):
                masks[f'core_{mode}'] = core & selection

            for label, mask in masks.items():
                row = describe(mask, label, run, cd, t, observed,
                               error, acc_resid, torque, wheel_error)
                if row is not None:
                    rows.append(row)

            # Contiguous highway interval only: endpoint differences are
            # meaningful; don't use this for disjoint speed/torque bins.
            idx = np.flatnonzero(high)
            if len(idx) > 1 and np.all(np.diff(idx) == 1):
                delta_v_error = float(error[idx[-1]] - error[idx[0]])
                window_s = float(t[idx[-1]] - t[idx[0]])
                interval_rows.append({
                    'run': run,
                    'cd': cd,
                    'start_s': float(t[idx[0]]),
                    'end_s': float(t[idx[-1]]),
                    'error_at_start_mps': float(error[idx[0]]),
                    'error_at_end_mps': float(error[idx[-1]]),
                    'error_change_mps': delta_v_error,
                    'mean_accel_residual_endpoint_mps2': delta_v_error / window_s,
                    'mean_accel_residual_smoothed_mps2': float(acc_resid[high].mean()),
                    'mean_measured_v_squared_m2ps2': float(np.mean(observed[high] ** 2)),
                    'aero_drag_force_on_measured_v_mean_N':
                        0.5 * density * area * cd * float(np.mean(observed[high] ** 2)),
                })
            else:
                print('Warning: high-speed mask not contiguous; skipping endpoint audit.')

    group_df = pd.DataFrame(rows)
    interval_df = pd.DataFrame(interval_rows)
    groups_file = OUT / 'force_residual_highway_groups.csv'
    interval_file = OUT / 'force_residual_highway_endpoints.csv'
    group_df.to_csv(groups_file, index=False)
    interval_df.to_csv(interval_file, index=False)

    print('\n=== CORE 215-300 s: acceleration residual by torque ===')
    chosen = group_df['group'].isin([
        'core_215_300', 'core_positive_gt100Nm',
        'core_near_zero_pm100Nm', 'core_negative_ltminus100Nm'])
    print(group_df.loc[chosen, ['run', 'cd', 'group', 'duration_s',
        'mean_measured_speed_mps', 'mean_accel_residual_mps2',
        'speed_rmse_mps', 'wheel_rpm_rmse']].to_string(index=False, float_format=lambda x: f'{x:.5f}'))

    print('\n=== CORE 215-300 s: acceleration residual by recorded speed ===')
    chosen = group_df['group'].str.startswith('core_2') & (group_df['group'] != 'core_215_300')
    print(group_df.loc[chosen, ['run', 'cd', 'group', 'duration_s',
        'mean_accel_residual_mps2']].to_string(index=False, float_format=lambda x: f'{x:.5f}'))

    print('\n=== HIGHWAY ENDPOINT CHECK ===')
    print(interval_df.to_string(index=False, float_format=lambda x: f'{x:.5f}'))
    print(f'\nMean additional conventional drag from delta Cd=0.08 at 23.5 m/s: '
          f'{0.5 * density * area * 0.08 * 23.5**2:.1f} N')
    print(f'Using assumed mass {mass:.2f} kg; this is NOT identified dyno road load.')
    print('Saved:', groups_file)
    print('Saved:', interval_file)


if __name__ == '__main__':
    main()
