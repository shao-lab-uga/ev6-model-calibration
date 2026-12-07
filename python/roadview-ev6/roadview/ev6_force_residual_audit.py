r"""EV6 / ROADVIEW longitudinal acceleration-residual diagnostic.

Reuses the existing ev6_simulation_wheel_audit.simulate() with unchanged
YAML, torque allocation, resistance formula, and wheel/body update order.

Run from the ROADVIEW repository root (VS Code PowerShell):
    .\.venv\Scripts\python.exe -m py_compile ev6_force_residual_audit.py
    .\.venv\Scripts\python.exe ev6_force_residual_audit.py --duration 20 --runs 003
    .\.venv\Scripts\python.exe ev6_force_residual_audit.py --duration 180

Produces, for each run, a phase table, speed-by-torque table, a 150-180 s
five-second cross-check, and one diagnostic figure.

NOTE: 'force-equivalent' = assumed mass * (simulated acceleration minus
recorded acceleration). It is NOT an independently measured missing force.
"""
from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.ndimage import gaussian_filter1d

from ev6_simulation_wheel_audit import simulate

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'ev6_validation' / 'force_residual'

SPEED_BINS = (0.5, 2.0, 5.0, 8.0, float('inf'))
SPEED_LABELS = ('0.5-2', '2-5', '5-8', '8+')


def summarize(t, err_v, err_a, torque, selected, mass, label):
    n = int(np.count_nonzero(selected))
    if n == 0:
        return None
    dv = err_v[selected]
    da = err_a[selected]
    return {
        'segment': label,
        'duration_selected_s': round(float(n * np.median(np.diff(t))), 2),
        'mean_torque_Nm': float(np.mean(torque[selected])),
        'speed_error_bias_mps': float(np.mean(dv)),
        'speed_error_rmse_mps': float(np.sqrt(np.mean(dv**2))),
        'mean_accel_residual_mps2': float(np.mean(da)),
        'mean_force_equivalent_N': float(mass * np.mean(da)),
        'accel_residual_rms_mps2': float(np.sqrt(np.mean(da**2))),
    }


def investigate(run, duration, hz, c_rr, sigma_s):
    print(f'\n===== RUN {run} | {duration:g} seconds =====')
    result = simulate(
        dataset=f'results/ev6_data/ev6_run_{run}_100Hz.csv',
        config='ev6_inertia_test_1p5.yaml',
        duration=duration,
        frequency=hz,
        c_rr=c_rr,
        verbose=False,
    )
    t = np.asarray(result.elapsed_s, dtype=float)
    v_obs = np.asarray(result.reference_speed_mps, dtype=float)
    v_sim = np.asarray(result.simulated_speed_mps, dtype=float)
    torque = (np.asarray(result.front_torque_Nm, dtype=float)
              + np.asarray(result.rear_torque_Nm, dtype=float))
    if not (len(t) == len(v_obs) == len(v_sim) == len(torque)):
        raise ValueError('Simulation arrays have different lengths.')
    if len(t) < 10 or not np.all(np.diff(t) > 0):
        raise ValueError('Expected a positive, uniform simulation time grid.')
    if not all(np.all(np.isfinite(x)) for x in (t, v_obs, v_sim, torque)):
        raise ValueError('Nonfinite values found in simulation data.')
    dt = float(np.median(np.diff(t)))
    sigma_samples = sigma_s / dt
    # Apply exactly the same smoothing to both speed signals to make their
    # *difference in acceleration* less sensitive to measurement quantization.
    obs_smooth = gaussian_filter1d(v_obs, sigma=sigma_samples, mode='nearest')
    sim_smooth = gaussian_filter1d(v_sim, sigma=sigma_samples, mode='nearest')
    accel_obs = np.gradient(obs_smooth, t)
    accel_sim = np.gradient(sim_smooth, t)
    err_v = v_sim - v_obs
    err_a = accel_sim - accel_obs

    mass = float(result.meta['mass_kg'])
    moving = (v_obs >= 0.5)
    interior = (t >= 3*sigma_s) & (t <= t[-1]-3*sigma_s)
    valid = moving & interior
    modes = {
        'positive torque >100 Nm': torque > 100,
        'near-zero torque ±100 Nm': np.abs(torque) <= 100,
        'negative torque <-100 Nm': torque < -100,
    }
    phase_rows = []
    speed_rows = []
    for mode, mode_mask in modes.items():
        row = summarize(t, err_v, err_a, torque, valid & mode_mask, mass, mode)
        if row:
            phase_rows.append(row)
        for k, speed_label in enumerate(SPEED_LABELS):
            speed_mask = ((v_obs >= SPEED_BINS[k])
                          & (v_obs < SPEED_BINS[k+1]))
            row = summarize(t, err_v, err_a, torque,
                            valid & mode_mask & speed_mask,
                            mass, mode)
            if row:
                row['speed_bin_mps'] = speed_label
                speed_rows.append(row)

    phase_df = pd.DataFrame(phase_rows)
    speed_df = pd.DataFrame(speed_rows)
    late_df = pd.DataFrame([row for mode, mode_mask in modes.items()
        if (row := summarize(t, err_v, err_a, torque,
            valid & (t >= 155.0) & (t <= 180.0) & mode_mask, mass, mode))])
    OUT.mkdir(parents=True, exist_ok=True)
    phase_csv = OUT / f'run{run}_torque_mode_residuals.csv'
    speed_csv = OUT / f'run{run}_speed_by_torque_residuals.csv'
    phase_df.to_csv(phase_csv, index=False)
    speed_df.to_csv(speed_csv, index=False)
    late_csv = OUT / f'run{run}_late_155_180_torque_residuals.csv'
    if len(late_df):
        late_df.to_csv(late_csv, index=False)

    print('\nAcceleration residual by signed torque (speed >= 0.5 m/s):')
    print(phase_df[[
        'segment', 'duration_selected_s', 'mean_accel_residual_mps2',
        'mean_force_equivalent_N', 'speed_error_rmse_mps',
    ]].to_string(index=False, float_format=lambda x: f'{x:.5f}'))
    print('\nAcceleration residual by speed and signed torque:')
    if len(speed_df):
        print(speed_df[[
            'segment', 'speed_bin_mps', 'duration_selected_s',
            'mean_accel_residual_mps2', 'mean_force_equivalent_N',
        ]].to_string(index=False, float_format=lambda x: f'{x:.5f}'))
    else:
        print('No qualifying samples for this duration.')

    if len(late_df):
        print('\nLate 155-180 s acceleration residual by signed torque:')
        print(late_df[[
            'segment', 'duration_selected_s', 'mean_accel_residual_mps2',
            'mean_force_equivalent_N', 'speed_error_rmse_mps',
        ]].to_string(index=False, float_format=lambda x: f'{x:.5f}'))

    # Independent integral check against the earlier five-second audit:
    # delta(v_sim-v_measured) must match the exact endpoint error difference.
    if t[-1] >= 179.99:
        print('\nLate-segment error changes (unsmoothed endpoint values):')
        for start in range(150, 180, 5):
            i0 = int(np.argmin(np.abs(t - start)))
            i1 = int(np.argmin(np.abs(t - (start+5))))
            print(f'  {start}-{start+5}s: {err_v[i1]-err_v[i0]:+.5f} m/s')

    fig, axes = plt.subplots(3, 1, figsize=(11, 10))
    stride = max(1, int(round(0.02 / dt)))
    axes[0].plot(t[::stride], err_v[::stride], linewidth=1)
    axes[0].axhline(0, color='gray', linewidth=0.7)
    axes[0].set_ylabel('Speed error (m/s)')
    axes[0].set_title(f'EV6 Run {run} — longitudinal residual diagnostics')
    axes[1].plot(t[::stride], err_a[::stride], linewidth=1)
    axes[1].axhline(0, color='gray', linewidth=0.7)
    axes[1].set_ylabel('Accel. residual (m/s²)')
    axes[2].plot(t[::stride], torque[::stride], linewidth=1)
    axes[2].axhline(0, color='gray', linewidth=0.7)
    axes[2].axhline(100, color='gray', linestyle='--', linewidth=0.7)
    axes[2].axhline(-100, color='gray', linestyle='--', linewidth=0.7)
    axes[2].set_ylabel('Total measured torque (Nm)')
    axes[2].set_xlabel('Elapsed time (s)')
    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.set_xlim(0, float(t[-1]))
    fig.tight_layout()
    fig_path = OUT / f'run{run}_force_residual_diagnostic.png'
    fig.savefig(fig_path, dpi=150)
    plt.close(fig)
    print(f'\nSaved:\n  {phase_csv}\n  {speed_csv}\n  {fig_path}')
    if len(late_df):
        print(f'  {late_csv}')
    return phase_df, speed_df


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', nargs='+', choices=('003','004'), default=['003','004'])
    parser.add_argument('--duration', type=float, default=180.0)
    parser.add_argument('--frequency', type=int, default=1000)
    parser.add_argument('--c-rr', type=float, default=0.006)
    parser.add_argument('--smooth-sigma', type=float, default=0.25,
                        help='Gaussian speed smoothing standard deviation, seconds')
    args = parser.parse_args()
    if args.duration <= 0 or args.frequency <= 0 or args.smooth_sigma <= 0:
        parser.error('duration, frequency, and smooth-sigma must be positive')
    for run in args.runs:
        investigate(run, args.duration, args.frequency, args.c_rr, args.smooth_sigma)
    print('\nInterpretation: force-equivalent is a diagnostic mass times acceleration')
    print('difference, not proof of unmodeled road load or physical torque location.')
    print('Torque bins are defined by signed measured torque, not brake-pedal state.')


if __name__ == '__main__':
    main()
