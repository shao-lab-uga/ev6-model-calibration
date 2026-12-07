"""Compare EV6 ROADVIEW acceleration residual at matched speed and torque,
separating early from late portions of both recordings.

Diagnostic only: original ROADVIEW YAML and physics are not modified.
"""
from pathlib import Path
import numpy as np
import pandas as pd
from scipy.ndimage import uniform_filter1d
from ev6_simulation_wheel_audit import simulate

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / 'results' / 'ev6_validation' / 'force_residual'
OUTPUT.mkdir(parents=True, exist_ok=True)
FREQUENCY = 1000
SMOOTH_SECONDS = 0.5


def analyze_run(run):
    csv_path = ROOT / 'results' / 'ev6_data' / f'ev6_run_{run}_100Hz.csv'
    result = simulate(
        dataset=csv_path,
        config=ROOT / 'ev6_inertia_test_1p5.yaml',
        duration=180,
        frequency=FREQUENCY,
        c_rr=0.006,
        verbose=False,
    )
    source = pd.read_csv(csv_path)
    time = np.arange(len(result.reference_speed_mps)) / FREQUENCY
    measured_speed = np.asarray(result.reference_speed_mps, dtype=float)
    simulated_speed = np.asarray(result.simulated_speed_mps, dtype=float)
    torque = np.interp(
        time,
        source['time_s'].to_numpy(dtype=float),
        source['torque_total_Nm'].to_numpy(dtype=float),
    )

    # A centered smoothing window suppresses derivative noise; unlike the earlier
    # force-residual audit, the absolute results may change with filter choice.
    error = simulated_speed - measured_speed
    filter_size = max(1, int(round(SMOOTH_SECONDS * FREQUENCY)))
    if filter_size % 2 == 0:
        filter_size += 1
    smooth_error = uniform_filter1d(error, size=filter_size, mode='nearest')
    accel_residual = np.gradient(smooth_error, 1.0 / FREQUENCY)

    speed_bands = [(2.0, 5.0, '2-5'), (5.0, 8.0, '5-8'), (8.0, np.inf, '8+')]
    time_periods = [(0.0, 150.0, 'early 0-150s'), (155.0, 180.0, 'late 155-180s')]
    torque_modes = [
        ('positive >100 Nm', torque > 100),
        ('near-zero +/-100 Nm', np.abs(torque) <= 100),
        ('negative <-100 Nm', torque < -100),
    ]

    rows = []
    for start, stop, period in time_periods:
        for lo, hi, speed_band in speed_bands:
            for mode, mode_mask in torque_modes:
                mask = (
                    (time >= start) & (time < stop)
                    & (measured_speed >= lo) & (measured_speed < hi)
                    & mode_mask & np.isfinite(accel_residual)
                )
                count = int(np.count_nonzero(mask))
                rows.append({
                    'run': run,
                    'period': period,
                    'speed_bin_mps': speed_band,
                    'torque_mode': mode,
                    'duration_s': round(count / FREQUENCY, 3),
                    'mean_accel_residual_mps2': (
                        float(np.mean(accel_residual[mask]))
                        if count else np.nan
                    ),
                })

    table = pd.DataFrame(rows)
    path = OUTPUT / f'run{run}_matched_speed_time_residual.csv'
    table.to_csv(path, index=False)

    # Require at least two seconds of eligible samples for interpretation.
    print(f'\n========== RUN {run}: >=2 s per group ==========')
    valid = table.loc[table['duration_s'] >= 2.0]
    if valid.empty:
        print('No sufficiently populated groups.')
    else:
        print(valid.to_string(index=False, float_format=lambda x: f'{x:.5f}'))
    print('Saved:', path)
    print('Caution: early and late intervals can still differ in drive-cycle conditions.')


for run_id in ('003', '004'):
    analyze_run(run_id)
