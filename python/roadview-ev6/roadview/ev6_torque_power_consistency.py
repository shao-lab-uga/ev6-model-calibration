#!/usr/bin/env python3
"""EV6 source-signal consistency: conditional wheel mechanical vs battery DC power.

Run from ROADVIEW repo root:
    python ev6_torque_power_consistency.py

Reads the original four MAT recordings at 100-Hz stride without editing them.
A plausible power ratio DOES NOT establish where ActTq signals are measured.
"""
from pathlib import Path
import csv
import h5py
import numpy as np

RAW = Path('data/ev6_raw')
if not RAW.exists():
    RAW = Path('.')
OUT = Path('results/ev6_validation/source_provenance/torque_power_consistency.csv')
DECIMATION = 10
NAMES = ['ActTqLF_Nm', 'ActTqLR_Nm', 'ActTqRF_Nm', 'ActTqRR_Nm',
         'ActSpLF_rpm', 'ActSpLR_rpm', 'ActSpRF_rpm', 'ActSpRR_rpm',
         'VEH_batVoltage', 'VEH_batCurrent', 'VEH_vEgo']


def read_mat(path):
    with h5py.File(path, 'r') as f:
        group = f[path.stem]
        names = []
        for ref in group['Y/Name'][:, 0]:
            node = f[ref]
            names.append(''.join(chr(int(c)) for c in node[()].ravel(order='F') if c).strip('<>'))
        index = {name: i for i, name in enumerate(names)}
        missing = set(NAMES) - set(index)
        if missing:
            raise ValueError(f'{path.name}: missing {sorted(missing)}')
        stride = slice(None, None, DECIMATION)
        time = np.asarray(group['X/Data'][stride, 0], dtype=np.float64)
        values = {name: np.asarray(f[group['Y/Data'][index[name], 0]][stride, 0],
                                   dtype=np.float64) for name in NAMES}
    return time, values


def metric(run, label, mask, wheel_power, battery_power, raw_torque, speed):
    mask &= np.isfinite(wheel_power) & np.isfinite(battery_power)
    count = int(mask.sum())
    if count == 0:
        return {'run': run, 'condition': label, 'samples_100Hz': count}
    wheel = wheel_power[mask]
    battery = battery_power[mask]
    ratio = wheel.mean() / battery.mean() if abs(battery.mean()) > 1e-9 else np.nan
    corr = float(np.corrcoef(wheel, battery)[0, 1]) if count > 1 else np.nan
    return {'run': run, 'condition': label, 'samples_100Hz': count,
            'mean_speed_mps': speed[mask].mean(),
            'mean_total_torque_Nm': raw_torque[mask].mean(),
            'mean_wheel_power_kW': wheel.mean(),
            'mean_battery_power_kW': battery.mean(),
            'ratio_of_mean_powers': ratio, 'power_correlation': corr}


def main():
    rows = []
    for run in ('001', '002', '003', '004'):
        path = RAW / f'standards_test_08142026_{run}.mat'
        if not path.exists():
            print(f'Skipping absent {path}')
            continue
        t, d = read_mat(path)
        wheels = ('LF', 'LR', 'RF', 'RR')
        torque = sum(d[f'ActTq{w}_Nm'] for w in wheels)
        p_wheel = sum(d[f'ActTq{w}_Nm'] * d[f'ActSp{w}_rpm'] * np.pi / 30.0 / 1000.0
                      for w in wheels)
        p_battery = d['VEH_batCurrent'] * d['VEH_batVoltage'] / 1000.0
        v = d['VEH_vEgo']
        rows.append(metric(run, 'traction_200Nm_speed_gt8',
                           (torque > 200) & (v > 8), p_wheel, p_battery, torque, v))
        if run in ('001', '002'):
            rows.append(metric(run, 'highway_215_300s_traction_100Nm',
                               (t >= 215) & (t < 300) & (torque > 100),
                               p_wheel, p_battery, torque, v))
    if not rows:
        raise FileNotFoundError(f'No EV6 MAT files under {RAW}')
    keys = ['run', 'condition', 'samples_100Hz', 'mean_speed_mps', 'mean_total_torque_Nm',
            'mean_wheel_power_kW', 'mean_battery_power_kW', 'ratio_of_mean_powers',
            'power_correlation']
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with OUT.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    print('\nRUN  CONDITION                           N       WHEEL_KW  BATT_KW  RATIO    CORR')
    for r in rows:
        print(f"{r['run']}  {r['condition']:<35} {r['samples_100Hz']:>6} "
              f"{r.get('mean_wheel_power_kW', np.nan):>9.3f} "
              f"{r.get('mean_battery_power_kW', np.nan):>8.3f} "
              f"{r.get('ratio_of_mean_powers', np.nan):>6.3f} "
              f"{r.get('power_correlation', np.nan):>7.4f}")
    print(f'\nSaved {OUT}')
    print('INTERPRETATION: Supports or challenges assumed wheel-side torque; NOT a sensor calibration.')
    print('The ratio is the ratio of mean signed powers; it is not a verified component efficiency.')


if __name__ == '__main__':
    main()
