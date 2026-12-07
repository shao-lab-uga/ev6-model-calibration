"""Compare saved equal-split and direct-four-corner EV6 ROADVIEW experiments.

Place alongside ev6_simulation.py; run after both new four-torque simulations.
Uses saved .npz recordings; does not rerun vehicle dynamics.
"""
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / 'results' / 'ev6_validation'
WINDOWS = [('Restart 1 (50-54 s)', 50.,54.),
           ('Restart 2 (98-102 s)', 98.,102.),
           ('Restart 3 (147-152 s)',147.,152.),
           ('Late driving (145-180 s)',145.,180.),
           ('Full 180 s',0.,180.)]

def rmse(e):
    return float(np.sqrt(np.mean(np.square(e))))

def load(filename):
    path = OUTPUT / filename
    if not path.exists():
        raise FileNotFoundError(f'Missing {path}; run corresponding simulation first')
    with np.load(path) as z:
        return {key: z[key].copy() for key in (
            'elapsed_s','reference_speed_mps','simulated_speed_mps',
            'measured_wheel_rpm','simulated_wheel_rpm')}

for run in ('003','004'):
    equal = load(f'wheel_audit_run{run}_180s.npz')
    corner = load(f'four_torque_run{run}_180s.npz')
    t = equal['elapsed_s']
    if not np.array_equal(t,corner['elapsed_s']):
        raise ValueError(f'Run {run}: unequal time grids; cannot compare')
    if not np.allclose(equal['reference_speed_mps'],corner['reference_speed_mps']):
        raise ValueError(f'Run {run}: unequal reference speeds')
    speed_e = {name: z['simulated_speed_mps'] - z['reference_speed_mps']
               for name,z in [('equal',equal),('corner',corner)]}
    rpm_e = {name: z['simulated_wheel_rpm'] - z['measured_wheel_rpm']
             for name,z in [('equal',equal),('corner',corner)]}
    print(f'\n========== RUN {run}: EQUAL SPLIT vs FOUR CORNERS ==========')
    for label,start,end in WINDOWS:
        mask = (t >= start) & (t < end)
        if not mask.any(): continue
        old_rpm,new_rpm = rmse(rpm_e['equal'][mask]),rmse(rpm_e['corner'][mask])
        old_speed,new_speed=rmse(speed_e['equal'][mask]),rmse(speed_e['corner'][mask])
        print(f'{label}:\n'
              f'  Wheel RMSE: {old_rpm:.4f} -> {new_rpm:.4f} RPM '
              f'({100*(new_rpm/old_rpm-1):+.2f}%)\n'
              f'  Speed RMSE: {old_speed:.4f} -> {new_speed:.4f} m/s')
    mask = t < 180.
    print('Per-wheel RMSE over 180 seconds, order FL RL FR RR:')
    for j,wheel in enumerate(('FL','RL','FR','RR')):
        print(f'  {wheel}: {rmse(rpm_e["equal"][mask,j]):.4f} -> '
              f'{rmse(rpm_e["corner"][mask,j]):.4f} RPM')
