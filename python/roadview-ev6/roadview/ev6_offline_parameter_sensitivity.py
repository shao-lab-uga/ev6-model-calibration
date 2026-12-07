"""First-order EV6 recorded-speed force-accounting sensitivity; NOT a ROADVIEW simulation.

Read 215–300-second measured-wheel audit CSVs from the existing repository.
All scenarios keep the reference measured speed, measured acceleration, and
logged baseline tire-force history fixed. The torque, mass, RR and aero effects
are conditional algebraic substitutions, not physically identified parameters.
"""
from pathlib import Path
import numpy as np
import pandas as pd

ROOT = Path('results/ev6_validation/high_speed/recorded_wheel_dynamics')
BASE_MASS_KG = 2042.08
BASE_CRR = 0.006
RHO_KG_M3 = 1.2
MEAN_RADIUS_M = float(np.mean([0.3596, 0.3595, 0.3596, 0.3596]))

SCENARIOS = [
    ('Reference_Cd0.28', .28, 2.25, .006, 2042.08, 1.00),
    ('Diagnostic_Cd0.36', .36, 2.25, .006, 2042.08, 1.00),
    ('Area_plus_0.25m2', .28, 2.50, .006, 2042.08, 1.00),
    ('Crr_minus_0.002', .28, 2.25, .004, 2042.08, 1.00),
    ('Crr_plus_0.002', .28, 2.25, .008, 2042.08, 1.00),
    ('Torque_plus_1pct', .28, 2.25, .006, 2042.08, 1.01),
    ('Torque_minus_1pct', .28, 2.25, .006, 2042.08, .99),
    ('Test_mass_plus_100kg', .28, 2.25, .006, 2142.08, 1.00),
]

rows = []
for run in ('001', '002'):
    path = ROOT / f'run{run}_cd0p36_recorded_wheel_audit.csv'
    if not path.is_file():
        raise FileNotFoundError(f'Missing {path}; run recorded-wheel audit first.')
    df = pd.read_csv(path)
    names = ['speed_recorded_mps', 'wheel_torque_raw_total_Nm',
             'tire_force_inferred_conditional_N', 'rr_correction_from_model_N_approx',
             'measured_accel_mps2']
    absent = sorted(set(names).difference(df.columns))
    if absent:
        raise ValueError(f'{path}: missing columns {absent}')
    v = df['speed_recorded_mps'].to_numpy(float)
    tq = df['wheel_torque_raw_total_Nm'].to_numpy(float)
    tire = df['tire_force_inferred_conditional_N'].to_numpy(float)
    rr_old = df['rr_correction_from_model_N_approx'].to_numpy(float)
    a = df['measured_accel_mps2'].to_numpy(float)
    for name, cd, area, crr, mass, torque_scale in SCENARIOS:
        rr_new = rr_old * (crr / BASE_CRR) * (mass / BASE_MASS_KG)
        tire_new = tire + rr_old - rr_new + (torque_scale - 1.) * tq / MEAN_RADIUS_M
        aero_new = .5 * RHO_KG_M3 * cd * area * v**2
        residual = tire_new - aero_new - mass * a
        rows.append(dict(run=run, scenario=name, cd=cd, area_m2=area,
                         crr=crr, mass_kg=mass, torque_scale=torque_scale,
                         mean_residual_N=float(np.mean(residual)),
                         rms_residual_N=float(np.sqrt(np.mean(residual**2))),
                         mean_aero_N=float(np.mean(aero_new)),
                         mean_rr_correction_N=float(np.mean(rr_new))))

out = pd.DataFrame(rows)
out['change_vs_Cd028_N'] = out['mean_residual_N'] - out.groupby('run')['mean_residual_N'].transform('first')
folder = Path('results/ev6_validation/high_speed/parameter_sensitivity')
folder.mkdir(parents=True, exist_ok=True)
file = folder / 'offline_force_accounting_sensitivity.csv'
out.to_csv(file, index=False)
print('\nFIRST-ORDER FORCE-ACCOUNTING SENSITIVITY — 215–300 s')
print('NOT a resimulation; simulated vehicle trajectories and tire states are held fixed.')
print(out[['run', 'scenario', 'mean_residual_N', 'change_vs_Cd028_N']].to_string(index=False, float_format='%.2f'))
print(f'\nSaved: {file}')
