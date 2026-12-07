"""Inspect EV6 ROADVIEW launch timing around ~51, ~99 and ~149 s.

Reads the existing ev6_simulation.py NPZ output; no ROADVIEW rerun required.
Uses sustained 0.10 and 0.50 m/s crossings as diagnostics (not sensor ground truth).
Saves a CSV report and interactive, self-contained HTML plot for each run.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots

EVENT_CENTERS = (51.45, 99.5, 148.9)
THRESHOLDS_MPS = (0.1, 0.5)
BEFORE_S, AFTER_S = 2.0, 4.0
SMOOTH_S = 0.04  # short smoothing window for finding thresholds only
HOLD_S = 0.12    # require sustained motion to avoid identifying jitter as launch


def rising_time(t: np.ndarray, raw: np.ndarray, center: float, threshold: float) -> float:
    """Earliest sustained above-threshold sample within a restart-local window."""
    mask = (t >= center - BEFORE_S) & (t <= center + AFTER_S)
    tt = t[mask]
    x = raw[mask]
    if tt.size < 3:
        return float('nan')
    dt = float(np.median(np.diff(tt)))
    smooth_n = max(1, round(SMOOTH_S / dt))
    hold_n = max(1, round(HOLD_S / dt))
    kernel = np.ones(smooth_n, dtype=float) / smooth_n
    smooth = np.convolve(x, kernel, mode='same')
    above = np.asarray(smooth >= threshold, dtype=int)
    consecutive = np.convolve(above, np.ones(hold_n, dtype=int), mode='valid')
    starts = np.flatnonzero(consecutive == hold_n)
    return float(tt[starts[0]]) if starts.size else float('nan')


def fmt(x: float, unit: str = 's') -> str:
    return f'{x:.3f} {unit}' if np.isfinite(x) else 'not found'


def analyse_file(path: Path, outdir: Path) -> list[dict]:
    with np.load(path, allow_pickle=False) as data:
        required = ('elapsed_s', 'reference_speed_mps', 'simulated_speed_mps',
                    'front_torque_Nm', 'rear_torque_Nm')
        missing = [k for k in required if k not in data]
        if missing:
            raise ValueError(f'{path.name}: missing NPZ keys {missing}')
        t = np.asarray(data['elapsed_s'], dtype=float)
        ref = np.asarray(data['reference_speed_mps'], dtype=float)
        sim = np.asarray(data['simulated_speed_mps'], dtype=float)
        tq = np.asarray(data['front_torque_Nm'], dtype=float) + np.asarray(data['rear_torque_Nm'], dtype=float)

    if not all(len(x) == len(t) for x in (ref, sim, tq)):
        raise ValueError(f'{path.name}: mismatched array lengths')
    error = sim - ref
    run = '003' if 'run_003_' in path.stem else '004' if 'run_004_' in path.stem else path.stem
    rows = []
    titles = ([f'Launch {j + 1}: speed (m/s)' for j in range(3)] +
              [f'Launch {j + 1}: simulated − measured (m/s)' for j in range(3)] +
              [f'Launch {j + 1}: supplied axle torque (Nm)' for j in range(3)])
    fig = make_subplots(rows=3, cols=3, subplot_titles=titles, shared_xaxes='columns',
                        horizontal_spacing=0.055, vertical_spacing=0.10)
    print(f'\n=== RUN {run} | {path.name} ===')
    for j, center in enumerate(EVENT_CENTERS):
        column = j + 1
        local = (t >= center - BEFORE_S) & (t <= center + AFTER_S)
        if not np.any(local):
            print(f'  Restart {j + 1} near {center} s: not covered by this recording')
            continue
        first_meas = rising_time(t, ref, center, 0.1)
        first_sim = rising_time(t, sim, center, 0.1)
        m05 = rising_time(t, ref, center, 0.5)
        s05 = rising_time(t, sim, center, 0.5)
        lead_01 = 1000 * (first_sim - first_meas)
        lead_05 = 1000 * (s05 - m05)
        # Peak positive error near launch rather than the entire 6-s window.
        peak_mask = (t >= center - 0.8) & (t <= center + 1.2)
        peak_ids = np.flatnonzero(peak_mask)
        peak_id = peak_ids[int(np.argmax(error[peak_ids]))]
        t_peak, peak = float(t[peak_id]), float(error[peak_id])
        # 2-4 seconds after the launch: detects persistent offset vs brief transient.
        late_mask = (t >= center + 2.0) & (t <= center + 4.0)
        late_bias = float(np.mean(error[late_mask])) if np.any(late_mask) else float('nan')
        rows.append(dict(run=run, restart=j+1, approx_time_s=center,
                         measured_cross_0p1_s=first_meas, simulated_cross_0p1_s=first_sim,
                         simulated_minus_measured_0p1_ms=lead_01,
                         measured_cross_0p5_s=m05, simulated_cross_0p5_s=s05,
                         simulated_minus_measured_0p5_ms=lead_05,
                         peak_error_mps=peak, peak_error_time_s=t_peak,
                         mean_error_2to4s_after_mps=late_bias))
        print(f'  Restart {j+1} (~{center:.1f}s):')
        print(f'    crossing 0.1 m/s: measured {fmt(first_meas)}, simulated {fmt(first_sim)}, delta {fmt(lead_01,"ms")}')
        print(f'    crossing 0.5 m/s: measured {fmt(m05)}, simulated {fmt(s05)}, delta {fmt(lead_05,"ms")}')
        print(f'    peak +error: {peak:+.4f} m/s at {t_peak:.3f} s; mean error 2–4 s afterward: {late_bias:+.4f} m/s')
        xx = t[local]
        fig.add_trace(go.Scatter(x=xx, y=ref[local], name='Measured speed',
                                 legendgroup='measured', showlegend=j==0,
                                 mode='lines', line=dict(color='#286fe2', width=2)), row=1, col=column)
        fig.add_trace(go.Scatter(x=xx, y=sim[local], name='ROADVIEW speed',
                                 legendgroup='sim', showlegend=j==0,
                                 mode='lines', line=dict(color='#ec8a24', width=2)), row=1, col=column)
        fig.add_trace(go.Scatter(x=xx, y=error[local], name='Speed error',
                                 legendgroup='error', showlegend=j==0,
                                 mode='lines', line=dict(color='#00a6b9', width=1.5)), row=2, col=column)
        fig.add_trace(go.Scatter(x=xx, y=tq[local], name='Front + rear input torque',
                                 legendgroup='torque', showlegend=j==0,
                                 mode='lines', line=dict(color='#8159c6', width=1.5)), row=3, col=column)
        fig.add_hline(y=0, line_color='#888888', line_dash='dot', opacity=0.5, row=2, col=column)
        if np.isfinite(first_meas):
            fig.add_vline(x=first_meas, line_color='#286fe2', line_dash='dot', opacity=0.65, row=1, col=column)
        if np.isfinite(first_sim):
            fig.add_vline(x=first_sim, line_color='#ec8a24', line_dash='dot', opacity=0.65, row=1, col=column)
        fig.update_xaxes(title_text='Elapsed time (s)', row=3, col=column)
    fig.update_layout(title=f'EV6 run {run}: restart timing and residuals (0.1 m/s onset)',
                      template='plotly_white', height=980, width=1550,
                      hovermode='x', legend=dict(orientation='h', y=1.07), margin=dict(t=110))
    dest = outdir / f'run_{run}_restart_timing.html'
    fig.write_html(dest, include_plotlyjs=True)
    print('  Interactive graph:', dest)
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, default=Path('results/ev6_validation'))
    args = parser.parse_args()
    directory = args.directory
    files = [directory / f'run_{run}_100Hz_ev6_inertia_test_1p5_180s.npz' for run in ('003', '004')]
    if any(not p.is_file() for p in files):
        raise SystemExit('Missing NPZ output. Expected files:\n' + '\n'.join(str(p) for p in files))
    all_rows = []
    for path in files:
        all_rows.extend(analyse_file(path, directory))
    report_path = directory / 'restart_timing_diagnostics.csv'
    pd.DataFrame(all_rows).to_csv(report_path, index=False)
    print('\nSaved timing table:', report_path)
    print('Interpretation: negative simulated-minus-measured crossing time means the model moves first.')
    print('Threshold timing can be affected by smoothing and low-speed noise; it does not prove a sensor clock offset.')


if __name__ == '__main__':
    main()
