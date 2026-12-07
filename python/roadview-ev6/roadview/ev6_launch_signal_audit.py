"""Compare EV6 measured vehicle speed, wheel-derived speed, and ROADVIEW launch timing.

Place alongside ev6_simulation.py in the ROADVIEW repository root.
Reads existing raw-data CSVs and 180-second simulation NPZ files (no re-simulation).
Produces printed crossing-time diagnostics, one CSV table, and interactive HTML plots.

Wheel-derived speed is R*omega, *not* a ground-truth chassis speed during slip.
Timing thresholds are operational diagnostics, not validated sensor clock delays.
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots

EVENT_CENTERS = (51.45, 99.50, 148.90)
THRESHOLDS = (0.10, 0.50)
RADII_M = np.array([0.3596, 0.3595, 0.3596, 0.3596])
WHEEL_COLS = ["wheel_speed_fl_rpm", "wheel_speed_rl_rpm",
              "wheel_speed_fr_rpm", "wheel_speed_rr_rpm"]


def rising_time(t: np.ndarray, signal: np.ndarray, center: float, threshold: float) -> float:
    """First smoothed crossing sustained for 0.12 s within the launch-local window."""
    selection = (t >= center - 2.0) & (t <= center + 4.0)
    tt, values = t[selection], signal[selection]
    if tt.size < 3:
        return float("nan")
    step = float(np.median(np.diff(tt)))
    kernel = np.ones(max(1, round(.04 / step)))
    kernel /= kernel.sum()
    smooth = np.convolve(values, kernel, mode="same")
    hold = max(1, round(.12 / step))
    qualifying = np.convolve((smooth >= threshold).astype(int),
                            np.ones(hold, dtype=int), mode="valid")
    possible = np.flatnonzero(qualifying == hold)
    return float(tt[possible[0]]) if possible.size else float("nan")


def fmt(value: float, digits: int = 3) -> str:
    return f"{value:.{digits}f}" if np.isfinite(value) else "n/a"


def analyze(run: str, data_dir: Path, result_dir: Path) -> list[dict]:
    csv = data_dir / f"ev6_run_{run}_100Hz.csv"
    npz = result_dir / f"run_{run}_100Hz_ev6_inertia_test_1p5_180s.npz"
    if not csv.is_file() or not npz.is_file():
        raise FileNotFoundError(f"Expected files:\n  {csv}\n  {npz}")
    df = pd.read_csv(csv, usecols=["time_s", "speed_mps", "torque_front_Nm",
                                   "torque_rear_Nm", *WHEEL_COLS])
    t = df["time_s"].to_numpy(dtype=float)
    t -= t[0]
    ego = df["speed_mps"].to_numpy(dtype=float)
    wheel_rpm = df[WHEEL_COLS].to_numpy(dtype=float)
    surface_speed = wheel_rpm * (np.pi / 30.0) * RADII_M
    wheel_mean = np.mean(surface_speed, axis=1)
    total_torque = (df["torque_front_Nm"].to_numpy(dtype=float)
                    + df["torque_rear_Nm"].to_numpy(dtype=float))
    with np.load(npz, allow_pickle=False) as f:
        ts = np.asarray(f["elapsed_s"], dtype=float)
        vs = np.asarray(f["simulated_speed_mps"], dtype=float)
    if not all(np.all(np.isfinite(a)) for a in (t, ego, wheel_mean, total_torque, ts, vs)):
        raise ValueError(f"Run {run}: missing or infinite source values")
    if np.any(np.diff(t) <= 0) or np.any(np.diff(ts) <= 0):
        raise ValueError(f"Run {run}: timestamps must increase strictly")

    figure = make_subplots(rows=3, cols=3,
                           subplot_titles=[f"Restart {i+1} ~{EVENT_CENTERS[i]} s: speed" for i in range(3)]
                           + [f"Restart {i+1}: speed differences" for i in range(3)]
                           + [f"Restart {i+1}: measured total torque" for i in range(3)],
                           shared_xaxes="columns", vertical_spacing=.10, horizontal_spacing=.06)
    rows = []
    print(f"\n=== Run {run}: measured wheel speed vs measured vehicle speed ===")
    for idx, center in enumerate(EVENT_CENTERS):
        print(f" Restart {idx+1} (~{center:.1f} s):")
        for threshold in THRESHOLDS:
            tm = rising_time(t, ego, center, threshold)
            tw = rising_time(t, wheel_mean, center, threshold)
            tsim = rising_time(ts, vs, center, threshold)
            row = {
                "run": run, "restart": idx+1, "speed_threshold_mps": threshold,
                "measured_vehicle_cross_s": tm,
                "measured_wheel_surface_cross_s": tw,
                "roadview_cross_s": tsim,
                "wheel_minus_vehicle_ms": (tw-tm)*1e3,
                "roadview_minus_vehicle_ms": (tsim-tm)*1e3,
                "roadview_minus_wheel_ms": (tsim-tw)*1e3,
                "measured_total_torque_100Nm_onset_s": rising_time(t,total_torque,center,100),
                "measured_total_torque_300Nm_onset_s": rising_time(t,total_torque,center,300),
            }
            rows.append(row)
            print(f"  {threshold:.1f} m/s: measured vehicle {fmt(tm)}s | "
                  f"wheel-derived {fmt(tw)}s | ROADVIEW {fmt(tsim)}s")
            print(f"    wheel vs vehicle {fmt(row['wheel_minus_vehicle_ms'],0)} ms; "
                  f"ROADVIEW vs wheel {fmt(row['roadview_minus_wheel_ms'],0)} ms")
        print(f"  Total input torque crosses 100 Nm at "
              f"{fmt(rows[-1]['measured_total_torque_100Nm_onset_s'])}s and 300 Nm at "
              f"{fmt(rows[-1]['measured_total_torque_300Nm_onset_s'])}s")
        sel = (t >= center-2) & (t <= center+2.5)
        sel_sim = (ts >= center-2) & (ts <= center+2.5)
        c = idx+1
        data_traces = [
            (t[sel],ego[sel],"Measured vehicle speed","#2563eb"),
            (t[sel],wheel_mean[sel],"Measured wheel-derived speed","#15977b"),
            (ts[sel_sim],vs[sel_sim],"ROADVIEW predicted speed","#f08725"),
        ]
        for x,y,label,color in data_traces:
            figure.add_trace(go.Scatter(x=x,y=y,name=label,mode="lines",
                                        legendgroup=label,showlegend=idx==0,
                                        line=dict(width=2,color=color)),row=1,col=c)
        sim_at_meas = np.interp(t[sel],ts,vs)
        for y,label,color in [(wheel_mean[sel]-ego[sel],"Wheel-derived minus vehicle","#15977b"),
                              (sim_at_meas-ego[sel],"ROADVIEW minus vehicle","#00a2d4")]:
            figure.add_trace(go.Scatter(x=t[sel],y=y,name=label,mode="lines",
                                        legendgroup=label,showlegend=idx==0,
                                        line=dict(width=1.5,color=color)),row=2,col=c)
        figure.add_trace(go.Scatter(x=t[sel],y=total_torque[sel],mode="lines",
                                    name="Recorded total axle torque",
                                    legendgroup="torque",showlegend=idx==0,
                                    line=dict(color="#9459bd",width=1.5)),row=3,col=c)
        figure.add_hline(y=0,opacity=.5,line_dash="dot",row=2,col=c)
        figure.update_xaxes(title_text="Elapsed time (s)",row=3,col=c)
    figure.update_yaxes(title_text="Speed (m/s)",row=1,col=1)
    figure.update_yaxes(title_text="Difference (m/s)",row=2,col=1)
    figure.update_yaxes(title_text="Torque (Nm)",row=3,col=1)
    figure.update_layout(template="plotly_white",height=940,width=1600,
                         title=f"EV6 run {run}: restart signals and ROADVIEW timing (wheel R*omega is not chassis speed)",
                         hovermode="x",legend=dict(orientation="h",y=1.07),margin=dict(t=130))
    html = result_dir / f"run_{run}_launch_signal_audit.html"
    figure.write_html(html,include_plotlyjs=True)
    print(" Interactive visualization:",html)
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-directory",type=Path,default=Path("results/ev6_data"))
    parser.add_argument("--result-directory",type=Path,default=Path("results/ev6_validation"))
    args = parser.parse_args()
    args.result_directory.mkdir(parents=True,exist_ok=True)
    records=[]
    for run in ("003","004"):
        records.extend(analyze(run,args.data_directory,args.result_directory))
    output=args.result_directory/"launch_signal_audit.csv"
    pd.DataFrame(records).to_csv(output,index=False)
    print("\nSaved audit table:",output)
    print("Caution: wheel R*omega may differ from true chassis speed during tire slip or dyno operation.")

if __name__ == "__main__":
    main()
