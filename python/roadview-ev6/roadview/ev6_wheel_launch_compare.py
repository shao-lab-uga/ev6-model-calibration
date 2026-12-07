"""Compare ROADVIEW vs EV6 measured wheel RPM at three 180-second restarts.

Use NPZ files produced by ev6_simulation_wheel_audit.py (not the original
EV6 simulator, which did not save simulated wheel speeds).

Examples:
    python ev6_wheel_launch_compare.py --files results/ev6_validation/wheel_audit_run003_180s.npz
    python ev6_wheel_launch_compare.py --files results/ev6_validation/wheel_audit_run003_180s.npz results/ev6_validation/wheel_audit_run004_180s.npz
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

ROOT = Path(__file__).resolve().parent
EVENT_CENTERS = (51.45, 99.5, 148.9)
WHEEL_ORDER = ("FL", "RL", "FR", "RR")


def smooth(x: np.ndarray, points: int) -> np.ndarray:
    if points <= 1:
        return x
    # Edge padding avoids creating artificial ramp-up at window edges.
    before = points // 2
    after = points - 1 - before
    return np.convolve(np.pad(x, (before, after), mode="edge"),
                       np.ones(points) / points, mode="valid")


def first_sustained_crossing(time: np.ndarray, value: np.ndarray,
                             threshold: float, lo: float, hi: float,
                             sample_period: float, duration: float = 0.08) -> float:
    start = int(np.searchsorted(time, lo))
    stop = int(np.searchsorted(time, hi))
    n = max(1, int(round(duration / sample_period)))
    # Skip brief pulses; require speed above threshold for >=80 ms.
    for i in range(start, max(start, stop - n)):
        if np.all(value[i:i + n] >= threshold):
            return float(time[i])
    return float("nan")


def analyze(file_path: Path, output_dir: Path, radius: float,
            centers: tuple[float, ...] = EVENT_CENTERS) -> None:
    if not file_path.is_file():
        raise FileNotFoundError(file_path)
    with np.load(file_path, allow_pickle=False) as z:
        required = ("elapsed_s", "measured_wheel_rpm", "simulated_wheel_rpm",
                    "reference_speed_mps", "simulated_speed_mps")
        missing = [name for name in required if name not in z.files]
        if missing:
            raise ValueError(
                f"{file_path.name} is missing {missing}. "
                "Generate it with ev6_simulation_wheel_audit.py first."
            )
        t = np.array(z["elapsed_s"], dtype=float, copy=True)
        measured = np.array(z["measured_wheel_rpm"], dtype=float, copy=True)
        simulated = np.array(z["simulated_wheel_rpm"], dtype=float, copy=True)
        v_measured = np.array(z["reference_speed_mps"], dtype=float, copy=True)
        v_simulated = np.array(z["simulated_speed_mps"], dtype=float, copy=True)

    if measured.shape != simulated.shape or measured.shape != (len(t), 4):
        raise ValueError(f"Unexpected wheel RPM shapes: {measured.shape}, {simulated.shape}")
    dt = float(np.median(np.diff(t)))
    n_smooth = max(1, int(round(0.05 / dt)))
    mean_m = np.mean(measured, axis=1)
    mean_s = np.mean(simulated, axis=1)
    equivalent_m = smooth(mean_m * np.pi / 30 * radius, n_smooth)
    equivalent_s = smooth(mean_s * np.pi / 30 * radius, n_smooth)
    err = simulated - measured

    print(f"\n=== {file_path.name} ===")
    print("Wheel order: FL, RL, FR, RR; RPM measured vs simulated")
    print("Whole-window wheel RPM RMSE:",
          ", ".join(f"{name}={np.sqrt(np.mean(err[:,i]**2)):.3f}"
                    for i,name in enumerate(WHEEL_ORDER)))
    print("Timing uses mean four-wheel equivalent speed with a ~50 ms smoothing window")
    print("and requires 80 ms continuously above threshold (NOT a sensor delay estimate).")

    fig = make_subplots(
        rows=3, cols=3,
        subplot_titles=tuple(
            f"Restart {j+1} (~{center:g} s): {row}"
            for row in ("front wheel RPM", "rear wheel RPM", "mean RPM error")
            for j, center in enumerate(centers)
        ),
        vertical_spacing=0.095, horizontal_spacing=0.055,
        shared_xaxes="columns",
    )

    for col, center in enumerate(centers, start=1):
        lo, hi = center - 2.0, center + 3.0
        mask = (t >= lo) & (t <= hi)
        if not np.any(mask):
            continue
        print(f" Restart {col} near {center:g} s:")
        for threshold in (0.1, 0.5):
            tm = first_sustained_crossing(t, equivalent_m, threshold, lo, hi, dt)
            ts = first_sustained_crossing(t, equivalent_s, threshold, lo, hi, dt)
            if np.isfinite(tm) and np.isfinite(ts):
                print(f"   mean wheel-derived {threshold:.1f} m/s: "
                      f"measured={tm:.3f}s simulated={ts:.3f}s "
                      f"delta={1000*(ts-tm):+.0f} ms")
            else:
                print(f"   mean wheel-derived {threshold:.1f} m/s: threshold not crossed")
        mask_moving = mask & (v_measured > 0.5)
        if np.any(mask_moving):
            speed_rmse = np.sqrt(np.mean((v_simulated[mask_moving] - v_measured[mask_moving])**2))
            print(f"   chassis-speed RMSE while moving in window: {speed_rmse:.4f} m/s")

        front_m = measured[:, [0, 2]].mean(axis=1)
        front_s = simulated[:, [0, 2]].mean(axis=1)
        rear_m = measured[:, [1, 3]].mean(axis=1)
        rear_s = simulated[:, [1, 3]].mean(axis=1)
        for row, (observed, modeled) in enumerate(((front_m,front_s), (rear_m,rear_s)), start=1):
            fig.add_trace(go.Scatter(x=t[mask], y=observed[mask], name="Measured wheel RPM",
                                     legendgroup="measured", showlegend=(row == 1 and col == 1),
                                     mode="lines", line=dict(color="#2563eb", width=2)), row=row,col=col)
            fig.add_trace(go.Scatter(x=t[mask], y=modeled[mask], name="ROADVIEW wheel RPM",
                                     legendgroup="simulated", showlegend=(row == 1 and col == 1),
                                     mode="lines", line=dict(color="#ea580c", width=2)), row=row,col=col)
        mean_error = np.mean(err,axis=1)
        fig.add_trace(go.Scatter(x=t[mask], y=mean_error[mask], name="Simulated − measured RPM",
                                 mode="lines", line=dict(color="#0891b2", width=1.7),
                                 showlegend=(col == 1)), row=3,col=col)
        fig.add_hline(y=0, line_dash="dot", line_color="gray", row=3,col=col)
        fig.update_xaxes(title_text="Time (s)", row=3,col=col)
        for r in (1, 2):
            fig.update_yaxes(title_text="RPM" if col == 1 else "", row=r,col=col)
        fig.update_yaxes(title_text="RPM error" if col == 1 else "", row=3,col=col)

    fig.update_layout(
        title=f"EV6 vs ROADVIEW: wheel RPM around launches — {file_path.stem}",
        height=1000, width=1600, template="plotly_white", hovermode="x unified",
        legend=dict(orientation="h", y=1.05),
    )
    output_dir.mkdir(parents=True,exist_ok=True)
    saved = output_dir / f"{file_path.stem}_wheel_launch_comparison.html"
    fig.write_html(str(saved), include_plotlyjs=True)
    print("Saved interactive wheel-RPM comparison:", saved)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--files",nargs="+",required=True,
                        help="Wheel-audit NPZ files, one or more")
    parser.add_argument("--output-dir",default="results/ev6_validation")
    parser.add_argument("--radius",type=float,default=0.3596,
                        help="Approximate effective radius (m), used only for threshold comparison")
    args = parser.parse_args()
    output_dir = ROOT / args.output_dir
    for filename in args.files:
        path = Path(filename)
        if not path.is_absolute():
            path = ROOT / path
        analyze(path, output_dir, args.radius)

if __name__ == "__main__":
    main()
