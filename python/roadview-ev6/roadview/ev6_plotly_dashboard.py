"""Interactive EV6 velocity/acceleration/torque dashboard from saved .npz runs.

Usage:
  python ev6_plotly_dashboard.py --files results/ev6_validation/*.npz

Note: Windows PowerShell does not always expand *.npz for native commands;
passing --directory results/ev6_validation is more reliable.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Sequence

import numpy as np


def build_dashboard(files: Sequence[str | Path], output: str | Path,
                    max_points: int = 4000) -> Path:
    from plotly.subplots import make_subplots
    import plotly.graph_objects as go
    if not files:
        raise ValueError("No .npz simulation result files provided")
    if max_points < 100:
        raise ValueError("max_points must be >= 100")

    fig = make_subplots(
        rows=4, cols=1, shared_xaxes=True,
        vertical_spacing=0.065,
        subplot_titles=(
            "EV6 dynamometer speed vs ROADVIEW predictions",
            "Speed error (simulated - measured)",
            "Longitudinal acceleration (measured from speed vs simulated)",
            "Measured front/rear axle torque input",
        ),
    )
    first = True
    for result_file in files:
        with np.load(result_file, allow_pickle=False) as data:
            t = data["elapsed_s"]
            step = max(1, int(np.ceil(len(t) / max_points)))
            x = t[::step]
            meta = json.loads(str(data["metadata_json"].item()))
            label = meta.get("tag", Path(result_file).stem)
            if first:
                fig.add_trace(go.Scatter(x=x, y=data["reference_speed_mps"][::step],
                                         mode="lines", name="EV6 measured",
                                         line=dict(color="#2563eb", width=3)), row=1, col=1)
                fig.add_trace(go.Scatter(x=x, y=data["reference_accel_mps2"][::step],
                                         mode="lines", name="EV6 accel (smoothed)",
                                         line=dict(color="#2563eb", dash="dot")), row=3, col=1)
                fig.add_trace(go.Scatter(x=x, y=data["front_torque_Nm"][::step],
                                         mode="lines", name="Front axle torque"), row=4, col=1)
                fig.add_trace(go.Scatter(x=x, y=data["rear_torque_Nm"][::step],
                                         mode="lines", name="Rear axle torque"), row=4, col=1)
                first = False
            fig.add_trace(go.Scatter(x=x, y=data["simulated_speed_mps"][::step],
                                     mode="lines", name=f"Speed: {label}"), row=1, col=1)
            fig.add_trace(go.Scatter(x=x, y=data["error_mps"][::step],
                                     mode="lines", name=f"Error: {label}"), row=2, col=1)
            fig.add_trace(go.Scatter(x=x, y=data["simulated_accel_mps2"][::step],
                                     mode="lines", name=f"Accel: {label}"), row=3, col=1)

    fig.add_hline(y=0, line_dash="dot", line_color="gray", row=2, col=1)
    fig.update_yaxes(title_text="Speed (m/s)", row=1, col=1)
    fig.update_yaxes(title_text="Error (m/s)", row=2, col=1)
    fig.update_yaxes(title_text="a (m/s²)", row=3, col=1)
    fig.update_yaxes(title_text="Torque (Nm)", row=4, col=1)
    fig.update_xaxes(title_text="Elapsed time (s)", row=4, col=1)
    fig.update_layout(
        title="EV6 / ROADVIEW torque-input dynamics comparison",
        height=1050, hovermode="x unified", template="plotly_white",
        legend=dict(orientation="h", y=-0.12),
        margin=dict(t=90, b=135, l=90, r=50),
    )
    output_path = Path(output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fig.write_html(str(output_path), include_plotlyjs=True, full_html=True)
    return output_path


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--files", nargs="*", default=[], help="Explicit .npz result filenames")
    p.add_argument("--directory", help="Use all .npz files in this folder")
    p.add_argument("--output", help="HTML destination")
    p.add_argument("--max-points", type=int, default=4000)
    args = p.parse_args()
    files = [Path(x) for x in args.files]
    if args.directory:
        files += sorted(Path(args.directory).glob("*.npz"))
    files = list(dict.fromkeys(files))
    if not files:
        p.error("Give --files result.npz or --directory results/ev6_validation")
    output = args.output or str(Path(files[0]).parent / "EV6_interactive_dashboard.html")
    saved = build_dashboard(files, output, max_points=args.max_points)
    print("Saved Plotly dashboard:", saved.resolve())
    print("Open it in Chrome or Edge; send the HTML file to your professor.")


if __name__ == "__main__":
    main()
