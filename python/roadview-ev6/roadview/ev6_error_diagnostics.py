"""Analyze already-saved EV6/ROADVIEW simulation outputs without rerunning physics.

Run from the ROADVIEW repository root, e.g.:
  python ev6_error_diagnostics.py --directory results/ev6_validation --duration 180

Creates a CSV of windowed speed errors and a text summary of restart transients.
The analysis is retrospective and does not modify calibration parameters.
"""
from __future__ import annotations
import argparse
import csv
from pathlib import Path

import numpy as np

WINDOWS = [
    (0.0, 20.0, "initial braking/stop"),
    (20.0, 50.0, "first stationary interval"),
    (50.0, 90.0, "first restart/driving"),
    (90.0, 115.0, "second restart/braking"),
    (115.0, 145.0, "intermediate driving"),
    (145.0, 180.0, "third restart/late driving"),
]


def metrics(error: np.ndarray) -> dict:
    if error.size == 0:
        return dict(samples=0, rmse_mps=float("nan"), mae_mps=float("nan"),
                    bias_mps=float("nan"), max_abs_error_mps=float("nan"))
    return dict(samples=int(error.size),
                rmse_mps=float(np.sqrt(np.mean(error**2))),
                mae_mps=float(np.mean(np.abs(error))),
                bias_mps=float(np.mean(error)),
                max_abs_error_mps=float(np.max(np.abs(error))))


def restart_indices(t: np.ndarray, v: np.ndarray) -> list[int]:
    """Candidate restarts: observed speed crosses 0.3 m/s after a near-stop."""
    threshold, stopped = 0.3, 0.1
    crosses = np.where((v[1:] >= threshold) & (v[:-1] < threshold))[0] + 1
    found: list[int] = []
    for idx in crosses:
        past = (t >= t[idx] - 3.0) & (t <= t[idx] - 0.3)
        if np.any(past) and np.min(v[past]) < stopped:
            if not found or t[idx] - t[found[-1]] >= 5.0:
                found.append(int(idx))
    return found


def analyze_file(path: Path) -> list[dict]:
    with np.load(path, allow_pickle=False) as d:
        t = np.asarray(d["elapsed_s"], dtype=float)
        measured = np.asarray(d["reference_speed_mps"], dtype=float)
        simulated = np.asarray(d["simulated_speed_mps"], dtype=float)
    if not (len(t) == len(measured) == len(simulated)) or len(t) < 2:
        raise ValueError(f"Invalid time or speed array sizes in {path}")
    if not all(np.all(np.isfinite(x)) for x in (t, measured, simulated)):
        raise ValueError(f"Non-finite time or speeds in {path}")
    if np.any(np.diff(t) <= 0):
        raise ValueError(f"Non-increasing time values in {path}")
    err = simulated - measured
    out = []
    print(f"\n=== {path.name} ===")
    print("Full recording:", metrics(err))
    for a, b, label in WINDOWS:
        mask = (t >= a) & (t < b)
        if not np.any(mask):
            continue
        result = metrics(err[mask])
        out.append({"file": path.name, "window": label, "start_s": a,
                    "end_s": min(b, float(t[-1])), **result})
        print(f"{a:5.0f}-{min(b,t[-1]):5.0f} s  {label:28s} "
              f"RMSE={result['rmse_mps']:.4f}  bias={result['bias_mps']:+.4f} "
              f"max|error|={result['max_abs_error_mps']:.4f} m/s")
    moving = measured > 0.5
    if np.any(moving):
        print("Moving-only (measured > 0.5 m/s):", metrics(err[moving]))
    restart_times = restart_indices(t, measured)
    if not restart_times:
        print("No restarts detected with the current speed-threshold rule.")
    for idx in restart_times:
        t0 = t[idx]
        mask = (t >= t0 - 1.0) & (t <= t0 + 4.0)
        peak_local = np.flatnonzero(mask)[np.argmax(np.abs(err[mask]))]
        print(f"Restart near {t0:.2f}s: ±window RMSE={metrics(err[mask])['rmse_mps']:.4f} m/s, "
              f"peak error={err[peak_local]:+.4f} m/s at {t[peak_local]:.3f}s")
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--files", nargs="*", help="One or more explicit saved .npz result files")
    p.add_argument("--directory", default="results/ev6_validation", help="Directory containing result files")
    p.add_argument("--duration", type=int, default=180, help="Use filenames ending in this many seconds (default: 180)")
    p.add_argument("--output", default="results/ev6_validation/ev6_180s_window_diagnostics.csv")
    args = p.parse_args()
    paths = ([Path(x) for x in args.files] if args.files else
             sorted(Path(args.directory).glob(f"*_{args.duration}s.npz")))
    if not paths:
        p.error("No matching NPZ results. Check --directory or pass paths with --files.")
    rows = []
    for path in paths:
        if not path.is_file():
            p.error(f"File not found: {path}")
        rows.extend(analyze_file(path))
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["file", "window", "start_s", "end_s",
            "samples", "rmse_mps", "mae_mps", "bias_mps", "max_abs_error_mps"])
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nSaved window diagnostics: {out.resolve()}")


if __name__ == "__main__":
    main()
