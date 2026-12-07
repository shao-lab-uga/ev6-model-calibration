r"""Compare ROADVIEW aggregate tire force with force implied by recorded EV6 torque/RPM.

Read-only postprocessing: does NOT run ROADVIEW or change model/YAML.

IMPORTANT: inferred force is CONDITIONAL on ActTq signals being wheel-side torque;
assumed wheel rotational inertias and radii must also be appropriate.  The
rolling-resistance correction comes from the torque already subtracted in
ROADVIEW, so it is NOT an independently measured force.  Neither the computed
external-load residual nor any force value establishes dynamometer road load.

Run from the vehicle-dynamics repository root:
    .\.venv\Scripts\python.exe ev6_recorded_wheel_dynamics_audit.py

Optional:
    .\.venv\Scripts\python.exe ev6_recorded_wheel_dynamics_audit.py --runs 001 --cd 0.36
"""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.ndimage import gaussian_filter1d
import yaml

WHEEL_TORQUE_COLS = ["torque_fl_Nm", "torque_rl_Nm", "torque_fr_Nm", "torque_rr_Nm"]
WHEEL_RPM_COLS = ["wheel_speed_fl_rpm", "wheel_speed_rl_rpm", "wheel_speed_fr_rpm", "wheel_speed_rr_rpm"]
FORCE_REQUIRED = [
    "time_s", "wheel_fx_total_N", "aero_force_N", "torque_applied_total_Nm",
    "recorded_speed_mps", "speed_before_mps", "model_ax_mps2",
]


def require(df, names, path):
    missing = sorted(set(names) - set(df.columns))
    if missing:
        raise ValueError(f"{path}: missing columns {missing}")
    for name in names:
        if not np.isfinite(pd.to_numeric(df[name], errors="coerce").to_numpy()).all():
            raise ValueError(f"{path}: non-finite values in {name}")


def smooth_derivative(x, dt, sigma_s):
    sigma_samples = sigma_s / dt
    return np.gradient(gaussian_filter1d(x, sigma=sigma_samples), dt)


def analyze(run, cd, args, p):
    measured_path = args.data_dir / f"ev6_run_{run}_100Hz.csv"
    prefix = f"run{run}_cd{cd:.2f}".replace(".", "p")
    model_path = args.force_dir / f"{prefix}_force_balance_100Hz.csv"
    for path in (measured_path, model_path):
        if not path.is_file():
            print(f"SKIP: missing {path}")
            return []
    measured = pd.read_csv(measured_path)
    model = pd.read_csv(model_path)
    require(measured, ["time_s", "speed_mps", "torque_total_Nm"] + WHEEL_TORQUE_COLS + WHEEL_RPM_COLS, measured_path)
    require(model, FORCE_REQUIRED, model_path)
    t = measured.time_s.to_numpy(float)
    tm = model.time_s.to_numpy(float)
    if np.any(np.diff(t) <= 0) or np.any(np.diff(tm) <= 0):
        raise ValueError("Source timestamps must be strictly increasing")
    dt = float(np.median(np.diff(t)))
    if not np.allclose(np.diff(t), dt, rtol=0.1, atol=0.002):
        raise ValueError("Recorded times are not close to uniform; resample before differentiating")
    if args.end > min(float(t[-1]), float(tm[-1])) + 0.011:
        raise ValueError(f"Requested end {args.end} s exceeds available data")
    idx = (tm >= args.start) & (tm < args.end)
    if idx.sum() < 50:
        raise ValueError("Selected interval has too few samples")

    radius = np.asarray(p["tire"]["dynamic_radius"], float)
    inertia = np.asarray(p["tire"]["inertia"], float)
    if radius.shape != (4,) or inertia.shape != (4,) or np.any(radius <= 0):
        raise ValueError("Expected four positive tire radii and four wheel inertias")
    mass = float(p["body"]["mass"])
    rho = float(p["aerodynamics"]["air_density"])
    area = float(p["aerodynamics"]["front_area"])
    torque_native = measured[WHEEL_TORQUE_COLS].to_numpy(float)
    omega_native = measured[WHEEL_RPM_COLS].to_numpy(float) * (np.pi / 30.0)
    torque_grid = np.column_stack([np.interp(tm, t, torque_native[:, j]) for j in range(4)])
    v_grid = np.interp(tm, t, measured.speed_mps.to_numpy(float))
    total_torque = np.sum(torque_grid, axis=1)
    csv_total = np.interp(tm, t, measured.torque_total_Nm.to_numpy(float))
    torque_total_diff = float(np.max(np.abs(csv_total[idx] - total_torque[idx])))
    model_wheel_fx = model.wheel_fx_total_N.to_numpy(float)
    model_rr_torque = total_torque - model.torque_applied_total_Nm.to_numpy(float)
    # Approximation: actual ROADVIEW external RR torque uses each wheel's Fz_i*R_i;
    # only the total net applied torque is available in this logged CSV.
    rr_equiv_force = model_rr_torque / float(np.mean(radius))
    aero_measured_speed = 0.5 * rho * cd * area * v_grid**2

    rows = []
    detailed = None
    for sigma in args.smoothing:
        alpha_native = np.column_stack([
            smooth_derivative(omega_native[:, j], dt, sigma) for j in range(4)
        ])
        alpha_grid = np.column_stack([np.interp(tm, t, alpha_native[:, j]) for j in range(4)])
        measured_ax_native = smooth_derivative(measured.speed_mps.to_numpy(float), dt, sigma)
        measured_ax = np.interp(tm, t, measured_ax_native)

        tire_force_no_rr = np.sum((torque_grid - alpha_grid * inertia) / radius, axis=1)
        tire_force_after_rr = tire_force_no_rr - rr_equiv_force
        # This is a CONDITIONAL external-load residual, not directly measured road load.
        unknown_force = tire_force_after_rr - aero_measured_speed - mass * measured_ax
        d = pd.DataFrame({
            "time_s": tm[idx],
            "speed_recorded_mps": v_grid[idx],
            "wheel_torque_raw_total_Nm": total_torque[idx],
            "wheel_rotational_inertia_force_N": np.sum(alpha_grid * inertia / radius, axis=1)[idx],
            "rr_correction_from_model_N_approx": rr_equiv_force[idx],
            "tire_force_inferred_conditional_N": tire_force_after_rr[idx],
            "tire_force_roadview_N": model_wheel_fx[idx],
            "tire_force_difference_inferred_minus_model_N": (tire_force_after_rr - model_wheel_fx)[idx],
            "aero_from_recorded_speed_N": aero_measured_speed[idx],
            "aero_from_simulated_speed_N": model.aero_force_N.to_numpy(float)[idx],
            "measured_accel_mps2": measured_ax[idx],
            "external_residual_conditional_N": unknown_force[idx],
        })
        rows.append(dict(
            run=run, cd=cd, smoothing_sigma_s=sigma,
            start_s=args.start, end_s=args.end, duration_s=len(d) * np.median(np.diff(tm)),
            mean_recorded_speed_mps=float(d.speed_recorded_mps.mean()),
            mean_raw_torque_Nm=float(d.wheel_torque_raw_total_Nm.mean()),
            mean_inertia_term_N=float(d.wheel_rotational_inertia_force_N.mean()),
            mean_rr_correction_N=float(d.rr_correction_from_model_N_approx.mean()),
            mean_conditional_tire_force_N=float(d.tire_force_inferred_conditional_N.mean()),
            mean_model_tire_force_N=float(d.tire_force_roadview_N.mean()),
            mean_inferred_minus_model_force_N=float(d.tire_force_difference_inferred_minus_model_N.mean()),
            mean_conditional_external_residual_N=float(d.external_residual_conditional_N.mean()),
            mean_model_aero_N=float(d.aero_from_simulated_speed_N.mean()),
            mean_aero_at_measured_speed_N=float(d.aero_from_recorded_speed_N.mean()),
            torque_sum_max_difference_Nm=torque_total_diff,
        ))
        if abs(sigma - args.plot_sigma) < 1e-9:
            detailed = d
    if detailed is not None:
        detailed_path = args.out_dir / f"{prefix}_recorded_wheel_audit.csv"
        detailed.to_csv(detailed_path, index=False)
        fig, ax = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
        ax[0].plot(detailed.time_s, detailed.tire_force_roadview_N,
                   label="ROADVIEW total tire force", linewidth=1)
        ax[0].plot(detailed.time_s, detailed.tire_force_inferred_conditional_N,
                   label="Force implied by recorded wheel dynamics (conditional)", linewidth=1)
        ax[0].set_ylabel("Longitudinal force (N)")
        ax[0].legend()
        ax[1].plot(detailed.time_s, detailed.external_residual_conditional_N,
                   label="Conditional unaccounted load (not measured)", linewidth=1)
        ax[1].axhline(0, linewidth=0.8, color="black")
        ax[1].set_ylabel("Force-equivalent residual (N)")
        ax[1].set_xlabel("Recording time (s)")
        ax[1].legend()
        for a in ax:
            a.grid(True, alpha=0.25)
        fig.tight_layout()
        fig.savefig(args.out_dir / f"{prefix}_recorded_wheel_audit.png", dpi=150)
        plt.close(fig)
        print(f"Saved detailed data and figure for Run {run}, Cd={cd:.2f}")
    if torque_total_diff > 1.0:
        print(f"WARNING Run {run}: per-wheel torque sum differs from torque_total_Nm by up to {torque_total_diff:.3f} Nm")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", nargs="+", choices=["001", "002"], default=["001", "002"])
    parser.add_argument("--cd", nargs="+", type=float, default=[0.28, 0.36])
    parser.add_argument("--start", type=float, default=215.0)
    parser.add_argument("--end", type=float, default=300.0)
    parser.add_argument("--smoothing", nargs="+", type=float, default=[0.25, 0.5, 1.0])
    parser.add_argument("--plot-sigma", type=float, default=0.5)
    parser.add_argument("--data-dir", type=Path, default=Path("results/ev6_data"))
    parser.add_argument("--force-dir", type=Path, default=Path("results/ev6_validation/high_speed/force_balance"))
    parser.add_argument("--out-dir", type=Path, default=Path("results/ev6_validation/high_speed/recorded_wheel_dynamics"))
    parser.add_argument("--config", type=Path, default=Path("ev6_inertia_test_1p5.yaml"))
    args = parser.parse_args()
    if args.end <= args.start or min(args.smoothing) <= 0:
        parser.error("End must follow start and smoothing values must be positive")
    args.out_dir.mkdir(parents=True, exist_ok=True)
    p = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    rows = []
    for run in args.runs:
        for cd in args.cd:
            print(f"Processing Run {run} Cd={cd:.2f} ...")
            rows.extend(analyze(run, cd, args, p))
    if not rows:
        raise SystemExit("No matching model audit files found; check --force-dir and --data-dir")
    result = pd.DataFrame(rows)
    summary_path = args.out_dir / "wheel_dynamics_assumption_sensitivity.csv"
    result.to_csv(summary_path, index=False)
    print("\n=== RECORDED WHEEL-DYNAMICS CONSISTENCY ===")
    display = ["run", "cd", "smoothing_sigma_s", "mean_inertia_term_N",
               "mean_rr_correction_N", "mean_conditional_tire_force_N", "mean_model_tire_force_N",
               "mean_inferred_minus_model_force_N", "mean_conditional_external_residual_N"]
    print(result[display].to_string(index=False, float_format=lambda v: f"{v:.3f}"))
    print(f"\nSaved summary: {summary_path}")
    print("WARNING: all inferred forces require wheel-side torque and assumed wheel inertias/radii.")
    print("The road-load residual is not an independent measurement of dyno road load.")
    print("RR correction uses total ROADVIEW subtracted wheel torque / mean radius (approximate).")


if __name__ == "__main__":
    main()
