"""Exploratory EV6 longitudinal calibration using exported dyno CSVs.

Fits run 003 ONLY; evaluates the resulting coefficients on run 004.
This is a torque-to-acceleration diagnostic, not yet the ROADVIEW simulator.

Usage from the vehicle-dynamics repository root:
    python ev6_calibrate_1d.py
"""
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "results" / "ev6_data"
OUT = ROOT / "results" / "ev6_calibration"
OUT.mkdir(parents=True, exist_ok=True)

# From the earlier median wheel-speed/vehicle-speed estimate.
# Used ONLY to compute a conditional equivalent mass, not to fit coefficients.
EFFECTIVE_RADIUS_M = 0.3596
MIN_SPEED_MPS = 2.0
MIN_ABS_TORQUE_NM = 100.0


def get_run(run_id):
    path = DATA / f"ev6_run_{run_id}_100Hz.csv"
    if not path.is_file():
        raise FileNotFoundError(
            f"Missing {path}. Run load_ev6_data.py --run {run_id} first."
        )
    df = pd.read_csv(path)
    keys = ["time_s", "speed_mps", "accel_mps2_0p5s_smooth", "torque_total_Nm"]
    return df, df[keys].to_numpy(dtype=float)


def selected(arr):
    # Exclude stop/near-stop and weak-torque regions for this first regression.
    t, v, a, torque = arr.T
    return (np.isfinite(arr).all(axis=1)
            & (v > MIN_SPEED_MPS)
            & (np.abs(torque) > MIN_ABS_TORQUE_NM))


def design_matrix(arr):
    t, v, a, torque = arr.T
    # a = beta_T * torque - beta_0 - beta_v2 * speed^2
    return np.column_stack((torque, -np.ones_like(v), -(v ** 2)))


runs = {run: get_run(run) for run in ("003", "004")}
train = runs["003"][1]
train_mask = selected(train)
if train_mask.sum() < 100:
    raise RuntimeError("Too few valid samples for the initial fit.")

beta, *_ = np.linalg.lstsq(
    design_matrix(train)[train_mask],
    train[:, 2][train_mask],
    rcond=None
)
bT, b0, bv2 = beta

print("\nEXPLORATORY TORQUE-TO-ACCELERATION MODEL")
print("Fit dataset: 003 only; independent validation: 004")
print("a_pred = beta_T * torque_Nm - beta_0 - beta_v2 * speed_mps^2")
print(f"beta_T = {bT:.9f} (m/s^2)/Nm")
print(f"beta_0 = {b0:.6f} m/s^2")
print(f"beta_v2 = {bv2:.8f} 1/m")
if bT > 0:
    equiv_mass = 1 / (bT * EFFECTIVE_RADIUS_M)
    print(f"Conditional equivalent mass = {equiv_mass:.1f} kg")
    print("(Only interpretable as mass if recorded torque is total wheel-side torque,"
          " there are no unmodeled torque gains, and the chosen effective radius is valid.)")
else:
    print("WARNING: Nonpositive torque gain; mass interpretation is not valid.")

report = [
    "EV6 exploratory longitudinal calibration",
    "Fit on 003, validate on 004; no model parameters were fitted to 004.",
    f"beta_T={bT:.10f}", f"beta_0={b0:.10f}", f"beta_v2={bv2:.10f}",
]

for run_id, (df, arr) in runs.items():
    mask = selected(arr)
    pred = design_matrix(arr) @ beta
    actual = arr[:, 2]
    err = pred[mask] - actual[mask]
    rmse = float(np.sqrt(np.mean(err ** 2)))
    mae = float(np.mean(np.abs(err)))
    print(f"Run {run_id}: {mask.sum():,} selected samples; "
          f"acceleration RMSE = {rmse:.4f} m/s^2; MAE = {mae:.4f} m/s^2")
    report.append(f"run_{run_id} n={mask.sum()} rmse_mps2={rmse:.6f} mae_mps2={mae:.6f}")

    # Plot a limited timeline for readability; excluded points remain hidden.
    visible = arr[:, 0] <= 120.0
    # NaN gaps keep excluded regions from being incorrectly connected by lines.
    plotted_actual = np.where(mask, actual, np.nan)
    plotted_pred = np.where(mask, pred, np.nan)
    fig, ax = plt.subplots(figsize=(12, 5))
    ax.plot(arr[visible, 0], plotted_actual[visible], label="Acceleration derived from speed", lw=1.2)
    ax.plot(arr[visible, 0], plotted_pred[visible], label="Torque-based predicted acceleration", lw=1.1, alpha=0.8)
    ax.set(title=f"EV6 run {run_id}: torque-to-acceleration diagnostic (first 120 s)",
           xlabel="Time (s)", ylabel="Longitudinal acceleration (m/s²)")
    ax.legend()
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / f"run_{run_id}_acceleration_diagnostic.png", dpi=160)
    plt.close(fig)

(OUT / "fit_summary.txt").write_text("\n".join(report) + "\n", encoding="utf-8")
print(f"\nSaved plots and summary in: {OUT.resolve()}")
print("CAUTION: The apparent coefficients also absorb unknown dyno loading,"
      " torque signal semantics, drivetrain losses, and speed-derived acceleration bias.")
print("Do not transfer these coefficients directly into ROADVIEW yet.")
