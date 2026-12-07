"""Read-only ROADVIEW wheel-to-chassis force-balance instrumentation.

Runs the existing ev6_simulation_wheel_audit.simulate() with a temporary YAML,
intercepts calls to body.body() to record tire forces after wheels.wheels(),
and restores the original module factory afterward. Does not change physics.

Example (PowerShell):
  python ev6_wheel_force_balance_audit.py --run 001 --cd 0.36
"""

import argparse
import importlib
from unittest.mock import patch
from pathlib import Path
from tempfile import NamedTemporaryFile

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.ndimage import gaussian_filter1d
import yaml

import ev6_simulation_wheel_audit as audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", choices=("001", "002"), default="001")
    parser.add_argument("--cd", type=float, default=0.36)
    parser.add_argument("--duration", type=float, default=330.0)
    parser.add_argument("--frequency", type=int, default=1000)
    parser.add_argument("--record-hz", type=int, default=100)
    args = parser.parse_args()

    if args.frequency % args.record_hz:
        parser.error("--frequency must be a multiple of --record-hz")
    decimation = args.frequency // args.record_hz
    # simulate() imports VehicleDynamics inside the function (delayed import).
    # Instrument the defining module rather than audit.VehicleDynamics.
    vehicle_module = importlib.import_module("vehicle_dynamics.VehicleDynamics")
    if not hasattr(vehicle_module, "VehicleDynamics"):
        raise RuntimeError("ROADVIEW VehicleDynamics class was not found in its defining module.")

    base_path = Path("ev6_inertia_test_1p5.yaml")
    base_config = yaml.safe_load(base_path.read_text(encoding="utf-8"))
    base_config["aerodynamics"]["air_drag_coefficient"] = args.cd

    records = []
    original_vehicle_factory = vehicle_module.VehicleDynamics

    def instrumented_vehicle(*factory_args, **factory_kwargs):
        vehicle = original_vehicle_factory(*factory_args, **factory_kwargs)
        original_body_method = vehicle.body.body
        p = vehicle.static_parameters
        step = 0

        def body_with_logging(state):
            nonlocal step
            selected = (step % decimation == 0)
            if selected:
                # Capture AFTER wheels.wheels() and BEFORE body.body().
                # This is the same force array read at the start of body.body().
                wheel_fx = np.asarray(
                    state.x_rf.wheel_forces_transformed_force2vehicle_sys[0, :],
                    dtype=float,
                ).copy()
                vx_before = float(state.x_a.vx)
                wheel_slip = np.asarray(state.slip_x, dtype=float).copy()
                torque_applied = np.asarray(state.powertrain_net_torque, dtype=float).copy()
                aero_force = (
                    0.5 * float(p.aerodynamics_front) * vx_before**2
                )
                data = dict(
                    time_s=step / args.frequency,
                    speed_before_mps=vx_before,
                    wheel_fx_total_N=float(np.sum(wheel_fx)),
                    aero_force_N=aero_force,
                    net_force_N=float(np.sum(wheel_fx)) - aero_force,
                    torque_applied_total_Nm=float(np.sum(torque_applied)),
                    slip_mean=float(np.mean(wheel_slip)),
                    slip_abs_max=float(np.max(np.abs(wheel_slip))),
                )

            updated_state = original_body_method(state)
            if selected:
                data["model_ax_mps2"] = float(updated_state.x_a.acc_x)
                data["force_balance_error_N"] = (
                    data["net_force_N"]
                    - float(p.body.mass) * data["model_ax_mps2"]
                )
                records.append(data)
            step += 1
            return updated_state

        vehicle.body.body = body_with_logging
        return vehicle

    output_dir = Path("results/ev6_validation/high_speed/force_balance")
    output_dir.mkdir(parents=True, exist_ok=True)

    with NamedTemporaryFile(
        "w", suffix=".yaml", dir=Path.cwd(), encoding="utf-8", delete=False
    ) as f:
        yaml.safe_dump(base_config, f)
        temp_yaml = Path(f.name)

    try:
        # audit.simulate() resolves this import dynamically from the module.
        # patch.object automatically restores the original class afterward.
        with patch.object(vehicle_module, "VehicleDynamics", instrumented_vehicle):
            result = audit.simulate(
                dataset=f"results/ev6_data/ev6_run_{args.run}_100Hz.csv",
                config=temp_yaml,
                duration=args.duration,
                frequency=args.frequency,
                c_rr=0.006,
                verbose=False,
            )
    finally:
        temp_yaml.unlink(missing_ok=True)

    df = pd.DataFrame.from_records(records)
    if df.empty:
        raise RuntimeError("No force records captured; check ROADVIEW's body() call path.")

    # Measured acceleration: Gaussian-smooth speed BEFORE differentiating.
    # This is not an independent force measurement; timing/filter uncertainty remains.
    measured_speed = np.asarray(result.reference_speed_mps, dtype=float)
    sample_time = np.arange(measured_speed.size, dtype=float) / args.frequency
    sigma = 0.5 * args.frequency
    measured_smooth = gaussian_filter1d(measured_speed, sigma=sigma)
    measured_accel = np.gradient(measured_smooth, 1.0 / args.frequency)
    df["recorded_speed_mps"] = np.interp(df.time_s, sample_time, measured_speed)
    df["recorded_accel_mps2"] = np.interp(df.time_s, sample_time, measured_accel)
    df["accel_residual_mps2"] = df.model_ax_mps2 - df.recorded_accel_mps2
    df["speed_error_mps"] = df.speed_before_mps - df.recorded_speed_mps
    df["force_equivalent_residual_N"] = (
        float(base_config["body"]["mass"]) * df.accel_residual_mps2
    )

    print(f"\nRUN {args.run}, Cd={args.cd:.3f}, {args.duration:g} s")
    print(f"Recorded {len(df):,} samples at {args.record_hz:g} Hz")
    print("\nSelected intervals (means):")
    rows = []
    for name, start, stop in [
        ("early_30_120", 30, 120),
        ("highway_215_300", 215, 300),
    ]:
        part = df[(df.time_s >= start) & (df.time_s < stop)]
        if part.empty:
            continue
        rows.append(dict(
            interval=name,
            count=len(part),
            mean_recorded_speed_mps=part.recorded_speed_mps.mean(),
            mean_wheel_fx_N=part.wheel_fx_total_N.mean(),
            mean_aero_drag_N=part.aero_force_N.mean(),
            mean_net_force_N=part.net_force_N.mean(),
            mean_accel_residual_mps2=part.accel_residual_mps2.mean(),
            mean_slip_abs_max=part.slip_abs_max.mean(),
            max_abs_force_balance_error_N=part.force_balance_error_N.abs().max(),
        ))
    summary = pd.DataFrame(rows)
    if not summary.empty:
        print(summary.to_string(index=False, float_format=lambda x: f"{x:.5f}"))
    print("\nForce-balance check: net_force - mass*model_ax should be near 0 N when vx>0.")

    prefix = f"run{args.run}_cd{args.cd:.2f}".replace(".", "p")
    csv_file = output_dir / f"{prefix}_force_balance_100Hz.csv"
    summary_file = output_dir / f"{prefix}_summary.csv"
    df.to_csv(csv_file, index=False)
    summary.to_csv(summary_file, index=False)

    part = df[(df.time_s >= 215) & (df.time_s < min(300, args.duration))]
    if not part.empty:
        fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
        axes[0].plot(part.time_s, part.wheel_fx_total_N, label="Total wheel force (N)")
        axes[0].plot(part.time_s, part.aero_force_N, label="Aerodynamic resistance (N)")
        axes[0].set_ylabel("Force (N)")
        axes[0].legend()
        axes[1].plot(part.time_s, part.accel_residual_mps2, label="a_model - a_recorded")
        axes[1].set_ylabel("Accel. residual (m/s²)")
        axes[1].legend()
        axes[2].plot(part.time_s, part.speed_error_mps, label="v_model - v_recorded")
        axes[2].set_ylabel("Speed error (m/s)")
        axes[2].set_xlabel("Recording time (s)")
        axes[2].legend()
        for ax in axes:
            ax.grid(True, alpha=0.25)
        fig.tight_layout()
        figure_file = output_dir / f"{prefix}_force_balance.png"
        fig.savefig(figure_file, dpi=150)
        plt.close(fig)
        print(f"Saved figure: {figure_file}")
    print(f"Saved detailed forces: {csv_file}")
    print(f"Saved summary: {summary_file}")
    print("The force-equivalent residual is NOT a directly measured external force.")


if __name__ == "__main__":
    main()
