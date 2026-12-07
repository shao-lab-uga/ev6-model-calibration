"""Four-channel measured-torque EV6 / ROADVIEW diagnostic.

Inject recorded FL/RL/FR/RR torque channels directly, rather than splitting
front/rear axle totals equally. Preserve the baseline wheel/body physics,
0.01-m/s resistance switch, initial conditions, and wheel RPM logging.

Place this file in the ROADVIEW repository root, alongside the EV6 YAML files.
The physics sequence intentionally matches ev6_roadview_inertia_1p5_run003.py:
    record state -> set measured torque minus external rolling resistance
    -> vehicle.wheels.wheels -> vehicle.body.body

This is an open-loop diagnostic, not a fully identified EV6 drivetrain model.
"""
from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent
RESULTS_DIR = ROOT / "results" / "ev6_validation"

REQUIRED_COLUMNS = [
    "time_s", "speed_mps", "torque_front_Nm", "torque_rear_Nm",
    "torque_fl_Nm", "torque_rl_Nm", "torque_fr_Nm", "torque_rr_Nm",
    "wheel_speed_fl_rpm", "wheel_speed_rl_rpm",
    "wheel_speed_fr_rpm", "wheel_speed_rr_rpm",
    "accel_mps2_0p5s_smooth",
]
TORQUE_COLS = ["torque_fl_Nm", "torque_rl_Nm", "torque_fr_Nm", "torque_rr_Nm"]
WHEEL_COLS = [
    "wheel_speed_fl_rpm", "wheel_speed_rl_rpm",
    "wheel_speed_fr_rpm", "wheel_speed_rr_rpm",
]


def project_path(value: str | Path) -> Path:
    path = Path(value)
    return path if path.is_absolute() else ROOT / path


def rmse(values: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(values))))


def _subset_metrics(error: np.ndarray, mask: np.ndarray, name: str) -> dict[str, float | int]:
    count = int(np.count_nonzero(mask))
    if count == 0:
        return {f"{name}_n": 0, f"{name}_rmse_mps": float("nan"),
                f"{name}_mae_mps": float("nan")}
    selected = error[mask]
    return {f"{name}_n": count, f"{name}_rmse_mps": rmse(selected),
            f"{name}_mae_mps": float(np.mean(np.abs(selected)))}


@dataclass
class SimulationResult:
    tag: str
    dataset: Path
    config: Path
    elapsed_s: np.ndarray
    reference_speed_mps: np.ndarray
    simulated_speed_mps: np.ndarray
    reference_accel_mps2: np.ndarray
    simulated_accel_mps2: np.ndarray
    front_torque_Nm: np.ndarray
    rear_torque_Nm: np.ndarray
    measured_wheel_rpm: np.ndarray
    simulated_wheel_rpm: np.ndarray
    metrics: dict[str, Any]
    meta: dict[str, Any]

    @property
    def error_mps(self) -> np.ndarray:
        return self.simulated_speed_mps - self.reference_speed_mps

    def save(self, output_dir: Path = RESULTS_DIR) -> Path:
        output_dir.mkdir(parents=True, exist_ok=True)
        file_path = output_dir / f"{self.tag}.npz"
        np.savez_compressed(
            file_path,
            elapsed_s=self.elapsed_s,
            reference_speed_mps=self.reference_speed_mps,
            simulated_speed_mps=self.simulated_speed_mps,
            reference_accel_mps2=self.reference_accel_mps2,
            simulated_accel_mps2=self.simulated_accel_mps2,
            front_torque_Nm=self.front_torque_Nm,
            rear_torque_Nm=self.rear_torque_Nm,
            measured_wheel_rpm=self.measured_wheel_rpm,
            simulated_wheel_rpm=self.simulated_wheel_rpm,
            error_mps=self.error_mps,
            metadata_json=json.dumps(self.meta),
            metrics_json=json.dumps(self.metrics),
        )
        (output_dir / f"{self.tag}_metrics.json").write_text(
            json.dumps({"metadata": self.meta, "metrics": self.metrics}, indent=2),
            encoding="utf-8",
        )
        return file_path


def simulate(
    dataset: str | Path = "results/ev6_data/ev6_run_003_100Hz.csv",
    config: str | Path = "ev6_inertia_test_1p5.yaml",
    duration: float = 75.0,
    frequency: int = 1000,
    c_rr: float = 0.006,
    tag: str | None = None,
    verbose: bool = False,
) -> SimulationResult:
    """Run without mutating the input YAML or the ROADVIEW library.

    Metrics are evaluated on the 1000-Hz integration grid, matching the
    original script. Phase classification uses *measured* smoothed acceleration.
    """
    if frequency <= 0 or duration <= 0 or c_rr < 0:
        raise ValueError("frequency/duration must be positive; c_rr must be >= 0")
    csv_path, yaml_path = project_path(dataset), project_path(config)
    for path in (csv_path, yaml_path):
        if not path.is_file():
            raise FileNotFoundError(f"Missing input: {path}")

    df = pd.read_csv(csv_path)
    missing = [c for c in REQUIRED_COLUMNS if c not in df.columns]
    if missing:
        raise ValueError(f"CSV is missing columns: {missing}")

    source_time = df["time_s"].to_numpy(dtype=float)
    source_speed = df["speed_mps"].to_numpy(dtype=float)
    source_front = df["torque_front_Nm"].to_numpy(dtype=float)
    source_rear = df["torque_rear_Nm"].to_numpy(dtype=float)
    source_torque = df[TORQUE_COLS].to_numpy(dtype=float)  # FL, RL, FR, RR
    source_accel = df["accel_mps2_0p5s_smooth"].to_numpy(dtype=float)
    initial_rpm = df[WHEEL_COLS].iloc[0].to_numpy(dtype=float)
    if len(source_time) < 2 or np.any(np.diff(source_time) <= 0):
        raise ValueError("Source time must contain at least two increasing samples")
    inputs = (source_time, source_speed, source_front, source_rear, source_torque, source_accel, initial_rpm)
    if not all(np.all(np.isfinite(x)) for x in inputs):
        raise ValueError("CSV contains NaN or infinite values in required signals")

    # Guard the mapping: the four recorded channels must sum to the original
    # axle totals before switching input representations.
    front_diff = source_torque[:, 0] + source_torque[:, 2] - source_front
    rear_diff = source_torque[:, 1] + source_torque[:, 3] - source_rear
    max_deviation = float(max(np.max(np.abs(front_diff)), np.max(np.abs(rear_diff))))
    if max_deviation > 1e-6:
        raise ValueError(f"Corner-torque/axle-total inconsistency: {max_deviation:.6g} Nm")

    # Delayed import: allow --help / output inspection even when ROADVIEW
    # is not installed in the active Python environment.
    from vehicle_dynamics.VehicleDynamics import VehicleDynamics
    from vehicle_dynamics.structures.StateVector import StateVector

    dt = 1.0 / frequency
    end_time = min(source_time[0] + duration, source_time[-1])
    sim_time = np.arange(source_time[0], end_time + dt * 0.5, dt)
    elapsed = sim_time - sim_time[0]
    front_input = np.interp(sim_time, source_time, source_front)
    rear_input = np.interp(sim_time, source_time, source_rear)
    torque_input = np.column_stack([
        np.interp(sim_time, source_time, source_torque[:, j])
        for j in range(4)
    ])  # FL, RL, FR, RR
    reference_speed = np.interp(sim_time, source_time, source_speed)
    reference_accel = np.interp(sim_time, source_time, source_accel)
    measured_wheel_rpm = np.column_stack([
        np.interp(sim_time, source_time, df[col].to_numpy(dtype=float))
        for col in WHEEL_COLS
    ])

    vehicle = VehicleDynamics(
        initial_state=StateVector(vx=float(source_speed[0])),
        initial_gear=1,
        frequency=frequency,
        car_parameters_path=str(yaml_path),
    )
    state = vehicle.current_states
    p = vehicle.static_parameters
    # Required: ROADVIEW defaults wheel angular velocities to zero even
    # if the initialized chassis velocity is nonzero.
    state.wheel_w_vel = initial_rpm * np.pi / 30.0

    simulated_speed = np.zeros(len(sim_time), dtype=float)
    simulated_accel = np.zeros(len(sim_time), dtype=float)
    simulated_wheel_rpm = np.zeros((len(sim_time), 4), dtype=float)
    if verbose:
        print("Torque representation: four recorded corner signals (FL, RL, FR, RR)")
        print("Max corner/axle torque mismatch (Nm):", max_deviation)
        print("Input:", csv_path.name, "YAML:", yaml_path.name)
        print("Vehicle mass (kg):", p.body.mass)
        print("Cd:", p.aerodynamics.air_drag_coefficient)
        print("Wheel inertias (kg m^2):", p.tire.inertia)
        print("Initial wheel loads (N):", state.f_zr.wheel_load_z)
        print("External effective resistance coefficient:", c_rr)

    for i in range(len(sim_time)):
        # Preserve original pre-step recording convention.
        simulated_speed[i] = float(state.x_a.vx)
        simulated_accel[i] = float(state.x_a.acc_x)
        simulated_wheel_rpm[i, :] = np.asarray(state.wheel_w_vel, dtype=float) * (30.0 / np.pi)
        if i == len(sim_time) - 1:
            break

        # ROADVIEW wheel order: FL, RL, FR, RR.
        # Preserve measured left/right asymmetry; torque channel meaning
        # and physical measurement location remain unverified.
        measured_wheel_torque = torque_input[i, :].copy()
        wheel_load = np.maximum(state.f_zr.wheel_load_z, 0.0)
        external_rr_torque = c_rr * wheel_load * p.tire.dynamic_radius

        # Preserve original 0.01-m/s threshold and forward-only RR logic.
        if state.x_a.vx > 0.01:
            state.powertrain_net_torque = measured_wheel_torque - external_rr_torque
        else:
            state.powertrain_net_torque = measured_wheel_torque.copy()

        # Bypass BMW combustion-engine/torque-converter powertrain.
        state = vehicle.wheels.wheels(state, steering_input=0.0)
        state = vehicle.body.body(state)

        if not np.isfinite(float(state.x_a.vx)) or not np.isfinite(float(state.x_a.acc_x)):
            raise RuntimeError(f"Non-finite vehicle state near t={elapsed[i]:.3f} s")
        if i % frequency == 0 and not np.all(np.isfinite(state.wheel_w_vel)):
            raise RuntimeError(f"Non-finite wheel speed near t={elapsed[i]:.3f} s")
        if verbose and i in (0, 1, frequency, 5 * frequency):
            print(f"t={elapsed[i]:.3f} s: sum Fz={np.sum(state.f_zr.wheel_load_z):.3f} N")

    error = simulated_speed - reference_speed
    moving = reference_speed >= 0.5
    accel = moving & (reference_accel > 0.1)
    braking = moving & (reference_accel < -0.1)
    cruise = moving & (np.abs(reference_accel) <= 0.1)
    idle = reference_speed < 0.1
    metrics: dict[str, Any] = {
        "duration_s": float(elapsed[-1]),
        "speed_rmse_mps": rmse(error),
        "speed_mae_mps": float(np.mean(np.abs(error))),
        "measured_final_speed_mps": float(reference_speed[-1]),
        "simulated_final_speed_mps": float(simulated_speed[-1]),
    }
    for name, mask in (
        ("moving", moving), ("acceleration", accel),
        ("braking", braking), ("cruise", cruise), ("idle", idle),
        ("initial_0_to_4p5s", (elapsed >= 0) & (elapsed <= 4.5)),
        ("initial_4p5_to_10s", (elapsed >= 4.5) & (elapsed <= 10)),
    ):
        metrics.update(_subset_metrics(error, mask, name))

    model_tag = tag or f"{csv_path.stem.replace('ev6_', '')}_{yaml_path.stem}_{elapsed[-1]:.0f}s"
    meta = {
        "tag": model_tag,
        "dataset": str(csv_path), "config": str(yaml_path),
        "frequency_hz": frequency, "c_rr_effective": c_rr,
        "mass_kg": float(p.body.mass),
        "cd": float(p.aerodynamics.air_drag_coefficient),
        "wheel_inertia_kgm2": np.asarray(p.tire.inertia, dtype=float).tolist(),
        "wheel_order": ["FL", "RL", "FR", "RR"],
        "torque_input_mode": "four_recorded_corner_channels",
        "max_corner_to_axle_torque_mismatch_Nm": max_deviation,
        "wheel_rpm_recording": "pre-step 1000-Hz state (same grid as vehicle speed)",
        "gearbox_inertia_disabled_or_value": float(p.powertrain.gearbox.inertia),
        "driveshaft_inertia_disabled_or_value": float(p.powertrain.differential.driveshaft_inertia),
        "assumptions": [
            "Individual recorded ActTq corner channels used directly; exact sensor location unverified",
            "BMW powertrain bypassed; EV6 motor efficiency/drivetrain not modeled",
            "External speed-threshold resistance is an empirical diagnostic term, not identified dyno road load",
            "Stationary/unsprung mass and other vehicle parameters may remain BMW-derived",
        ],
    }
    return SimulationResult(
        model_tag, csv_path, yaml_path, elapsed, reference_speed,
        simulated_speed, reference_accel, simulated_accel,
        front_input, rear_input, measured_wheel_rpm, simulated_wheel_rpm, metrics, meta,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", choices=("001", "002", "003", "004"), default="003")
    parser.add_argument("--csv", help="CSV path; defaults to results/ev6_data/ev6_run_XXX_100Hz.csv")
    parser.add_argument("--yaml", default="ev6_inertia_test_1p5.yaml")
    parser.add_argument("--duration", type=float, default=75)
    parser.add_argument("--frequency", type=int, default=1000)
    parser.add_argument("--c-rr", type=float, default=0.006)
    parser.add_argument("--tag", help="Filename prefix for results (recommended to avoid overwriting old .npz)")
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    csv = args.csv or f"results/ev6_data/ev6_run_{args.run}_100Hz.csv"
    result = simulate(
        dataset=csv, config=args.yaml, duration=args.duration,
        frequency=args.frequency, c_rr=args.c_rr, tag=args.tag,
        verbose=args.verbose,
    )
    saved = result.save()
    print(f"\nRun {args.run} | {Path(args.yaml).name} | {result.metrics['duration_s']:.1f} s")
    print(f"Speed RMSE: {result.metrics['speed_rmse_mps']:.4f} m/s")
    print(f"Speed MAE:  {result.metrics['speed_mae_mps']:.4f} m/s")
    print(f"Moving-only RMSE: {result.metrics['moving_rmse_mps']:.4f} m/s")
    print(f"Braking RMSE: {result.metrics['braking_rmse_mps']:.4f} m/s")
    print(f"Acceleration RMSE: {result.metrics['acceleration_rmse_mps']:.4f} m/s")
    print("Saved:", saved)
    print("Recorded simulated and measured four-wheel RPM arrays:", result.simulated_wheel_rpm.shape)
    print("Tip: python ev6_plotly_dashboard.py --files", saved)


if __name__ == "__main__":
    main()
