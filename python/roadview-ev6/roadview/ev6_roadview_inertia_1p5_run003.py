from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from vehicle_dynamics.VehicleDynamics import VehicleDynamics
from vehicle_dynamics.structures.StateVector import StateVector

ROOT = Path(__file__).resolve().parent
CSV = ROOT / "results/ev6_data/ev6_run_003_100Hz.csv"

OUTPUT = ROOT / "results/ev6_roadview"
OUTPUT.mkdir(parents=True, exist_ok=True)

# ------------------------------------------------
# 1. LOAD EV6 DYNAMOMETER DATA
# ------------------------------------------------

df = pd.read_csv(CSV)

time = df["time_s"].to_numpy(dtype=float)
measured_speed = df["speed_mps"].to_numpy(dtype=float)

front_torque = df["torque_front_Nm"].to_numpy(dtype=float)
rear_torque = df["torque_rear_Nm"].to_numpy(dtype=float)

# ROADVIEW order: Front Left, Rear Left, Front Right, Rear Right
wheel_columns = [
    "wheel_speed_fl_rpm",
    "wheel_speed_rl_rpm",
    "wheel_speed_fr_rpm",
    "wheel_speed_rr_rpm"
]

initial_wheel_rpm = df[wheel_columns].iloc[0].to_numpy(dtype=float)

print("EV6 initial speed:", measured_speed[0], "m/s")
print("Initial wheel RPM:", initial_wheel_rpm)

# ------------------------------------------------
# 2. INITIALIZE ROADVIEW
# ------------------------------------------------

FREQUENCY = 1000
DT = 1.0 / FREQUENCY
DURATION = 75.0
# Experimental dimensionless rolling-resistance coefficient
C_RR_TEST = 0.006
initial_state = StateVector(
    vx=float(measured_speed[0])
)

vehicle = VehicleDynamics(
    initial_state=initial_state,
    initial_gear=1,
    frequency=FREQUENCY,
    car_parameters_path=str(ROOT / "ev6_inertia_test_1p5.yaml")
)

state = vehicle.current_states

# =============================================
# DRIVETRAIN INERTIA DIAGNOSTICS
# =============================================

p = vehicle.static_parameters

gear_ratio = p.powertrain.gearbox.gear_ratio[state.gear]
diff_ratio = p.powertrain.differential.ratio

final_ratio = gear_ratio * diff_ratio

wheel_inertia = p.tire.inertia

gearbox_inertia = (
    p.powertrain.gearbox.inertia * final_ratio**2
)

driveshaft_inertia = (
    p.powertrain.differential.driveshaft_inertia
    * diff_ratio**2
)

effective_inertia = (
    wheel_inertia
    + gearbox_inertia
    + driveshaft_inertia
)

print("\n========== DRIVETRAIN INERTIA ==========")
print("Gear index:", state.gear)
print("Gear ratio:", gear_ratio)
print("Differential ratio:", diff_ratio)
print("Combined ratio:", final_ratio)

print("\nWheel inertias:", wheel_inertia)
print("Reflected gearbox inertia:", gearbox_inertia)
print("Reflected driveshaft inertia:", driveshaft_inertia)

print("\nEffective wheel inertias:", effective_inertia)

print(
    "Effective / wheel-only inertia ratio:",
    effective_inertia / wheel_inertia
)
print("========================================\n")

# Correct the default stationary-wheel initialization.
# Convert recorded wheel RPM to rad/s.
state.wheel_w_vel = initial_wheel_rpm * np.pi / 30.0

print("Initialized wheel angular speeds:", state.wheel_w_vel)
print("Initial wheel loads:", state.f_zr.wheel_load_z)

# INITIAL PHYSICS DIAGNOSTICS
p = vehicle.static_parameters

wheel_surface_speed = (
    p.tire.dynamic_radius * state.wheel_w_vel
)

initial_slip = (
    wheel_surface_speed - measured_speed[0]
) / 15.0

print("\n--- INITIAL PHYSICS DIAGNOSTICS ---")
print("Measured vehicle speed:", measured_speed[0])
print("Wheel surface speeds:", wheel_surface_speed)
print("Initial estimated slip:", initial_slip)

print("BMW dynamic radii:", p.tire.dynamic_radius)
print("EV6 estimated radius:", 0.3596)

print("Initial wheel loads:", state.f_zr.wheel_load_z)
print("Sum of initial wheel loads:", np.sum(state.f_zr.wheel_load_z))
print("Expected weight:", p.body.mass * p.gravity)

print("Rolling resistance coefficient:",
      p.tire.rolling_resistance_coefficient)

print("Rolling resistance term per wheel:",
      p.tire.rolling_resistance_coefficient
      * state.f_zr.wheel_load_z)

# ------------------------------------------------
# 3. SIMULATION TIME GRID
# ------------------------------------------------

end_time = min(time[0] + DURATION, time[-1])

sim_time = np.arange(
    time[0],
    end_time + DT * 0.5,
    DT
)

# Interpolate 100 Hz measurements onto the 1000 Hz grid
front_input = np.interp(sim_time, time, front_torque)
rear_input = np.interp(sim_time, time, rear_torque)

simulated_speed = np.zeros(len(sim_time))
simulated_acceleration = np.zeros(len(sim_time))

# ------------------------------------------------
# 4. RUN ROADVIEW WITH MEASURED TORQUE
# ------------------------------------------------

for i in range(len(sim_time)):

    simulated_speed[i] = float(state.x_a.vx)
    simulated_acceleration[i] = float(state.x_a.acc_x)

    if i == len(sim_time) - 1:
        break

    T_front = front_input[i]
    T_rear = rear_input[i]

    # Assumption: measured torques represent
    # axle-output torque and are divided evenly
    # between the left and right wheels.

    
    measured_wheel_torque = np.array([
        T_front / 2.0,
        T_rear / 2.0,
        T_front / 2.0,
        T_rear / 2.0
    ], dtype=float)

    wheel_load = np.maximum(
        state.f_zr.wheel_load_z, 0.0
    )

    rolling_resistance_torque = (
        C_RR_TEST
        * wheel_load
        * vehicle.static_parameters.tire.dynamic_radius
    )

    if state.x_a.vx > 0.01:
        state.powertrain_net_torque = (
            measured_wheel_torque - rolling_resistance_torque
        )
    else:
        state.powertrain_net_torque = measured_wheel_torque.copy()
    if i == 1000:
        print("\nROLLING RESISTANCE VERIFICATION")
        print("C_RR:", C_RR_TEST)
        print("Measured wheel torque:", measured_wheel_torque)
        print("Resistance torque:", rolling_resistance_torque)
        print("Applied net torque:", state.powertrain_net_torque)

    # Bypass the BMW engine and torque converter.
    state = vehicle.wheels.wheels(
        state,
        steering_input=0.0
    )

    state = vehicle.body.body(state)
    
    # Check wheel loads after the body physics update
    if i in [0, 1, 1000, 5000]:
        print(f"\n===== WHEEL LOAD AUDIT: {i * DT:.3f} s =====")
        print("Total vehicle mass:",
              vehicle.static_parameters.body.mass)

        print("Total unsprung mass:",
              np.sum(
                  vehicle.static_parameters.suspension.unsprung_mass
              ))

        print("Total sprung mass:",
              np.sum(vehicle.static_parameters.sprung_mass))

        print("Wheel loads (N):",
              state.f_zr.wheel_load_z)

        print("Sum of wheel loads (N):",
              np.sum(state.f_zr.wheel_load_z))

        print("Expected vehicle weight (N):",
              vehicle.static_parameters.body.mass
              * vehicle.static_parameters.gravity)

    # Monitor low-speed behavior every 1 second
    if i % 1000 == 0 and state.x_a.vx < 0.5:
        print(
            f"Time: {i * DT:.1f} s | "
            f"Speed: {state.x_a.vx:.4f} m/s | "
            f"Wheel speeds: {np.round(state.wheel_w_vel, 3)} | "
            f"Slip: {np.round(state.slip_x, 4)}"
        )

    # Braking-phase diagnostics at 5, 6, 7, 8, and 9 seconds
    if i in [5000, 6000, 7000, 8000, 9000]:

        print(f"\n===== TIME: {i * DT:.1f} s =====")

        print(
            f"EV6 measured speed: "
            f"{np.interp(sim_time[i], time, measured_speed):.4f} m/s"
        )

        print(
            f"ROADVIEW simulated speed: "
            f"{state.x_a.vx:.4f} m/s"
        )

        print(
            "Applied wheel torque (Nm):",
            state.powertrain_net_torque
        )

        print(
            "Total applied torque (Nm):",
            np.sum(state.powertrain_net_torque)
        )

        print(
            "Wheel slip:",
            state.slip_x
        )

        print(
            "Longitudinal tire forces (N):",
            state.x_rf.fx
        )

        print(
            "Total longitudinal tire force (N):",
            np.sum(state.x_rf.fx)
        )

        print(
            "Simulated acceleration (m/s²):",
            state.x_a.acc_x
        )

if i in [0, 1000, 4000, 5000, 6000, 7000, 8000, 9000]:

        print(f"\n--- TIME: {i * DT:.2f} s ---")

        print("Applied wheel torque (Nm):",
          state.powertrain_net_torque)

        print("Wheel slip:", state.slip_x)

        print("Longitudinal tire forces (N):",
          state.x_rf.fx)

        print("Total longitudinal force (N):",
          np.sum(state.x_rf.fx))

        print("Acceleration (m/s²):",
          state.x_a.acc_x)

        print("Simulated speed (m/s):",
          state.x_a.vx)
        print("EV6 measured speed (m/s):",
              np.interp(sim_time[i],time,measured_speed)
              )
        print("ROADVIEW simulated speed (m/s):",
              state.x_a.vx
              )
        print(
            "Total applied wheel torque (Nm):",
            np.sum(state.powertrain_net_torque)
        )
        print(
            "Longitudinal acceleration (m/s²):",
            state.x_a.acc_x
        )
# Examine the physics at selected timesteps
if i in [0, 1000, 4000]:

    print(f"\n--- TIME: {sim_time[i] - sim_time[0]:.3f} s ---")

    print("Applied wheel torques (Nm):",
          state.powertrain_net_torque)

    print("Wheel angular speeds (rad/s):",
          state.wheel_w_vel)

    print("Longitudinal slip:",
          state.slip_x)

    print("Longitudinal tire forces (N):",
          state.x_rf.fx)

    print("Total longitudinal tire force (N):",
          np.sum(state.x_rf.fx))

    print("Vehicle acceleration (m/s^2):",
          state.x_a.acc_x)

    print("Vehicle speed (m/s):",
          state.x_a.vx)

    # Diagnostic check
    if (
        not np.isfinite(float(state.x_a.vx))
        or not np.all(np.isfinite(state.wheel_w_vel))
    ):
        raise RuntimeError(
            f"Non-finite state at t={sim_time[i]:.3f} s"
        )

# ------------------------------------------------
# 5. COMPARE WITH EV6 MEASUREMENTS
# ------------------------------------------------

reference_speed = np.interp(
    sim_time, time, measured_speed
)

error = simulated_speed - reference_speed

# Compare measured and simulated acceleration
measured_acceleration = np.interp(
    sim_time,
    time,
    df["accel_mps2_0p5s_smooth"].to_numpy(dtype=float)
)

# Speed errors in different phases
elapsed = sim_time - sim_time[0]

for start, end in [(0, 4.5), (4.5, 10)]:
    mask = (elapsed >= start) & (elapsed <= end)

    phase_rmse = np.sqrt(np.mean(error[mask] ** 2))

    print(
        f"{start:.1f}-{end:.1f} s speed RMSE: "
        f"{phase_rmse:.4f} m/s"
    )

# Plot vehicle speed, acceleration and applied torque
fig, axes = plt.subplots(
    3, 1, figsize=(12, 10), sharex=True
)

axes[0].plot(elapsed, reference_speed,
             label="EV6 measured")
axes[0].plot(elapsed, simulated_speed,
             label="ROADVIEW simulated")
axes[0].set_ylabel("Speed (m/s)")
axes[0].legend()

axes[1].plot(elapsed, measured_acceleration,
             label="EV6 speed-derived acceleration")
axes[1].plot(elapsed, simulated_acceleration,
             label="ROADVIEW acceleration")
axes[1].set_ylabel("Acceleration (m/s²)")
axes[1].legend()

axes[2].plot(elapsed, front_input,
             label="Front axle torque")
axes[2].plot(elapsed, rear_input,
             label="Rear axle torque")
axes[2].set_ylabel("Torque (Nm)")
axes[2].set_xlabel("Elapsed time (s)")
axes[2].legend()

for ax in axes:
    ax.axvline(4.5, linestyle=":", color="gray")
    ax.grid(alpha=0.3)

fig.suptitle("EV6 Run 003: ROADVIEW Dynamics Diagnostics")
fig.tight_layout()

fig.savefig(
    OUTPUT / "speed_acceleration_torque_comparison.png",
    dpi=200
)

plt.close(fig)

rmse = np.sqrt(np.mean(error ** 2))
mae = np.mean(np.abs(error))

print("\nROADVIEW EV6 TORQUE-INPUT TEST")
print(f"Simulation duration: {sim_time[-1]-sim_time[0]:.2f} s")
print(f"Speed RMSE: {rmse:.4f} m/s")
print(f"Speed MAE: {mae:.4f} m/s")
print(f"Measured final speed: {reference_speed[-1]:.3f} m/s")
print(f"Simulated final speed: {simulated_speed[-1]:.3f} m/s")

# ------------------------------------------------
# 6. SAVE COMPARISON PLOT
# ------------------------------------------------

plt.figure(figsize=(11, 5))

plt.plot(
    sim_time,
    reference_speed,
    label="EV6 measured",
    linewidth=2
)

plt.plot(
    sim_time,
    simulated_speed,
    label="ROADVIEW torque-input test",
    linewidth=1.5
)

plt.xlabel("Time (s)")
plt.ylabel("Vehicle speed (m/s)")
plt.title("EV6 Run 003: Wheel Rotational Inertia Sensitivity")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()

plot_path = OUTPUT / "run003_75s_inertia_1p5.png"

plt.savefig(plot_path, dpi=200)
plt.show()

print("Saved plot:", plot_path)
