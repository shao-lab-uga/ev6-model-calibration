"""Read original MATLAB v7.3 EV6 dynamometer recordings and export aligned CSV.

Usage (inside VS Code, from your ROADVIEW repository folder):
    python -m pip install h5py scipy pandas matplotlib
    python load_ev6_data.py --run 003 --input-dir data/ev6_raw
    python load_ev6_data.py --run 004 --input-dir data/ev6_raw

The original .mat files are preserved. The exported CSV is decimated to 100 Hz
for inspection; full-rate data can be loaded by changing --export-hz.
"""
import argparse
from pathlib import Path
import h5py
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.ndimage import uniform_filter1d

CHANNELS = [
    "VEH_vEgo", "ActTqLF_Nm", "ActTqRF_Nm", "ActTqLR_Nm", "ActTqRR_Nm",
    "ActSpLF_rpm", "ActSpRF_rpm", "ActSpLR_rpm", "ActSpRR_rpm",
]


def _decode_matlab_chars(dataset):
    # MATLAB v7.3 text fields are UTF-16 code units in HDF5 datasets.
    values = np.asarray(dataset[()]).ravel()
    return "".join(chr(int(v)) for v in values if v).strip("<>")


def read_ev6_mat(path):
    """Read only the needed numeric channels, preserving original time axis."""
    path = Path(path)
    with h5py.File(path, "r") as f:
        candidates = [k for k in f.keys() if not k.startswith("#")]
        if len(candidates) != 1:
            raise ValueError(f"Expected one MATLAB recording structure; found {candidates}")
        root = f[candidates[0]]
        t = np.asarray(root["X"]["Data"][()]).ravel().astype(float)
        refs_names = root["Y"]["Name"]
        refs_data = root["Y"]["Data"]
        signal_indices = {
            _decode_matlab_chars(f[refs_names[i, 0]]): i
            for i in range(refs_names.shape[0])
        }
        missing = sorted(set(CHANNELS) - set(signal_indices))
        if missing:
            raise KeyError(f"Missing expected signals: {missing}")
        signals = {
            name: np.asarray(f[refs_data[signal_indices[name], 0]][()]).ravel().astype(float)
            for name in CHANNELS
        }
    if not all(len(x) == len(t) for x in signals.values()):
        raise ValueError("Channel lengths do not match the recorded time axis")
    if not np.all(np.diff(t) > 0):
        raise ValueError("Time axis is not strictly increasing")
    return t, signals


def build_dataframe(t, ch, smoothing_seconds=0.5):
    """Keep physically meaningful signal names and derived torque channels."""
    dt = float(np.median(np.diff(t)))
    n = max(1, round(smoothing_seconds / dt))
    if n % 2 == 0:
        n += 1
    speed = ch["VEH_vEgo"]  # m/s in previous EV6 MATLAB processing
    smoothed_speed = uniform_filter1d(speed, size=n, mode="nearest")
    acceleration = np.gradient(smoothed_speed, t)
    front = ch["ActTqLF_Nm"] + ch["ActTqRF_Nm"]
    rear = ch["ActTqLR_Nm"] + ch["ActTqRR_Nm"]
    total = front + rear
    with np.errstate(divide="ignore", invalid="ignore"):
        front_share = np.where(np.abs(total) >= 50, front / total, np.nan)
        rear_share = np.where(np.abs(total) >= 50, rear / total, np.nan)
    return pd.DataFrame({
        "time_s": t - t[0],
        "speed_mps": speed,
        "speed_kph": speed * 3.6,
        "accel_mps2_0p5s_smooth": acceleration,
        "torque_fl_Nm": ch["ActTqLF_Nm"],
        "torque_rl_Nm": ch["ActTqLR_Nm"],
        "torque_fr_Nm": ch["ActTqRF_Nm"],
        "torque_rr_Nm": ch["ActTqRR_Nm"],
        "torque_front_Nm": front,
        "torque_rear_Nm": rear,
        "torque_total_Nm": total,
        "front_share_raw": front_share,
        "rear_share_raw": rear_share,
        "wheel_speed_fl_rpm": ch["ActSpLF_rpm"],
        "wheel_speed_rl_rpm": ch["ActSpLR_rpm"],
        "wheel_speed_fr_rpm": ch["ActSpRF_rpm"],
        "wheel_speed_rr_rpm": ch["ActSpRR_rpm"],
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", choices=["001", "002", "003", "004"], default="003")
    parser.add_argument("--input-dir", type=Path, default=Path("data/ev6_raw"))
    parser.add_argument("--output-dir", type=Path, default=Path("results/ev6_data"))
    parser.add_argument("--export-hz", type=float, default=100.0)
    args = parser.parse_args()
    source = args.input_dir / f"standards_test_08142026_{args.run}.mat"
    if not source.is_file():
        raise FileNotFoundError(f"Place the original MAT file here: {source.resolve()}")
    args.output_dir.mkdir(parents=True, exist_ok=True)

    time_s, ch = read_ev6_mat(source)
    dt = float(np.median(np.diff(time_s)))
    native_hz = 1 / dt
    if args.export_hz <= 0 or args.export_hz > native_hz * 1.001:
        raise ValueError(f"Export frequency must be within (0, {native_hz:.2f}] Hz")
    df = build_dataframe(time_s, ch)
    # Pick nearest native samples to an evenly spaced export grid. The original
    # measured timestamps, not fabricated regular timestamps, are retained.
    stride = max(1, round(native_hz / args.export_hz))
    small = df.iloc[::stride].copy()
    output_csv = args.output_dir / f"ev6_run_{args.run}_{round(native_hz/stride):g}Hz.csv"
    small.to_csv(output_csv, index=False, na_rep="")

    fig, ax = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    ax[0].plot(small.time_s, small.speed_kph, label="EV6 measured vehicle speed")
    ax[0].set_ylabel("Speed (km/h)")
    ax[1].plot(small.time_s, small.torque_front_Nm, label="Front axle torque")
    ax[1].plot(small.time_s, small.torque_rear_Nm, label="Rear axle torque")
    ax[1].set_ylabel("Torque (Nm)")
    ax[2].plot(small.time_s, small.accel_mps2_0p5s_smooth, label="Estimated acceleration")
    ax[2].set_ylabel("Accel. (m/s²)")
    ax[2].set_xlabel("Recorded elapsed time (s)")
    for axes in ax:
        axes.grid(True, alpha=0.3)
        axes.legend(loc="upper right")
    fig.suptitle(f"Kia EV6 dynamometer run {args.run} — original measurements")
    fig.tight_layout()
    output_png = args.output_dir / f"ev6_run_{args.run}_overview.png"
    fig.savefig(output_png, dpi=160)
    plt.close(fig)

    print(f"Run {args.run}: {len(df):,} native samples at approximately {native_hz:.1f} Hz")
    print(f"Exported: {len(small):,} rows at approximately {native_hz/stride:.1f} Hz")
    print(f"Sampled peak speed: {small.speed_kph.max():.2f} km/h")
    print(f"Sampled signed torque range: {small.torque_total_Nm.min():.1f} to {small.torque_total_Nm.max():.1f} Nm")
    print(f"CSV: {output_csv.resolve()}")
    print(f"Plot: {output_png.resolve()}")
    print("NOTE: axle/wheel torque location and dyno road-load must be verified before using these as ROADVIEW inputs.")


if __name__ == "__main__":
    main()
