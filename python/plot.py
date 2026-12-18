"""Plot a CSV recording from main.py without connecting to the Nucleo."""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt

CSV = Path(__file__).resolve().parents[1] / "balance.csv"


def plot(filename):
    with open(filename, newline="") as file:
        rows = list(csv.DictReader(file))
    if not rows:
        raise ValueError("No samples in the recording")

    def column(name):
        try:
            return [float(row[name]) for row in rows]
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Missing or invalid CSV column {name}") from error

    t = column("time_s")
    _, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 7))
    axes[0].plot(t, column("theta1_rad"), label="Arm")
    axes[0].plot(t, column("theta2_short_rad"), label="Pendulum (upright error)")
    axes[0].plot(t, column("w_rad"), "--", label="Reference")
    axes[1].plot(t, column("omega1_rad_s"), label="Arm")
    axes[1].plot(t, column("omega2_rad_s"), label="Pendulum")
    axes[2].step(t, column("i_des_A"), where="post", label="Requested")
    axes[2].plot(t, column("current_A"), label="Measured")
    for ax, label in zip(axes, ("Angle (rad)", "Angular velocity (rad/s)", "Motor current (A)")):
        ax.set_ylabel(label)
        ax.grid()
        ax.legend(loc="best")
    axes[-1].set_xlabel("Time (s)")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", default=CSV, help="recording from main.py")
    args = parser.parse_args()
    try:
        plot(args.csv)
    except (OSError, ValueError) as error:
        raise SystemExit(f"Cannot plot {args.csv} ({error})") from error
