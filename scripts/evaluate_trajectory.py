#!/usr/bin/env python3
"""Compare estimated trajectory with ground truth."""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def load_traj(path):
    t, xyz, quat = [], [], []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            t.append(float(row["timestamp"]))
            xyz.append([float(row[axis]) for axis in ("x", "y", "z")])
            quat.append([float(row[axis]) for axis in ("qx", "qy", "qz", "qw")])
    return np.array(t), np.array(xyz), np.array(quat)


def interpolate(t_src, x_src, t_query):
    out = np.zeros((len(t_query), x_src.shape[1]))
    for i in range(x_src.shape[1]):
        out[:, i] = np.interp(t_query, t_src, x_src[:, i])
    return out


def position_errors(estimated, ground_truth):
    t_est, p_est, _ = load_traj(estimated)
    t_gt, p_gt, _ = load_traj(ground_truth)
    reference = interpolate(t_gt, p_gt, t_est)
    return t_est, np.linalg.norm(p_est - reference, axis=1)


def summarize_errors(distances):
    # Both trajectories use the same world frame, so ATE needs no Sim(3) alignment.
    rmse = float(np.sqrt(np.mean(distances**2)))
    return {
        "rmse_m": rmse,
        "ate_rmse_m": rmse,
        "mae_m": float(np.mean(distances)),
        "final_error_m": float(distances[-1]) if len(distances) else float("nan"),
    }


def write_metrics(path, errors, samples):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["metric", "value"])
        writer.writerows((name, f"{value:.6f}") for name, value in errors.items())
        writer.writerow(["samples", samples])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--estimated", default="output/estimated_trajectory.csv")
    parser.add_argument("--gt", default="output/ground_truth.csv")
    parser.add_argument("--out", default="results/position_error.png")
    parser.add_argument("--metrics", default="results/metrics.csv")
    args = parser.parse_args()

    timestamps, distances = position_errors(args.estimated, args.gt)
    errors = summarize_errors(distances)
    write_metrics(args.metrics, errors, len(distances))

    fig, ax = plt.subplots(figsize=(5, 3.5))
    ax.plot(timestamps, distances)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("error (m)")
    ax.set_title("Position error")
    ax.grid(True)
    fig.tight_layout()
    fig.savefig(args.out, dpi=120)

    print(f"RMSE      : {errors['rmse_m']:.4f} m")
    print(f"ATE RMSE  : {errors['ate_rmse_m']:.4f} m")
    print(f"MAE       : {errors['mae_m']:.4f} m")
    print(f"final err : {errors['final_error_m']:.4f} m")
    print("wrote", args.out)
    print("wrote", args.metrics)


if __name__ == "__main__":
    main()
