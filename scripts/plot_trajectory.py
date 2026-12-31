#!/usr/bin/env python3
"""Plot trajectory and map."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def load_xyz(path):
    t, xyz = [], []
    with open(path) as f:
        next(f, None)  # Skip the header.
        for line in f:
            parts = line.strip().split(",")
            t.append(float(parts[0]))
            xyz.append([float(parts[i]) for i in (1, 2, 3)])
    return np.array(t), np.array(xyz)


def save_xy_plot(ax, title, path):
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(title)
    ax.axis("equal")
    ax.grid(True)
    ax.figure.tight_layout()
    ax.figure.savefig(path, dpi=120)
    print("wrote", path)


def plot_trajectory(estimated, ground_truth, output):
    _, ax = plt.subplots(figsize=(5, 4))
    if Path(estimated).exists():
        _, positions = load_xyz(estimated)
        ax.plot(positions[:, 0], positions[:, 1], label="estimated")
    if Path(ground_truth).exists():
        _, positions = load_xyz(ground_truth)
        ax.plot(positions[:, 0], positions[:, 1], "--", label="ground truth")
    ax.legend()
    Path(output).parent.mkdir(parents=True, exist_ok=True)
    save_xy_plot(ax, "Trajectory", output)


def plot_map(path, output):
    points = np.loadtxt(path, delimiter=",", skiprows=1)
    if points.ndim == 1:
        points = points.reshape(1, -1)
    # Fall back to the full map when no points lie in the height band.
    keep = (points[:, 2] > 0.4) & (points[:, 2] < 2.4)
    if np.any(keep):
        points = points[keep]

    _, ax = plt.subplots(figsize=(5, 4))
    ax.scatter(points[:, 0], points[:, 1], s=1, c="tab:blue")
    save_xy_plot(ax, "Map", output)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--estimated", default="output/estimated_trajectory.csv")
    parser.add_argument("--gt", default="output/ground_truth.csv")
    parser.add_argument("--out", default="results/trajectory.png")
    parser.add_argument("--map", default="output/map_xy.csv")
    parser.add_argument("--map-out", default="results/map.png")
    args = parser.parse_args()

    plot_trajectory(args.estimated, args.gt, args.out)
    if Path(args.map).exists():
        plot_map(args.map, args.map_out)


if __name__ == "__main__":
    main()
