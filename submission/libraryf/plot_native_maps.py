#!/usr/bin/env python3
"""Plot native PCDs with shared axes, identical cropping and no registration."""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import Normalize
from matplotlib.ticker import MaxNLocator

from pcd_io import read_pcd_xyz, sample


LABELS = ("Official baseline (9eb9f93)", "LibraryF submission")
ROOF_X = (-16, 121)
ROOF_Y = (-235, -103)
SECTION_X = (-8, 41)
SECTION_Y = (-3, 1)


def window(points, x, y):
    return points[(points[:, 0] >= x[0]) & (points[:, 0] <= x[1])
                  & (points[:, 1] >= y[0]) & (points[:, 1] <= y[1])]


def draw(clouds, x, vertical, v, color, norm, title, xlabel, ylabel, colorlabel, output):
    fig, axes = plt.subplots(1, 2, figsize=(9.4, 4.1), sharex=True, sharey=True,
                             layout="constrained")
    for axis, points, label in zip(axes, clouds, LABELS):
        dots = axis.scatter(points[:, 0], points[:, vertical], c=points[:, color],
                            cmap="viridis", norm=norm, s=0.65, linewidths=0,
                            rasterized=True)
        axis.set(title=label, xlabel=xlabel, xlim=x, ylim=v, aspect="equal")
        axis.xaxis.set_major_locator(MaxNLocator(6))
        axis.grid(alpha=0.17)
        axis.set_axisbelow(True)
    axes[0].set_ylabel(ylabel)
    fig.suptitle(title, fontsize=13, fontweight="semibold")
    fig.colorbar(dots, ax=axes, fraction=0.045, pad=0.02, label=colorlabel)
    fig.savefig(output, dpi=220)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    clouds = [read_pcd_xyz(path) for path in (args.baseline, args.candidate)]

    roof = [sample(window(points, ROOF_X, ROOF_Y), 360_000, seed=19)
            for points in clouds]
    z = np.concatenate(roof)[:, 2]
    draw(roof, ROOF_X, 1, ROOF_Y, 2, Normalize(*np.quantile(z, [0.02, 0.98])),
         "LibraryF roof | native XY", "Map X (m)", "Map Y (m)", "Map Z (m)",
         args.output / "roof-top.png")

    section = [window(points, SECTION_X, SECTION_Y) for points in clouds]
    z = np.concatenate(section)[:, 2]
    height = (np.floor(z.min()), np.ceil(z.max()))
    draw(section, SECTION_X, 2, height, 1, Normalize(*SECTION_Y),
         "Upper revisit | native XZ section, -3 <= Y <= 1 m",
         "Map X (m)", "Map Z (m)", "Map Y (m)", args.output / "upper-side.png")


if __name__ == "__main__":
    main()
