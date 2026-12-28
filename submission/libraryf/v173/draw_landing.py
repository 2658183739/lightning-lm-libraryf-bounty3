"""Plot the same loss130.py run for two versions against their own clean controls.

    python3 draw_landing.py old/loss130.csv new/loss130.csv landing.png [--pdf]

Requires Matplotlib and a Chinese font. Set FIG_FONT to override auto-detection.
"""
import argparse
import csv
import math
import os
from pathlib import Path

import matplotlib as mpl

mpl.use("Agg")
from matplotlib import font_manager as fm
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator


def chinese_font():
    choices = [
        os.getenv("FIG_FONT"),
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
        Path(os.getenv("WINDIR", "C:/Windows")) / "Fonts/msyh.ttc",
        "/mnt/c/Windows/Fonts/msyh.ttc",
    ]
    for path in choices:
        if path and Path(path).is_file():
            fm.fontManager.addfont(str(path))
            return fm.FontProperties(fname=str(path)).get_name()
    available = {font.name for font in fm.fontManager.ttflist}
    for name in ("Noto Sans CJK SC", "Microsoft YaHei", "Noto Sans CJK JP", "SimHei"):
        if name in available:
            return name
    raise RuntimeError("请将 FIG_FONT 设为 Noto Sans CJK 或微软雅黑字体文件路径")


def read(path):
    rows = []
    with path.open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            t, tilt, d3, write = (float(row[k]) for k in ("dt_s", "tilt_diff_deg", "d3", "write"))
            if not all(math.isfinite(x) for x in (t, tilt, d3, write)):
                raise ValueError(f"{path} 有非有限值")
            if t < -1e-5:  # The last pre-outage frame is outside this plot.
                continue
            if tilt < 0 or d3 < 0 or write not in (0, 1) or (rows and t <= rows[-1][0]):
                raise ValueError(f"{path} 的偏差、写入标志或时间顺序异常")
            rows.append((max(t, 0), tilt, d3, write))
    if len(rows) < 2:
        raise ValueError(f"{path} 缺少恢复后的样本")
    return rows, next((r for r in rows if r[3]), None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old", type=Path)
    parser.add_argument("new", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--labels", nargs=2, default=("v1.72", "v1.73"))
    parser.add_argument("--pdf", action="store_true", help="另存同名矢量 PDF")
    args = parser.parse_args()
    data = [read(p) for p in (args.old, args.new)]
    if args.old.resolve() == args.new.resolve():
        args.labels = ("排版自测 A", "排版自测 B")
    mpl.rcParams.update({
        "font.family": chinese_font(), "font.size": 8, "axes.unicode_minus": False,
        "text.color": "#163142", "axes.labelcolor": "#3D5363", "axes.edgecolor": "#A7B9C3",
        "xtick.color": "#3D5363", "ytick.color": "#3D5363", "axes.linewidth": .7,
        # Matplotlib 3.5 cannot subset TTCs with its Type 42 backend.
        "axes.spines.top": False, "axes.spines.right": False, "pdf.fonttype": 3,
    })
    fig, axes = plt.subplots(1, 2, figsize=(7.1, 3.0))
    fig.subplots_adjust(left=.066, right=.977, top=.787, bottom=.266, wspace=.188)
    styles = [("#C65300", (0, (4, 2)), "s", 5.1), ("#0072B2", "-", "o", 4.2)]
    handles = []
    end = math.ceil(max(rows[-1][0] for rows, _ in data))
    for name, (rows, first), (color, line, marker, size) in zip(args.labels, data, styles):
        time = [r[0] for r in rows]
        note = f"首次写图 {first[0]:.2f} 秒" if first else "窗口内未写图"
        style = dict(color=color, ls=line, lw=1.3)
        point = dict(marker=marker, ms=size, mec=color, mfc="white" if marker == "s" else color)
        handles.append(Line2D([], [], label=f"{name}   {note}", **style, **(point if first else {})))
        for j, ax in enumerate(axes, 1):
            # Draw dashes above the solid line so equal segments remain visible.
            ax.plot(time, [r[j] for r in rows], **style, zorder=4 if marker == "s" else 3)
            if first:
                ax.axvline(first[0], color=color, ls=":", lw=.95, alpha=.82, zorder=1)
                ax.plot(first[0], first[j], **point, zorder=5, clip_on=False)
    for j, (ax, title) in enumerate(zip(axes, ("(a)  倾角差（°）", "(b)  三维位置偏差（米）")), 1):
        ax.set_title(title, fontsize=9.5, loc="left", pad=5)
        ax.set_xlabel("恢复后时间（秒）", labelpad=3)
        ax.set_xlim(0, end)
        ax.set_ylim(0, max(.01, 1.12 * max(r[j] for rows, _ in data for r in rows)))
        ax.xaxis.set_major_locator(MaxNLocator(nbins=5, steps=[1, 2, 3, 5, 10]))
        ax.yaxis.set_major_locator(MaxNLocator(nbins=5))
        ax.tick_params(length=2.7, width=.65, pad=2.7)
        ax.grid(axis="y", color="#E0E7EB", lw=.55)
        ax.set_axisbelow(True)
    fig.legend(handles=handles, ncol=2, loc="upper center", bbox_to_anchor=(.5, .996),
               frameon=False, handlelength=2.6, columnspacing=3, fontsize=8.5)
    fig.text(.5, .043, "同一次雷达与 IMU 联合断流 6.8 秒（loss130）。各版本以各自的完整输入回放为对照，非真值。",
             fontsize=7.6, color="#3D5363", ha="center")
    fig.savefig(args.output, dpi=300)
    if args.pdf and args.output.suffix.lower() != ".pdf":
        fig.savefig(args.output.with_suffix(".pdf"))
    plt.close(fig)


if __name__ == "__main__":
    main()
