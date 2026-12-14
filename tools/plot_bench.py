#!/usr/bin/env python3
"""Chart the benchmark CSV written by cfp_bench.

Usage:
  python3 tools/plot_bench.py results/bench_construction_site_32.csv docs/img/benchmark.png

Needs matplotlib. Three small charts share the x axis (robots) and each has
its own single y axis: share of task sets solved, median planning time, and
how many extra steps prioritized planning's plans take compared with CBS's
optimal ones (only where both solved).
"""
import csv
import statistics
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

SERIES = {"cbs": ("CBS (optimal)", "#257de0"), "prioritized": ("Prioritized planning", "#f47230")}
TEXT, MUTED, GRID = "#191919", "#666666", "#e6e6e6"


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    rows = list(csv.DictReader(open(sys.argv[1])))
    site = rows[0]["map"]
    by = defaultdict(list)
    for r in rows:
        by[(r["algorithm"], int(r["robots"]))].append(r)
    counts = sorted({int(r["robots"]) for r in rows})

    plt.rcParams.update({"font.size": 10, "text.color": TEXT, "axes.labelcolor": MUTED,
                         "xtick.color": MUTED, "ytick.color": MUTED, "axes.edgecolor": GRID})
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.0))

    def style(ax, title, ylabel):
        ax.set_title(title, loc="left", fontsize=11, color=TEXT, fontweight="bold")
        ax.set_xlabel("robots")
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        ax.set_xticks(counts)

    # 1) Success rate
    ax = axes[0]
    for alg, (name, colour) in SERIES.items():
        ys = [100 * sum(int(r["solved"]) for r in by[(alg, k)]) / len(by[(alg, k)]) for k in counts]
        ax.plot(counts, ys, color=colour, linewidth=2, marker="o", markersize=4, label=name)
    ax.set_ylim(-5, 105)
    style(ax, "Task sets solved", "% solved")

    # 2) Median planning time (failures count at the time limit)
    ax = axes[1]
    limit_ms = max(float(r["runtime_ms"]) for r in rows if r["algorithm"] == "cbs")
    for alg, (name, colour) in SERIES.items():
        ys = [statistics.median(float(r["runtime_ms"]) for r in by[(alg, k)]) for k in counts]
        ax.plot(counts, ys, color=colour, linewidth=2, marker="o", markersize=4)
    ax.set_yscale("log")
    ax.axhline(limit_ms, color=MUTED, linewidth=1, linestyle=(0, (4, 3)))
    ax.annotate(f"CBS time limit ({limit_ms / 1000:.0f} s)", (counts[0], limit_ms), xytext=(0, -13),
                textcoords="offset points", color=MUTED, fontsize=9)
    style(ax, "Median planning time", "milliseconds (log scale)")

    # 3) Extra steps of prioritized plans over the CBS optimum
    ax = axes[2]
    xs, ys = [], []
    for k in counts:
        cbs = {r["instance"]: int(r["sum_of_costs"]) for r in by[("cbs", k)] if r["solved"] == "1"}
        pp = {r["instance"]: int(r["sum_of_costs"]) for r in by[("prioritized", k)] if r["solved"] == "1"}
        both = [i for i in cbs if i in pp]
        if both:
            xs.append(k)
            ys.append(100 * statistics.mean((pp[i] - cbs[i]) / cbs[i] for i in both))
    ax.bar(xs, ys, width=2.2, color=SERIES["prioritized"][1])
    style(ax, "Extra travel in prioritized plans", "% more total steps than CBS")
    ax.annotate("only task sets both solved", (0.02, 0.98), xycoords="axes fraction", ha="left", va="top",
                color=MUTED, fontsize=9)

    fig.legend(handles=axes[0].get_lines(), loc="upper center", ncol=2, frameon=False,
               bbox_to_anchor=(0.5, 1.02))
    per_count = len(by[("cbs", counts[0])])
    fig.suptitle(f"{site}: {per_count} random task sets per robot count", y=0.93, x=0.01, ha="left",
                 fontsize=9, color=MUTED)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(sys.argv[2], dpi=150)
    print("wrote", sys.argv[2])


if __name__ == "__main__":
    main()
