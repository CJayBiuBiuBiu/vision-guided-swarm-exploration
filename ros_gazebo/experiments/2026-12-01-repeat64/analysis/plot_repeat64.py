"""Plot coverage trajectories for the fixed-checkpoint repeatability study."""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from run_matched_vision_training import csv_rows
from summarize_repeat64 import identify, read_runs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("original", type=Path)
    parser.add_argument("earlier_retest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    styles = {
        "Original": (args.original, "aligned_64", "#666666", "--"),
        "Earlier retest": (args.earlier_retest, "aligned_64", "#A65422", ":"),
        "New repeat 1": (args.runs, "repeat_1", "#305A91", "-"),
        "New repeat 2": (args.runs, "repeat_2", "#36745F", "-"),
    }
    plt.rcParams.update({"axes.grid": False, "axes.spines.top": False,
                         "axes.spines.right": False, "pdf.fonttype": 42})
    fig, axes = plt.subplots(2, 3, figsize=(11.4, 6.8), sharex=True, sharey=True)
    maps = {"staggered_pocket": "Staggered pocket", "offset_switchback": "Offset switchback"}
    seeds = (62600, 62601, 62602)
    for label, (root, name, color, line) in styles.items():
        runs = {identify(run)[:2]: (run, directory) for run, directory in read_runs(root, (name,))}
        for i, (scene, title) in enumerate(maps.items()):
            for j, seed in enumerate(seeds):
                run, directory = runs[seed, scene]
                axis = axes[i, j]
                data = csv_rows(directory / "metrics.csv")
                axis.step([float(r["elapsed_sim_s"]) for r in data],
                          [float(r["coverage_pct"]) for r in data], where="post",
                          color=color, linestyle=line, linewidth=1.65, label=label)
                if run["first_crossing_s"] is not None:
                    axis.plot(run["first_crossing_s"], run["coverage_at_crossing_pct"],
                              "o", color=color, markersize=4)
                axis.set_title(f"{title} · seed {seed}")
    for axis in axes.flat:
        axis.axhline(90, color="#999999", linewidth=0.75, linestyle=":")
        axis.set_xlim(0, 120)
        axis.set_ylim(0, 100)
    for axis in axes[:, 0]:
        axis.set_ylabel("Coverage (%)")
    for axis in axes[-1, :]:
        axis.set_xlabel("Simulation time (s)")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=4, frameon=False)
    fig.tight_layout(rect=[0, 0.01, 1, 0.92])
    for suffix in ("pdf", "png"):
        with (args.output / f"repeat_coverage.{suffix}").open("xb") as stream:
            fig.savefig(stream, format=suffix, dpi=220)
    plt.close(fig)


if __name__ == "__main__":
    main()
