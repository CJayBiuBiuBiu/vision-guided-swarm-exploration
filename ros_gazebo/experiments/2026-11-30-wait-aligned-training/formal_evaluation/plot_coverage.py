"""Plot matched endpoint coverage for each training lineage and held-out layout."""

import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

source = Path(sys.argv[1])
output = Path(sys.argv[2])
with source.open() as stream:
    rows = list(csv.DictReader(stream))
models = ("legacy_32", "aligned_32", "aligned_64")
labels = ("Archived\n32 updates", "Aligned\n32 updates", "Aligned\n64 updates")
layouts = {"staggered_pocket": "Staggered pocket", "offset_switchback": "Offset switchback"}
seeds = (62600, 62601, 62602)
measurements = {(row["scene"], int(row["seed"]), row["case_label"]): float(row["coverage_pct"])
                for row in rows}
assert len(rows) == len(measurements) == len(models) * len(layouts) * len(seeds)
plt.rcParams.update({"axes.grid": False, "axes.spines.top": False, "axes.spines.right": False,
                     "pdf.fonttype": 42})
fig, axes = plt.subplots(1, 2, figsize=(8.3, 4), sharey=True)
for axis, (layout, title) in zip(axes, layouts.items()):
    for seed, color, marker in zip(seeds, ("#305A91", "#A65422", "#36745F"), ("o", "s", "^")):
        y = [measurements[layout, seed, model] for model in models]
        axis.plot(range(3), y, color=color, marker=marker, linewidth=1.6,
                  markersize=6, label=f"Training seed {seed}")
    axis.axhline(90, color="#666666", linewidth=1, linestyle=":")
    axis.set_title(title)
    axis.set_xticks(range(3))
    axis.set_xticklabels(labels)
    axis.set_ylim(0, 100)
    axis.set_xlim(-0.16, 2.16)
axes[0].set_ylabel("Coverage at 120 s (%)")
handles, legend = axes[0].get_legend_handles_labels()
fig.legend(handles, legend, loc="upper center", ncol=3, frameon=False)
fig.tight_layout(rect=(0, 0, 1, 0.90))
for suffix in ("pdf", "png"):
    with (output / f"matched_endpoint_coverage.{suffix}").open("xb") as stream:
        fig.savefig(stream, format=suffix, dpi=220)
plt.close(fig)
