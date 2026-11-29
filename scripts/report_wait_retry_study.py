"""Summarize paired frontier retry and exploration outcomes."""

import argparse
import json
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from run_matched_vision_training import csv_rows, write_csv
from run_wait_retry_study import MODES, schedule


SUM_FIELDS = ("wait_retry_failures", "wait_retry_cooldown_candidates", "wait_retry_activations",
              "wait_retry_quick_reassignments", "stuck_events", "near_collision_events", "robots_crossing")


def group_summary(rows):
    for group in dict.fromkeys(["all", *(row["layout_group"] for row in rows)]):
        for mode in MODES:
            arm = [row for row in rows if row["wait_retry_mode"] == mode
                   and (group == "all" or row["layout_group"] == group)]
            yield dict(layout_group=group, mode=mode, runs=len(arm),
                       mean_coverage_pct=mean(float(row["coverage_pct"]) for row in arm),
                       mean_path_m=mean(float(row["path_m"]) for row in arm),
                       reached_90=sum(bool(row["time_to_90_s"]) for row in arm),
                       **{field: sum(int(row[field]) for row in arm) for field in SUM_FIELDS})


def paired_results(rows):
    pairs = {}
    for row in rows:
        key = row["scene"], row["environment_seed"], row["layout_group"]
        pairs.setdefault(key, {})[row["wait_retry_mode"]] = row
    for (scene, seed, group), arms in pairs.items():
        observe, cooldown = (arms[mode] for mode in MODES)
        yield dict(scene=scene, seed=seed, layout_group=group,
                   **{field + "_delta": round(float(cooldown[field]) - float(observe[field]), 6)
                      for field in ("coverage_pct", "path_m", *SUM_FIELDS)})


def plot(rows, output):
    plt.rcParams.update({"axes.grid": False, "axes.spines.top": False,
                         "axes.spines.right": False, "pdf.fonttype": 42})
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.5))
    baseline = [row for row in rows if row["wait_retry_mode"] == MODES[0]]
    labels = [row["environment_seed"] + ("*" if row["layout_group"] == "holdout" else "")
              for row in baseline]
    fields = ("coverage_pct", "wait_retry_quick_reassignments", "stuck_events")
    for index, mode in enumerate(MODES):
        arm = [row for row in rows if row["wait_retry_mode"] == mode]
        positions = [position + (index - 0.5) * 0.30 for position in range(len(arm))]
        for axis, field in zip(axes, fields):
            axis.bar(positions, [float(row[field]) for row in arm], width=0.28,
                     color=("#345D85", "#50816C")[index], label=("Observe", "Cooldown")[index])
    for axis, ylabel in zip(axes, ("Final coverage (%)", "Rapid nearby retries", "Stuck reports")):
        axis.set_xticks(range(len(labels)))
        axis.set_xticklabels(labels)
        axis.set_xlabel("Matched seed" + (" (* holdout)" if any("*" in label for label in labels) else ""))
        axis.set_ylabel(ylabel)
    axes[0].set_ylim(0, 100)
    handles, legend = axes[0].get_legend_handles_labels()
    fig.legend(handles, legend, loc="upper center", ncol=2, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    for extension in ("png", "pdf"):
        with (output / f"wait_retry_comparison.{extension}").open("xb") as stream:
            fig.savefig(stream, format=extension, dpi=220)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--stage", choices=("smoke", "formal"), default="formal")
    args = parser.parse_args()
    planned, _ = schedule(args.stage)
    manifest = json.loads((args.runs / "experiment_manifest.json").read_text())
    rows = csv_rows(args.runs / "summary.csv")
    if (manifest["runs"] != planned or len(rows) != len(planned)
            or any(any(row[key] != str(value) for key, value in expected.items())
                   for row, expected in zip(rows, planned))):
        raise ValueError("Summary does not match the locked schedule")
    args.output.mkdir(parents=True, exist_ok=False)
    write_csv(args.output / "group_summary.csv", list(group_summary(rows)))
    write_csv(args.output / "paired_deltas.csv", list(paired_results(rows)))
    plot(rows, args.output)


if __name__ == "__main__":
    main()
