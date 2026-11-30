"""Report paired coverage and occupied-corner checks from audited runs."""

import argparse
import json
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from run_corner_path_study import MODES, schedule
from run_matched_vision_training import csv_rows, write_csv


TOTALS = ("published_corner_crossings", "path_snapshots_with_occupied_corner",
          "stuck_events", "near_collision_events", "robots_crossing")


def summarize(rows):
    for mode in MODES:
        arm = [row for row in rows if row["waypoint_visibility_mode"] == mode]
        yield dict(mode=mode, runs=len(arm), coverage_mean_pct=mean(float(row["coverage_pct"]) for row in arm),
                   runs_crossing=sum(int(row["robots_crossing"]) > 0 for row in arm),
                   reached_90=sum(bool(row["time_to_90_s"]) for row in arm),
                   **{field: sum(int(row[field]) for row in arm) for field in TOTALS})


def report(runs, rows, output):
    plt.rcParams.update({"axes.grid": False, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42})
    pairs = list(zip(rows[::2], rows[1::2]))
    figure, axes = plt.subplots(1, len(pairs), figsize=(11, 4), sharey=True)
    deltas = []
    for axis, pair in zip(axes, pairs):
        by_mode = {row["waypoint_visibility_mode"]: row for row in pair}
        standard, guarded = (by_mode[mode] for mode in MODES)
        seed = standard["environment_seed"]
        deltas.append(dict(seed=seed, **{
            field + "_delta": round(float(guarded[field]) - float(standard[field]), 6)
            for field in ("coverage_pct", "path_m", *TOTALS)}))
        for mode, color, label in zip(MODES, ("#345D85", "#50816C"), ("Standard", "Corner-aware")):
            row = by_mode[mode]
            name = f"{row['scene']}_{seed}_{mode}"
            marker = json.loads((runs / (name + ".complete.json")).read_text())
            trace = csv_rows(runs / marker["directory"] / "metrics.csv")
            axis.step([float(sample["elapsed_sim_s"]) for sample in trace],
                      [float(sample["coverage_pct"]) for sample in trace], where="post",
                      color=color, label=label)
        axis.set(title=f"Seed {seed}", xlabel="Simulation time (s)", xlim=(0, 120), ylim=(0, 100))
        axis.axhline(90, color="#777777", linestyle=":", linewidth=1)
    axes[0].set_ylabel("Coverage (%)")
    handles, labels = axes[0].get_legend_handles_labels()
    figure.legend(handles, labels, loc="upper center", ncol=2, frameon=False)
    figure.tight_layout(rect=(0, 0, 1, 0.91))
    for extension in ("png", "pdf"):
        with (output / f"corner_path_coverage.{extension}").open("xb") as stream:
            figure.savefig(stream, format=extension, dpi=220)
    plt.close(figure)
    write_csv(output / "paired_deltas.csv", deltas)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    planned, _ = schedule("formal")
    manifest = json.loads((args.runs / "experiment_manifest.json").read_text())
    rows = csv_rows(args.runs / "summary.csv")
    if (manifest["runs"] != planned or len(rows) != len(planned)
            or any(any(row[key] != str(value) for key, value in cfg.items()) for row, cfg in zip(rows, planned))):
        raise ValueError("Run summary differs from the planned pairs")
    args.output.mkdir(parents=True, exist_ok=False)
    write_csv(args.output / "group_summary.csv", list(summarize(rows)))
    report(args.runs, rows, args.output)


if __name__ == "__main__":
    main()
