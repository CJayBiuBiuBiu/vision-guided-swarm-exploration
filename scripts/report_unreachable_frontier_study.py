"""Summarise the paired coverage and A* failure audit."""

import argparse
import json
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from run_matched_vision_training import csv_rows, write_csv
from run_unreachable_frontier_study import MODES, schedule


COUNTS = ("pathless_waypoint_attempts", "pathless_waypoints_issued",
          "unreachable_selection_rejections", "unreachable_replan_rejections",
          "goals_reached", "stuck_events", "near_collision_events",
          "published_corner_crossings")


def case_name(row, mode_key):
    return f"{row['scene']}_{row['environment_seed']}_{row[mode_key]}"


def summarize(rows, mode_key, modes, counts):
    for mode in modes:
        arm = [row for row in rows if row[mode_key] == mode]
        yield dict(
            mode=mode, runs=len(arm),
            coverage_mean_pct=mean(float(row["coverage_pct"]) for row in arm),
            path_mean_m=mean(float(row["path_m"]) for row in arm),
            reached_90=sum(bool(row["time_to_90_s"]) for row in arm),
            reached_97=sum(bool(row["time_to_97_s"]) for row in arm),
            **{key: sum(int(row[key]) for row in arm) for key in counts},
        )


def report(runs, rows, output, mode_key, modes, counts, labels, figure_stem):
    plt.rcParams.update({"axes.grid": False, "axes.spines.top": False,
                         "axes.spines.right": False, "pdf.fonttype": 42})
    pairs = list(zip(rows[::2], rows[1::2]))
    figure, axes = plt.subplots(1, len(pairs), figsize=(10, 3.5), sharey=True)
    deltas = []
    for axis, pair in zip(axes, pairs):
        by_mode = {row[mode_key]: row for row in pair}
        control, treatment = (by_mode[mode] for mode in modes)
        deltas.append(dict(
            seed=control["environment_seed"],
            **{f"{key}_delta": round(float(treatment[key]) - float(control[key]), 6)
               for key in ("coverage_pct", "path_m", *counts)},
        ))
        for mode, color, label in zip(modes, ("#345D85", "#50816C"), labels):
            row = by_mode[mode]
            marker = json.loads((runs / f"{case_name(row, mode_key)}.complete.json").read_text())
            trace = csv_rows(runs / marker["directory"] / "metrics.csv")
            axis.step([float(sample["elapsed_sim_s"]) for sample in trace],
                      [float(sample["coverage_pct"]) for sample in trace],
                      where="post", color=color, label=label)
        axis.set(title=f"Seed {control['environment_seed']}", xlabel="Simulation time (s)",
                 xlim=(0, float(control["horizon"])), ylim=(0, 100))
        axis.axhline(90, color="#777777", linestyle=":", linewidth=1)
    axes[0].set_ylabel("Coverage (%)")
    handles, labels = axes[0].get_legend_handles_labels()
    figure.legend(handles, labels, loc="upper center", ncol=2, frameon=False)
    figure.tight_layout(rect=(0, 0, 1, 0.89))
    for extension in ("png", "pdf"):
        with (output / f"{figure_stem}.{extension}").open("xb") as stream:
            figure.savefig(stream, format=extension, dpi=220)
    plt.close(figure)
    write_csv(output / "paired_deltas.csv", deltas)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--study", choices=("frontier", "progress"), default="frontier")
    args = parser.parse_args()
    if args.study == "progress":
        from run_recheck_progress_study import MODES as progress_modes, schedule as progress_schedule

        expected, _ = progress_schedule("formal")
        mode_key = "recheck_progress_mode"
        modes = progress_modes
        counts = ("progress_extensions", "progress_extended_goals", "progress_extended_goals_reached",
                  "goals_reached", "stuck_events", "near_collision_events",
                  "published_corner_crossings", "robots_crossing")
        labels = ("Fixed recheck limit", "Progress-based extension")
        figure_stem = "recheck_progress_coverage"
    else:
        expected, _ = schedule("formal")
        mode_key = "unreachable_frontier_mode"
        modes, counts = MODES, COUNTS
        labels = ("Corner-aware", "Corner-aware + cooldown")
        figure_stem = "unreachable_frontier_coverage"
    manifest = json.loads((args.runs / "experiment_manifest.json").read_text())
    rows = csv_rows(args.runs / "summary.csv")
    if (manifest["runs"] != expected or len(rows) != len(expected)
            or any(any(row[key] != str(value) for key, value in case.items())
                   for row, case in zip(rows, expected))):
        raise ValueError("Run summary differs from the planned pairs")
    args.output.mkdir(parents=True, exist_ok=False)
    write_csv(args.output / "group_summary.csv", list(summarize(rows, mode_key, modes, counts)))
    report(args.runs, rows, args.output, mode_key, modes, counts, labels, figure_stem)


if __name__ == "__main__":
    main()
