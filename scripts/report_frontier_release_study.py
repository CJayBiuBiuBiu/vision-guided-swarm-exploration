"""Summarize matched coverage and candidate starvation across frontier release runs."""

import argparse
import json
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from run_frontier_release_study import MODES, schedule
from run_matched_vision_training import csv_rows, write_csv
from run_policy_goal_retention import read_json_lines


TOTALS = ("frontier_starved_s", "frontier_release_opportunity_s", "frontier_release_applied_s",
          "frontier_release_assignments", "stuck_events", "near_collision_events", "robots_crossing")


def condition_summary(rows):
    for group in dict.fromkeys(["all", *(row["layout_group"] for row in rows)]):
        for mode in MODES:
            arm = [row for row in rows if row["frontier_release_mode"] == mode
                   and (group == "all" or row["layout_group"] == group)]
            yield dict(layout_group=group, mode=mode, runs=len(arm),
                       coverage_mean_pct=mean(float(row["coverage_pct"]) for row in arm),
                       path_mean_m=mean(float(row["path_m"]) for row in arm),
                       crossed_runs=sum(int(row["robots_crossing"]) > 0 for row in arm),
                       reached_90=sum(bool(row["time_to_90_s"]) for row in arm),
                       **{field: round(sum(float(row[field]) for row in arm), 6) for field in TOTALS})


def matched_deltas(pairs):
    for pair in pairs:
        by_mode = {row["frontier_release_mode"]: row for row in pair}
        observe, narrow = (by_mode[mode] for mode in MODES)
        yield dict(scene=observe["scene"], seed=observe["environment_seed"], layout_group=observe["layout_group"],
                   **{field + "_delta": round(float(narrow[field]) - float(observe[field]), 6)
                      for field in ("coverage_pct", "path_m", *TOTALS)})


def released_assignments(runs, rows):
    for row in rows:
        if int(row["frontier_release_assignments"]) == 0:
            continue
        name = "_".join((row["scene"], row["environment_seed"], row["frontier_release_mode"]))
        marker = json.loads((runs / (name + ".complete.json")).read_text())
        trace = read_json_lines(runs / marker["directory"] / "decisions.jsonl")
        outcomes = {event["attempt_id"]: event for event in trace if event["event"] == "outcome"}
        pool = None
        restored = 0
        for event in trace:
            if event["event"] == "frontier_pool":
                pool = event
            elif event["event"] == "assigned" and pool is not None and pool["applied"]:
                ending = outcomes[event["attempt_id"]]
                x, y = event["selected_xy"]
                restored += 1
                yield dict(run=name, robot=event["robot"], attempt_id=event["attempt_id"],
                           start_s=event["elapsed_sim_s"], target_x_m=x, target_y_m=y,
                           candidates=pool["narrow_candidates"], outcome=ending["outcome"],
                           end_s=ending["elapsed_sim_s"])
        if restored != int(row["frontier_release_assignments"]):
            raise ValueError(f"Released assignment count differs for {name}")


def plot(runs, pairs, output):
    plt.rcParams.update({"axes.grid": False, "axes.spines.top": False,
                         "axes.spines.right": False, "pdf.fonttype": 42})
    columns = min(2, len(pairs))
    fig, axes = plt.subplots(len(pairs) // columns, columns, figsize=(5 * columns, 3 * len(pairs) / columns),
                             squeeze=False, sharex=True, sharey=True)
    colors = dict(zip(MODES, ("#345D85", "#50816C")))
    labels = dict(zip(MODES, ("Standard radius", "Adaptive radius")))
    for ax, pair in zip(axes.flat, pairs):
        for row in sorted(pair, key=lambda row: MODES.index(row["frontier_release_mode"])):
            mode = row["frontier_release_mode"]
            name = "_".join((row["scene"], row["environment_seed"], mode))
            marker = json.loads((runs / (name + ".complete.json")).read_text())
            trace = csv_rows(runs / marker["directory"] / "metrics.csv")
            ax.step([float(sample["elapsed_sim_s"]) for sample in trace],
                    [float(sample["coverage_pct"]) for sample in trace], where="post",
                    color=colors[mode], linewidth=1.8, label=labels[mode])
        row = pair[0]
        title = f"{row['scene'].replace('_', ' ').title()} · {row['environment_seed']}"
        ax.set_title(title + (" (holdout)" if row["layout_group"] == "holdout" else ""))
        ax.set(xlim=(0, 120), ylim=(0, 100))
    handles, legend = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, legend, loc="upper center", ncol=2, frameon=False)
    fig.text(0.5, 0.02, "Simulation time (s)", ha="center")
    fig.text(0.02, 0.5, "Coverage (%)", rotation=90, va="center")
    fig.tight_layout(rect=(0.045, 0.045, 1, 0.92))
    for extension in ("png", "pdf"):
        with (output / f"frontier_release_coverage.{extension}").open("xb") as stream:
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
    pairs = list(zip(rows[::2], rows[1::2]))
    args.output.mkdir(parents=True, exist_ok=False)
    write_csv(args.output / "group_summary.csv", list(condition_summary(rows)))
    write_csv(args.output / "paired_deltas.csv", list(matched_deltas(pairs)))
    restored = list(released_assignments(args.runs, rows))
    if restored:
        write_csv(args.output / "released_assignments.csv", restored)
    plot(args.runs, pairs, args.output)


if __name__ == "__main__":
    main()
