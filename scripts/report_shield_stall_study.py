"""Summarize paired outcomes and active time stopped by the forward laser shield."""

import argparse
from collections import defaultdict
import json
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from run_matched_vision_training import csv_rows, write_csv
from run_policy_goal_retention import read_json_lines
from run_shield_stall_study import MODES, schedule


FIELDS = ("coverage_pct", "path_m", "stuck_events", "near_collision_events", "robots_crossing",
          "interrupted_shield_stalls", "shield_blocked_s", "early_waits")


def derive(directory, row):
    name = f"{row['scene']}_{row['environment_seed']}_{row['stuck_continuity_mode']}"
    marker = json.loads((directory / f"{name}.complete.json").read_text())
    raw = directory / marker["directory"]
    trace = read_json_lines(raw / "decisions.jsonl")
    starts = {event["attempt_id"]: event["elapsed_sim_s"] for event in trace if event["event"] == "assigned"}
    waits = sum(event["elapsed_sim_s"] - starts[event["attempt_id"]] <= 3.0
                for event in trace if event["event"] == "outcome" and event["outcome"] == "wait")
    blocked_s = 0.0
    for path in sorted((raw / "local_tracking").glob("*.jsonl")):
        steps = read_json_lines(path)
        for before, after in zip(steps, steps[1:]):
            delta = after["sim_s"] - before["sim_s"]
            if 0 < delta <= 0.30 and all(
                    event["front_laser_m"] <= 0.20 and event["requested_mps"] >= 0.05
                    and 0 <= event["sim_s"] - event["scan_s"] <= 0.40 for event in (before, after)):
                blocked_s += delta
    return dict(**row, early_waits=waits, shield_blocked_s=blocked_s)


def analyze(rows):
    groups = defaultdict(dict)
    for row in rows:
        key = row["scene"], row["environment_seed"], row["layout_group"]
        groups[key][row["stuck_continuity_mode"]] = row
    for (scene, seed, group), arms in groups.items():
        before, after = (arms[mode] for mode in MODES)
        yield dict(scene=scene, seed=seed, layout_group=group, **{
            field + "_delta": round(float(after[field])-float(before[field]), 6) for field in FIELDS})


def summarize(rows):
    for group in dict.fromkeys(["all", *(row["layout_group"] for row in rows)]):
        for mode in MODES:
            arm = [row for row in rows if row["stuck_continuity_mode"] == mode
                   and (group == "all" or row["layout_group"] == group)]
            yield dict(layout_group=group, mode=mode, runs=len(arm),
                       coverage_mean_pct=mean(float(row["coverage_pct"]) for row in arm),
                       path_mean_m=mean(float(row["path_m"]) for row in arm),
                       crossing_runs=sum(int(row["robots_crossing"]) > 0 for row in arm),
                       reached_90=sum(bool(row["time_to_90_s"]) for row in arm),
                       **{field: sum(float(row[field]) for row in arm) for field in FIELDS[2:]})


def plot(rows, output):
    plt.rcParams.update({"axes.grid": False, "axes.spines.top": False,
                        "axes.spines.right": False, "pdf.fonttype": 42})
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.5))
    for i, mode in enumerate(MODES):
        arm = [row for row in rows if row["stuck_continuity_mode"] == mode]
        positions = [j + (i - 0.5) * 0.30 for j in range(len(arm))]
        for axis, field in zip(axes, ("coverage_pct", "shield_blocked_s", "early_waits")):
            axis.bar(positions, [float(row[field]) for row in arm], width=0.28,
                     color=("#345D85", "#50816C")[i], label=("Reset", "Shielded continuity")[i])
    seeds = [row["environment_seed"] + ("*" if row["layout_group"] == "holdout" else "")
             for row in rows if row["stuck_continuity_mode"] == MODES[0]]
    for axis, ylabel in zip(axes, ("Final coverage (%)", "Shield-stopped robot-seconds", "Early WAIT endings")):
        axis.set_xticks(range(len(seeds)))
        axis.set_xticklabels(seeds)
        axis.set_xlabel("Matched seed" + (" (* holdout)" if any("*" in seed for seed in seeds) else ""))
        axis.set_ylabel(ylabel)
    axes[0].set_ylim(0, 100)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=2, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    for ext in ("png", "pdf"):
        with (output / f"shield_stall_comparison.{ext}").open("xb") as stream:
            fig.savefig(stream, format=ext, dpi=220)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--stage", choices=("smoke", "formal"), default="formal")
    args = parser.parse_args()
    planned, _ = schedule(args.stage)
    original = csv_rows(args.runs / "summary.csv")
    manifest = json.loads((args.runs / "experiment_manifest.json").read_text())
    if (manifest["runs"] != planned or len(original) != len(planned)
            or any(any(row[key] != str(value) for key, value in expected.items())
                   for row, expected in zip(original, planned))):
        raise ValueError("Summary does not match the locked schedule")
    rows = [derive(args.runs, row) for row in original]
    args.output.mkdir(parents=True, exist_ok=False)
    write_csv(args.output / "derived_metrics.csv", rows)
    write_csv(args.output / "group_summary.csv", list(summarize(rows)))
    write_csv(args.output / "paired_deltas.csv", list(analyze(rows)))
    plot(rows, args.output)


if __name__ == "__main__":
    main()
