"""Compare legacy and aligned MAPPO checkpoints on matched evaluation blocks."""

import argparse
from collections import defaultdict
from pathlib import Path
from statistics import mean

from run_matched_vision_training import csv_rows, write_csv
from run_wait_aligned_training import schedule


def summarize(stage, runs):
    expected = [row for row in schedule(stage) if row["stage"] == "eval"]
    if len(runs) != len(expected) or any(
            any(row[key] != str(value) for key, value in planned.items())
            for row, planned in zip(runs, expected)):
        raise ValueError("Evaluation table differs from the prespecified schedule")

    groups = defaultdict(list)
    blocks = defaultdict(dict)
    for row in runs:
        groups[row["scene"], row["case_label"]].append(row)
        blocks[row["seed"], row["scene"], row["environment_seed"]][row["case_label"]] = row

    summaries = []
    for (scene, label), rows in sorted(groups.items()):
        eligible = sum(int(row["wait_continue_only"]) for row in rows)
        waits = sum(int(row["wait_continue_only_raw_wait"]) for row in rows)
        summaries.append(dict(
            scene=scene, checkpoint=label, runs=len(rows),
            mean_coverage_pct=mean(float(row["coverage_pct"]) for row in rows),
            reached_90=sum(bool(row["time_to_90_s"]) for row in rows),
            reached_97=sum(bool(row["time_to_97_s"]) for row in rows),
            crossed=sum(int(row["robots_crossing"]) > 0 for row in rows),
            wait_preferred=waits, wait_continue_only=eligible,
            wait_fraction=waits / eligible if eligible else None,
        ))

    contrasts = []
    baseline_label = "aligned_64" if stage == "curriculum" else "legacy_32"
    reference_field = "baseline" if stage == "curriculum" else "legacy"
    for (seed, scene, case), block in sorted(blocks.items()):
        baseline = block[baseline_label]
        control = float(baseline["coverage_pct"])
        preceding = baseline
        aligned = sorted((row for label, row in block.items() if label != baseline_label),
                         key=lambda row: int(row["budget"]))
        for row in aligned:
            coverage = float(row["coverage_pct"])
            contrasts.append({
                "training_seed": seed, "scene": scene, "environment_seed": case,
                "aligned_updates": row["budget"], f"{reference_field}_coverage_pct": control,
                "aligned_coverage_pct": coverage, f"delta_vs_{reference_field}_pp": coverage - control,
                "previous_checkpoint": preceding["case_label"],
                "delta_vs_previous_pp": coverage - float(preceding["coverage_pct"]),
            })
            preceding = row
    return summaries, contrasts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("smoke", "formal", "curriculum"))
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    summary, contrasts = summarize(args.stage, csv_rows(args.runs / "evaluation_runs.csv"))
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / "summary.csv", summary)
    write_csv(args.output / "paired_differences.csv", contrasts)


if __name__ == "__main__":
    main()
