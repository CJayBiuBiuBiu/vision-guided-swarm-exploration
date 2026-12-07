"""Score fixed time budgets and coverage plateaus in the same audited rollouts."""

import argparse
import json
from pathlib import Path
from statistics import mean, median

from run_clearance_study import digest, preserve_json
from run_frontier_release_study import schedule as passage_schedule
from run_matched_vision_training import csv_rows, write_csv
from run_wait_aligned_training import COVERAGE_HORIZON_STAGE, schedule
from summarize_repeat64 import analyse, identify, read_runs


BUDGETS = (120, 180, 240, 300)
TARGET = 90.0
PLATEAU_GAIN_PP = 1.0


def coverage_at(samples, budget):
    """Use the most recent sample at or before a deadline."""
    return next(value for stamp, value in reversed(samples) if stamp <= budget)


def analyse_horizon(run, directory, geometry):
    row = analyse(run, directory, geometry, run["case_label"])
    metrics = csv_rows(directory / "metrics.csv")
    samples = [(float(record["elapsed_sim_s"]), float(record["coverage_pct"])) for record in metrics]
    if any(new < old for (_, old), (_, new) in zip(samples, samples[1:])):
        raise ValueError(f"Coverage decreased in {directory}")
    scores = {seconds: coverage_at(samples, seconds) for seconds in BUDGETS}
    crossing = run["first_crossing_s"]
    time_to_target = next((stamp for stamp, coverage in samples
                           if coverage >= TARGET and stamp <= BUDGETS[-1]), None)
    late_gain = scores[300] - scores[240]
    if time_to_target is not None:
        status = "reached_90"
    elif late_gain < PLATEAU_GAIN_PP:
        status = "plateau_before_crossing" if crossing is None else "plateau_after_crossing"
    else:
        status = "gaining_below_90"
    row.update({f"coverage_at_{seconds}s_pct": scores[seconds] for seconds in BUDGETS})
    row.update(first_sample_to_90_s=time_to_target, gain_120_to_300_pp=scores[300] - scores[120],
               gain_240_to_300_pp=late_gain, late_status=status,
               path_m=run["path_m"], near_collision_events=run["near_collision_events"],
               opening_probe_starts=run["opening_probe_starts"],
               opening_probe_reached=run["opening_probe_reached"],
               blocked_probe_maps=run["blocked_probe_maps"],
               near_collision_active_s=float(metrics[-1]["near_collision_active_s"]))
    return row, samples


def plot(traces, output):
    import matplotlib.pyplot as plt
    from matplotlib.ticker import PercentFormatter

    fig, axes = plt.subplots(1, len(traces), figsize=(10.5, 3.7), sharey=True)
    for axis, (row, samples) in zip(axes, traces):
        times, scores = zip(*samples)
        axis.plot(times, scores, color="#006B77", lw=1.8)
        axis.axvline(120, color="#767A83", linestyle="--", lw=1)
        axis.axhline(TARGET, color="#7F4935", linestyle=":", lw=1)
        crossing = row["first_crossing_s"]
        if crossing is not None:
            axis.plot(crossing, row["coverage_at_crossing_pct"], "o", color="#006B77", ms=4.5)
        axis.set_title(f"Seed {row['environment_seed']}", loc="left", fontsize=11)
        axis.set(xlim=(0, 300), ylim=(0, 100), xticks=[0, 60, 120, 180, 240, 300])
        axis.spines["top"].set_visible(False)
        axis.spines["right"].set_visible(False)
        axis.grid(False)
    axes[0].set_ylabel("Coverage")
    axes[0].yaxis.set_major_formatter(PercentFormatter(xmax=100, decimals=0))
    fig.supxlabel("Simulation time (s)")
    fig.suptitle("Coverage at 120 and 300 seconds", fontsize=14)
    fig.tight_layout()
    fig.savefig(output, bbox_inches="tight")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    manifest_path = args.runs / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    plan = list(schedule(COVERAGE_HORIZON_STAGE))
    if manifest["stage"] != COVERAGE_HORIZON_STAGE or manifest["runs"] != plan:
        raise ValueError("Unexpected coverage-horizon protocol")
    records = list(read_runs(args.runs, ("coverage_300s",)))
    by_seed = {identify(run): (run, directory) for run, directory in records}
    if len(records) != len(plan) or set(by_seed) != {identify(run) for run in plan}:
        raise ValueError("Coverage-horizon runs are missing or repeated")
    _, geometries = passage_schedule("formal")
    traces = []
    for planned in plan:
        run, directory = by_seed[identify(planned)]
        if (any(run[key] != value for key, value in planned.items())
                or run["checkpoint_sha256"] != manifest["inputs"]["legacy"][str(run["seed"])]
                or run["audited_blocked_waypoints"] != 0):
            raise ValueError(f"Run differs from the frozen record in {directory}")
        traces.append(analyse_horizon(run, directory, geometries[run["scene"]]))
    rows = [row for row, _ in traces]
    stats = {}
    for budget in BUDGETS:
        coverage = [row[f"coverage_at_{budget}s_pct"] for row in rows]
        stats[str(budget)] = dict(mean_coverage_pct=mean(coverage),
                                  median_coverage_pct=median(coverage),
                                  reached_90=sum(score >= TARGET for score in coverage))
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / "horizon_diagnostics.csv", rows)
    preserve_json(args.output / "summary.json", dict(manifest_sha256=digest(manifest_path),
                  runs=len(rows), target_pct=TARGET, plateau_gain_pp=PLATEAU_GAIN_PP,
                  budgets=stats))
    plot(traces, args.output / "coverage.pdf")


if __name__ == "__main__":
    main()
