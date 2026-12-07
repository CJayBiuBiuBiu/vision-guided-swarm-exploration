"""Score fixed time budgets and coverage plateaus in the same audited rollouts."""

import argparse
import json
from pathlib import Path
from statistics import mean, median

from run_clearance_study import digest, preserve_json
from run_frontier_release_study import schedule as passage_schedule
from run_matched_vision_training import csv_rows, write_csv
from run_policy_goal_retention import read_json_lines
from run_wait_aligned_training import COVERAGE_HORIZON_STAGE, schedule
from run_wait_margin_study import MARGIN
from summarize_repeat64 import analyse, identify, read_runs


BUDGETS = (120, 180, 240, 300)
TARGET = 90.0
PLATEAU_GAIN_PP = 1.0
PHASES = ((0, 120), (120, 240), (240, 300))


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


def phase_diagnostics(run, directory):
    metrics = csv_rows(directory / "metrics.csv")
    events = read_json_lines(directory / "decisions.jsonl")
    anchor = next(event for event in events if event["event"] == "waypoint_visibility")
    offset = anchor["control_stamp"] - anchor["elapsed_sim_s"]
    actions = [action for action in read_json_lines(directory / "actions.jsonl")
               if action["active_goal"] and action["can_continue"] and action["can_wait"]]
    tracking = [item for path in sorted((directory / "local_tracking").glob("robot*.jsonl"))
                for item in read_json_lines(path)]
    for start, end in PHASES:
        initial = next((row for row in reversed(metrics) if float(row["elapsed_sim_s"]) <= start),
                       metrics[0])
        final = next(row for row in reversed(metrics) if float(row["elapsed_sim_s"]) <= end)
        segment = [event for event in events if start < event.get("elapsed_sim_s", -1) <= end]
        move_requests = [item for item in tracking if start < item["sim_s"] - offset <= end
                         and item["requested_mps"] >= 0.05]
        policy_choices = [action for action in actions if start < action["stamp_s"] - offset <= end]
        wait_gaps = [action["wait_minus_continue"] for action in policy_choices
                     if action["action_index"] == 49]
        yield dict(environment_seed=run["environment_seed"], start_s=start, end_s=end,
                   gain_pp=float(final["coverage_pct"]) - float(initial["coverage_pct"]),
                   distance_m=float(final["path_length_total_m"]) - float(initial["path_length_total_m"]),
                   assignments=sum(event["event"] == "assigned" for event in segment),
                   wait_cancelled_goals=sum(event["event"] == "outcome" and event["outcome"] == "wait"
                                            for event in segment),
                   blocked_goals=sum(event["event"] == "outcome" and event["outcome"] == "blocked"
                                     for event in segment),
                   pathless_waypoint_checks=sum(event["event"] == "waypoint_visibility" and not event["path_xy"]
                                               for event in segment),
                   goals_reached=sum(event["event"] == "outcome" and event["outcome"] == "reached"
                                     for event in segment),
                   stuck_reports=sum(event["event"] == "route_recovery" for event in segment),
                   probe_attempts=sum(event["event"] == "opening_probe_start" for event in segment),
                   active_wait_continue_choices=len(policy_choices),
                   wait_choices=len(wait_gaps),
                   median_wait_minus_continue=median(wait_gaps) if wait_gaps else None,
                   wait_choices_within_recheck_margin=sum(gap <= MARGIN for gap in wait_gaps),
                   forward_requests=len(move_requests),
                   restricted_forward_requests=sum(item["linear_mps"] < 0.01 for item in move_requests))


def plot(traces, output):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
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
    fig.text(0.5, 0.12, "Simulation time (s)", ha="center")
    fig.legend(handles=[
        Line2D([], [], color="#767A83", ls="--", lw=1, label="120 s checkpoint"),
        Line2D([], [], color="#7F4935", ls=":", lw=1, label="90% target"),
        Line2D([], [], color="#006B77", marker="o", ls="none", ms=4.5, label="First crossing"),
    ], loc="lower center", bbox_to_anchor=(0.5, 0.008), ncol=3, frameon=False, fontsize=9)
    fig.suptitle("Coverage at 120 and 300 seconds", fontsize=14)
    fig.tight_layout(rect=(0, 0.13, 1, 0.89))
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
    traces, phases = [], []
    for planned in plan:
        run, directory = by_seed[identify(planned)]
        if (any(run[key] != value for key, value in planned.items())
                or run["checkpoint_sha256"] != manifest["inputs"]["legacy"][str(run["seed"])]
                or run["audited_blocked_waypoints"] != 0):
            raise ValueError(f"Run differs from the frozen record in {directory}")
        traces.append(analyse_horizon(run, directory, geometries[run["scene"]]))
        phases.extend(phase_diagnostics(run, directory))
    rows = [row for row, _ in traces]
    stats = {}
    for budget in BUDGETS:
        coverage = [row[f"coverage_at_{budget}s_pct"] for row in rows]
        stats[str(budget)] = dict(mean_coverage_pct=mean(coverage),
                                  median_coverage_pct=median(coverage),
                                  reached_90=sum(score >= TARGET for score in coverage))
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / "horizon_diagnostics.csv", rows)
    write_csv(args.output / "phase_diagnostics.csv", phases)
    preserve_json(args.output / "summary.json", dict(manifest_sha256=digest(manifest_path),
                  runs=len(rows), target_pct=TARGET, plateau_gain_pp=PLATEAU_GAIN_PP,
                  budgets=stats))
    plot(traces, args.output / "coverage.pdf")


if __name__ == "__main__":
    main()
