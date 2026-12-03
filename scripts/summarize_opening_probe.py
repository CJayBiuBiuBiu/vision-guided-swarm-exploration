"""Summarize matching opening-probe and control runs from their audited records."""

import argparse
import json
from pathlib import Path
from statistics import mean

from run_clearance_study import digest, preserve_json
from run_frontier_release_study import schedule as passage_schedule
from run_matched_vision_training import write_csv
from run_policy_goal_retention import read_json_lines
from run_wait_aligned_training import (
    PROBE_STAGES, RECOVERY_STAGES, REGION_FOLLOWUP_STAGE, TRACKING_STAGES, schedule)
from summarize_repeat64 import analyse, identify, read_runs


def probe_execution(run, directory):
    events = read_json_lines(directory / "decisions.jsonl")
    ends = {e["frontier_id"]: e for e in events if e["event"] == "opening_probe_end"}
    samples = {}
    for start in (event for event in events if event["event"] == "opening_probe_start"):
        robot = start["robot"]
        if robot not in samples:
            samples[robot] = read_json_lines(directory / "local_tracking" / f"{robot}.jsonl")
        stop = ends.get(start["frontier_id"])
        if stop is None:
            finish = events[-1]["elapsed_sim_s"] + start["control_stamp"] - start["elapsed_sim_s"]
        else:
            finish = stop["control_stamp"]
        active = [row for row in samples[robot] if start["control_stamp"] <= row["sim_s"] < finish]
        yield dict(environment_seed=run["environment_seed"], arm=run["case_label"], robot=robot,
                   frontier_id=start["frontier_id"], start_s=start["elapsed_sim_s"],
                   outcome=stop["reason"] if stop else "horizon", duration_s=finish - start["control_stamp"],
                   commands=len(active), near_goal_commands=sum(row["source"] == "near_goal" for row in active),
                   ddpg_commands=sum(row["source"] == "ddpg" for row in active),
                   min_laser_m=min((row["min_laser_m"] for row in active), default=None))


def summarize(runs, output):
    manifest_path = runs / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    stage = manifest["stage"]
    if stage not in PROBE_STAGES:
        raise ValueError(f"{stage} is not an opening probe experiment")
    plan = list(schedule(stage))
    labels = tuple(dict.fromkeys(run["case_label"] for run in plan))
    if manifest["runs"] != plan:
        raise ValueError("Opening probe manifest differs from the frozen schedule")
    accepted = list(read_runs(runs, labels))
    records = {(identify(run), run["case_label"]): (run, directory)
               for run, directory in accepted}
    if len(accepted) != len(plan) or len(records) != len(plan):
        raise ValueError("Opening probe runs are missing or duplicated")

    rows, pairs, execution = [], {}, []
    _, geometries = passage_schedule("formal")
    for planned in plan:
        key = identify(planned)
        label = planned["case_label"]
        run, directory = records[key, label]
        if (any(run[name] != value for name, value in planned.items())
                or run["checkpoint_sha256"] != manifest["inputs"]["legacy"][str(run["seed"])]
                or run["audited_blocked_waypoints"] != 0):
            raise ValueError(f"Accepted record differs from the probe protocol in {directory}")
        row = analyse(run, directory, geometries[run["scene"]], label)
        row.update({name: value for name, value in run.items()
                    if name.startswith(("opening_probe_", "audited_"))})
        row.update(first_opening_probe_s=run["first_opening_probe_s"], path_m=run["path_m"],
                   near_collision_events=run["near_collision_events"],
                   recovery_results=run["recovery_results"], recovery_successes=run["recovery_successes"])
        if stage in TRACKING_STAGES:
            row.update({key: run[key] for key in ("opening_probe_lookahead_m", "probe_waypoints",
                        "probe_waypoints_within_near_range", "tracking_samples", "near_goal_samples")})
            execution.extend(probe_execution(run, directory))
        if stage == "opening_exit_retry":
            row.update({key: value for key, value in run.items() if key.startswith("wait_retry_")})
        if stage in RECOVERY_STAGES:
            row.update({key: value for key, value in run.items()
                        if key.startswith(("stall_recover", "motion_")) or key == "interrupted_shield_stalls"})
        if stage == "opening_recovery_window":
            row["recovery_entry_mode"] = run["recovery_entry_mode"]
        if stage == REGION_FOLLOWUP_STAGE:
            row.update({key: value for key, value in run.items() if key.startswith("region_")})
        rows.append(row)
        pairs.setdefault(key, {})[label] = row

    def difference(before, after, key):
        return None if before[key] is None or after[key] is None else after[key] - before[key]

    differences = []
    for (seed, scene, env), pair in sorted(pairs.items()):
        off, probe = [pair[label] for label in labels]
        if off["coverage_mask_sha256"] != probe["coverage_mask_sha256"]:
            raise ValueError(f"Coverage masks differ in pair {env}")
        differences.append(dict(seed=seed, scene=scene, environment_seed=env,
                                coverage_difference_pp=difference(off, probe, "coverage_pct"),
                                approach_difference_s=difference(off, probe, "first_approach_s"),
                                crossing_difference_s=difference(off, probe, "first_crossing_s"),
                                added_coverage_30s_difference_pp=difference(
                                    off, probe, "first_30s_after_crossing_gain_pp"),
                                path_difference_m=difference(off, probe, "path_m"),
                                stuck_difference=difference(off, probe, "stuck_events"),
                                near_collision_difference=difference(off, probe, "near_collision_events")))

    def totals(entries):
        return dict(runs=len(entries), mean_coverage_pct=mean(row["coverage_pct"] for row in entries),
                    approaches=sum(row["first_approach_s"] is not None for row in entries),
                    crossings=sum(row["first_crossing_s"] is not None for row in entries),
                    crossings_by_60s=sum(row["phase"] == "crossed_by_60s" for row in entries),
                    reached_90_by_budget=sum(row["reached_90_by_budget"] for row in entries),
                    probe_starts=sum(row["opening_probe_starts"] for row in entries),
                    probe_goals_reached=sum(row["opening_probe_reached"] for row in entries),
                    wait_retry_starts=sum(row.get("opening_probe_wait_retry_starts", 0) for row in entries),
                    rejected_for_clearance=sum(row.get("opening_probe_checks_clearance", 0) for row in entries),
                    rejected_for_route=sum(row.get("opening_probe_checks_no_route", 0) for row in entries),
                    rejected_for_opening=sum(row.get("opening_probe_checks_no_opening", 0) for row in entries),
                    audited_waypoints=sum(row["audited_waypoints"] for row in entries),
                    near_collision_events=sum(row["near_collision_events"] for row in entries),
                    stuck_events=sum(row["stuck_events"] for row in entries))

    output.mkdir(parents=True, exist_ok=True)
    write_csv(output / "run_diagnostics.csv", rows)
    write_csv(output / "paired_differences.csv", differences)
    if execution:
        write_csv(output / "probe_execution.csv", execution)
    revision_path = runs / "audit_revision_manifest.json"
    audit_revision = {"audit_revision_sha256": digest(revision_path)} if revision_path.is_file() else {}
    arms = {label: totals([row for row in rows if row["source"] == label]) for label in labels}
    if stage == "opening_exit_retry":
        for label in labels:
            for key in ("wait_retry_failures", "wait_retry_cooldown_candidates",
                        "wait_retry_activations", "wait_retry_quick_reassignments"):
                arms[label][key] = sum(row[key] for row in rows if row["source"] == label)
    if stage in RECOVERY_STAGES:
        metrics = ("interrupted_shield_stalls", "stall_recoveries_completed", "stall_recoveries_cleared")
        if stage == "opening_recovery_window":
            metrics += ("motion_completions", "motion_cleared_region", "motion_time_limit",
                        "motion_insufficient_progress")
        for label in labels:
            for key in metrics:
                arms[label][key] = sum(row[key] for row in rows if row["source"] == label)
    if stage == REGION_FOLLOWUP_STAGE:
        for label in labels:
            entries = [row for row in rows if row["source"] == label]
            for key in ("region_windows", "region_probe_windows", "region_recovery_windows",
                        "region_goals", "region_goals_reached", "region_no_progress",
                        "region_no_feasible_goal"):
                arms[label][key] = sum(row[key] for row in entries)
    preserve_json(output / "summary.json", dict(
        manifest_sha256=digest(manifest_path),
        **audit_revision,
        arms=arms))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    summarize(args.runs, args.output)


if __name__ == "__main__":
    main()
