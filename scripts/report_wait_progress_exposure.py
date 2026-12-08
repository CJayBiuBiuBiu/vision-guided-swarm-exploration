"""Check what progress evidence was available when MAPPO cancelled a goal."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

from run_clearance_study import digest, preserve_json
from run_matched_vision_training import write_csv
from run_policy_goal_retention import read_json_lines
from run_wait_aligned_training import COVERAGE_HORIZON_STAGE, schedule
from summarize_repeat64 import identify, read_runs


CLEARANCE_M = 0.25
SHORT_WINDOW_S = (0.65, 1.25)
SHORT_MOVEMENT_M = 0.08
SHORT_ROUTE_ADVANCE_M = 0.10


def report(run, directory):
    from policy_goal import RecheckProgress

    trace = directory / "decisions.jsonl"
    assignments, samples = {}, {}
    for event in read_json_lines(trace):
        kind = event["event"]
        name = event.get("robot")
        if kind == "assigned":
            assignments[name] = event
            samples[name] = RecheckProgress()
        elif kind == "outcome":
            assignments.pop(name, None)
            samples.pop(name, None)
        elif kind == "waypoint_visibility" and name in assignments and event["published_xy"] is not None:
            goal = assignments[name]
            if event["frontier_id"] != goal["selected_frontier_id"] or not event["path_xy"]:
                continue
            path = event["path_xy"]
            position = event["origin_xy"]
            remaining = math.dist(position, path[0]) + sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            samples[name].observe(goal["attempt_id"], event["elapsed_sim_s"], position, remaining)
        elif kind == "policy_wait" and not event["keep"] and event["active_frontier_id"] is not None:
            goal = assignments[name]
            if event["active_frontier_id"] != goal["selected_frontier_id"]:
                raise ValueError(f"Policy WAIT does not match active target in {directory}")
            now = event["elapsed_sim_s"]
            tracker = samples[name]
            latest = tracker.samples[-1] if tracker.samples else None
            fresh = latest is not None and 0 <= now - latest[0] <= 0.35
            clear = event["clearance_m"] is not None and event["clearance_m"] > CLEARANCE_M
            short = False
            if fresh and clear:
                short = any(SHORT_WINDOW_S[0] <= latest[0] - earlier[0] <= SHORT_WINDOW_S[1]
                            and math.dist(earlier[1], latest[1]) >= SHORT_MOVEMENT_M
                            and earlier[2] - latest[2] >= SHORT_ROUTE_ADVANCE_M
                            for earlier in tracker.samples)
            yield dict(environment_seed=run["environment_seed"], arm=run["case_label"], robot=name,
                       elapsed_s=now, goal_age_s=event["goal_age_s"], clearance_m=event["clearance_m"],
                       route_sample_age_s=now - latest[0] if latest else None,
                       fresh_visible_route_and_clearance=fresh and clear,
                       existing_long_window=fresh and clear
                       and tracker.evidence(goal["attempt_id"], now) is not None,
                       short_window_candidate=short)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.ros_project / "turtlebot_ddpg/scripts/voronoi_exploration"))
    manifest = args.runs / "experiment_manifest.json"
    plan = json.loads(manifest.read_text())
    expected = list(schedule(COVERAGE_HORIZON_STAGE))
    records = list(read_runs(args.runs, ("coverage_300s",)))
    if (plan["stage"] != COVERAGE_HORIZON_STAGE or plan["runs"] != expected
            or len(records) != len(expected)
            or {identify(run) for run, _ in records} != {identify(run) for run in expected}):
        raise ValueError("Use a complete frozen evaluation")
    results = [row for run, directory in records for row in report(run, directory)]
    grouped = Counter()
    for row in results:
        key = str(row["environment_seed"])
        grouped[(key, "active_wait_cancellations")] += 1
        grouped[(key, "within_2s")] += row["goal_age_s"] is not None and row["goal_age_s"] < 2
        for field in ("fresh_visible_route_and_clearance", "existing_long_window", "short_window_candidate"):
            grouped[(key, field)] += row[field]
    fields = ("active_wait_cancellations", "within_2s", "fresh_visible_route_and_clearance",
              "existing_long_window", "short_window_candidate")
    summaries = {seed: {metric: grouped[seed, metric] for metric in fields}
                 for seed in sorted(str(run["environment_seed"]) for run, _ in records)}
    args.output.mkdir(parents=True, exist_ok=True)
    if results:
        write_csv(args.output / "wait_progress_events.csv", results)
    preserve_json(args.output / "summary.json", dict(manifest_sha256=digest(manifest), counts=summaries))


if __name__ == "__main__":
    main()
