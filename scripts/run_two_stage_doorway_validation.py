"""Validate two-stage doorway execution with the archived maps and seeds."""

import argparse
from collections import Counter
import fcntl
import json
from pathlib import Path
import subprocess
import sys

from report_visual_door_pairs import linked_assignments, passage_crossings
from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import crossing_audit
from run_matched_vision_training import csv_rows, threshold_time, trial, write_csv
from run_policy_goal_retention import read_json_lines
from run_revised_visual_lidar_pairs import pair_plan
from run_visual_causal_study import DDPG_SHA, audit as audit_visual
from run_wait_aligned_training import PLAN, recover_probe_attempt


SOURCE_TREE = "60f75f0c52002eaace4c21649a0fff6b969cd213"


def audit_stages(events):
    active, records = {}, []
    for event in events:
        kind, robot = event["event"], event.get("robot")
        if kind == "door_attempt_start":
            if active or robot is None:
                raise ValueError("Overlapping two-stage executions")
            record = dict(event)
            record["stages"] = {}
            records.append(record)
            active[robot] = record
        elif kind == "door_lane_recentred":
            record = active[robot]
            stages = record["stages"]
            if (event["goal_id"] != record["goal_id"] or "door_cross_begin" in stages
                    or "door_approach_complete" not in stages):
                raise ValueError("A changed entry lane must precede crossing")
            stages.pop("door_approach_complete")
        elif kind in ("door_approach_complete", "door_cross_begin", "door_attempt_end"):
            record = active[robot]
            stages = record["stages"]
            if (event["goal_id"] != record["goal_id"] or kind in stages
                    or (kind == "door_cross_begin" and "door_approach_complete" not in stages)
                    or (kind == "door_attempt_end" and event["outcome"] == "reached"
                        and "door_cross_begin" not in stages)):
                raise ValueError("Two-stage event is inconsistent with its original assignment")
            stages[kind] = event
            if kind == "door_attempt_end":
                active.pop(robot)
    return records


def audit_run(run, directory, geometry):
    events = read_json_lines(directory / "decisions.jsonl")
    if not events[0].get("doorway_two_stage") or events[0]["rgb_passage_short_approach"]:
        raise ValueError("Expected the shared two-stage tracker only")
    result = audit_visual(run, directory, geometry)
    horizon = run["horizon"]
    rows = [row for row in csv_rows(directory / "metrics.csv") if float(row["elapsed_sim_s"]) <= horizon]
    crossings = passage_crossings(rows, geometry)
    links = linked_assignments(events, crossings, horizon)
    records = audit_stages(events)
    outcomes = Counter()
    coupled = 0
    for rec in records:
        stages = rec["stages"]
        end = stages.get("door_attempt_end")
        outcomes[end["outcome"] if end else "open"] += 1
        if rec["visual_redirect"]:
            assignment, = [row for row in links if row["robot"] == rec["robot"]
                           and row["assigned_s"] <= rec["elapsed_sim_s"] <= row.get("outcome_s", horizon)]
            start = stages.get("door_cross_begin")
            if end and start and end["outcome"] == "reached":
                coupled += any(start["elapsed_sim_s"] <= passage["wall_time_s"]
                               and passage["far_side_time_s"] <= end["elapsed_sim_s"]
                               for passage in assignment["crossings"])
    result.update(crossing_audit(rows, geometry))
    return dict(**result, at_horizon_coverage_pct=float(rows[-1]["coverage_pct"]),
                at_horizon_time_to_90_s=threshold_time(rows, 90),
                door_attempts=len(records), door_approaches_completed=sum(
                    "door_approach_complete" in rec["stages"] for rec in records),
                door_attempt_outcomes=json.dumps(outcomes, sort_keys=True),
                visual_redirects=len(links), visual_redirects_bound_to_door=sum(
                    rec["visual_redirect"] for rec in records),
                verified_two_stage_visual_crossings=coupled,
                robot_crossings=json.dumps(crossings, sort_keys=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("project", "source", "output"):
        parser.add_argument(name, type=Path)
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--plan-only", action="store_true")
    flags.add_argument("--audit-only", action="store_true")
    args = parser.parse_args()
    project, source, output = map(Path.resolve, (args.project, args.source, args.output))
    package = project / "turtlebot_ddpg"
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--", "turtlebot_ddpg",
                    "turtlebot3_description", "laser_filters"], check=True)
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    if Path(found).resolve() != package or tree != SOURCE_TREE or digest(ddpg) != DDPG_SHA:
        raise ValueError("Use the sourced patch 48 checkout and archived DDPG weights")
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    previous, inputs, evidence = pair_plan(source)
    runs = [dict(run, order=1) for run in previous if run["case_label"] == "registered"]
    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        preserve_json(output / "experiment_manifest.json", dict(
            source_tree=tree, runs=runs, historical_inputs=evidence,
            scripts={path.name: digest(path) for path in sorted(Path(__file__).parent.glob("*.py"))
                     if not path.stem.endswith("_original")}))
        if args.plan_only:
            return

        def configure(run, plan, package, rgb, directory, actor):
            options = dict(inputs[run["scene"]]["options"]["registered"], doorway_two_stage="true",
                           rgb_passage_short_approach="false",
                           metrics_path=directory / "metrics.csv",
                           frontier_trace_path=directory / "decisions.jsonl",
                           network_action_trace_path=directory / "actions.jsonl",
                           local_tracking_trace_dir=directory / "local_tracking")
            return [f"{name}:={value}" for name, value in options.items()]

        def verify(run, directory):
            return audit_run(run, directory, inputs[run["scene"]]["geometry"])

        results = []
        for run in runs:
            scene = inputs[run["scene"]]
            if not args.audit_only:
                recover_probe_attempt(run, PLAN, package, scene["rgb"], output, scene["actor"], configure, verify)
            result, _ = trial(run, PLAN, package, scene["rgb"], output, scene["actor"],
                              configure=configure, audit=verify, audit_only=args.audit_only)
            results.append(result)
        write_csv(output / "evaluation_runs.csv", results)
        print("Verified visual crossings:", sum(result["verified_two_stage_visual_crossings"] for result in results),
              flush=True)


if __name__ == "__main__":
    main()
