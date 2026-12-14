"""Report the matched visual contrasts and verify the executed interventions."""

import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import mean

from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import crossing_audit
from run_matched_vision_training import csv_rows, write_csv
from run_policy_goal_retention import read_json_lines
from report_cooldown_holdout import holm, paired_test


CONTROLS = ("lidar", "misregistered")


def door_interventions(events, rows, geometry, horizon):
    changes = {}
    links = {}
    counters = Counter()
    crossings = {}
    for robot in ("robot1", "robot2", "robot3"):
        single = [dict(row, robot_positions_json=json.dumps({
            robot: json.loads(row["robot_positions_json"])[robot]})) for row in rows]
        crossings[robot] = crossing_audit(single, geometry)["first_crossing_s"]
    for event in events:
        if event.get("elapsed_sim_s", 0.0) > horizon:
            continue
        kind, robot = event["event"], event.get("robot")
        if ((kind == "gain_passage_decision" and event["selected"] != event["preferred"])
                or (kind == "gain_inspection_result" and event["reason"] == "redirected")):
            changes[robot] = event["selected"]
        elif kind == "assigned" and robot in changes:
            if event["selected_frontier_id"] != changes.pop(robot):
                raise ValueError("Visual choice differs from issued frontier")
            counters["redirects"] += 1
            links[event["attempt_id"]] = event
        elif kind == "outcome" and event["attempt_id"] in links:
            assigned = links.pop(event["attempt_id"])
            crossing = crossings[robot]
            if event["outcome"] == "reached":
                counters["redirects_reached"] += 1
                counters["crossings_on_redirected_goal"] += (
                    crossing is not None and assigned["elapsed_sim_s"] <= crossing <= event["elapsed_sim_s"])
    return {name: counters[name] for name in ("redirects", "redirects_reached", "crossings_on_redirected_goal")}


def load_runs(directory, manifest):
    records = {}
    for run in manifest["runs"]:
        key = run["scene"], run["case_label"]
        marker = directory / f"eval_{run['seed']}_{run['case_label']}_{run['environment_seed']}.complete.json"
        record = json.loads(marker.read_text())
        result = record["result"]
        if (any(result[name] != value for name, value in run.items())
                or result["checkpoint_sha256"] != manifest["models"]["actor"] or key in records):
            raise ValueError(f"Manifest differs from {marker}")
        path = directory / record["directory"]
        horizon = run["horizon"]
        samples = csv_rows(path / "metrics.csv")
        rows = [row for row in samples if float(row["elapsed_sim_s"]) <= horizon]
        if not rows or float(samples[-1]["elapsed_sim_s"]) < horizon:
            raise ValueError(f"Incomplete coverage trace in {path}")
        row = rows[-1]
        events = read_json_lines(path / "decisions.jsonl")
        data = dict(**run, mask=result["coverage_mask_sha256"],
                    coverage=float(row["coverage_pct"]), path_m=float(row["path_length_total_m"]),
                    near_collision_events=int(row["near_collision_events"]), stalls=int(row["stuck_events"]))
        if run["family"] == "door":
            geometry = manifest["worlds"][run["scene"]]["geometry"]
            crossing = crossing_audit(rows, geometry)
            data.update(door_interventions(events, rows, geometry, horizon),
                        robots_crossing=crossing["robots_crossing"], first_crossing_s=crossing["first_crossing_s"],
                        capped_crossing_s=crossing["first_crossing_s"] if crossing["first_crossing_s"] is not None else horizon)
        else:
            from run_depth_corridor_study import count_block_contacts

            data.update(block_contacts=count_block_contacts(
                event for event in events if event.get("elapsed_sim_s", 0.0) <= horizon),
                        laser_full_speed_reduce_ticks=result["laser_full_speed_reduce_ticks"],
                        reduced_ticks=result["reduced_ticks"], stopped_ticks=result["stopped_ticks"])
        records[key] = data
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    manifest_path = args.runs / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    records = load_runs(args.runs, manifest)
    sites = sorted({scene for scene, _ in records})
    pairs, tests = [], {}
    for scene in sites:
        tested = records[scene, "registered"]
        for control in CONTROLS:
            baseline = records[scene, control]
            if baseline["mask"] != tested["mask"]:
                raise ValueError(f"Reference masks differ in {scene}")
            metrics = ("coverage", "path_m", "near_collision_events", "stalls")
            metrics += (("capped_crossing_s", "robots_crossing") if tested["family"] == "door" else ("block_contacts",))
            group = "clear" if scene.startswith("clear") else tested["family"]
            pairs.extend(dict(scene=scene, seed=tested["environment_seed"], family=group, control=control,
                              metric=metric, registered=tested[metric], other=baseline[metric],
                              difference=tested[metric] - baseline[metric]) for metric in metrics)
    metrics = {"door": "capped_crossing_s", "low": "block_contacts"}
    for family, metric in metrics.items():
        for control in CONTROLS:
            changes = [row["difference"] for row in pairs
                       if row["family"] == family and row["control"] == control and row["metric"] == metric]
            if len(changes) > 1 and manifest["stage"] == "confirmation":
                tests[f"{family}_{control}_{metric}"] = paired_test(changes)
    holm(tests)
    descriptive = {}
    for family in ("door", "low", "clear"):
        for control in CONTROLS:
            selected = [row for row in pairs if row["family"] == family and row["control"] == control]
            if selected:
                descriptive[f"{family}_{control}"] = {
                    metric: mean(row["difference"] for row in selected if row["metric"] == metric)
                    for metric in sorted({row["metric"] for row in selected})}
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / "paired_differences.csv", pairs)
    for family in ("door", "low"):
        write_csv(args.output / f"{family}_runs.csv", [r for r in records.values() if r["family"] == family])
    preserve_json(args.output / "summary.json", dict(stage=manifest["stage"], verified_runs=len(records),
                  manifest_sha256=digest(manifest_path), mean_paired_differences=descriptive, paired_tests=tests))


if __name__ == "__main__":
    main()
