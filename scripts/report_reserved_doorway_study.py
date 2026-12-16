"""Compare the six reserved doorway layouts after both conditions pass audit."""

import argparse
import json
from pathlib import Path

from report_cooldown_holdout import paired_test
from run_clearance_study import digest, preserve_json
from run_matched_vision_training import csv_rows, threshold_time


def load_trial(directory, run, provenance):
    seed, condition = run["environment_seed"], run["case_label"]
    marker = directory / f"eval_{run['seed']}_{condition}_{seed}.complete.json"
    record = json.loads(marker.read_text())
    result = record["result"]
    if (any(result[key] != value for key, value in run.items())
            or result["checkpoint_sha256"] != provenance["actor"]):
        raise ValueError(f"Run or policy checkpoint differs from its manifest in {marker}")
    budget = run["horizon"]
    metrics = csv_rows(directory / record["directory"] / "metrics.csv")
    samples = [row for row in metrics if float(row["elapsed_sim_s"]) <= budget]
    if not samples or float(metrics[-1]["elapsed_sim_s"]) < budget:
        raise ValueError(f"Incomplete metrics in {marker}")
    end = samples[-1]
    if (result["coverage_mask_sha256"] != end["coverage_mask_sha256"]
            or result["at_horizon_coverage_pct"] != float(end["coverage_pct"])):
        raise ValueError(f"Coverage audit differs in {marker}")
    crossing = result["first_crossing_s"]
    return dict(
        run=record["directory"], seed=seed, scene=run["scene"], condition=condition,
        mask=result["coverage_mask_sha256"], first_crossing_s=crossing,
        capped_crossing_s=budget if crossing is None else crossing,
        robots_crossing=result["robots_crossing"], coverage_pct=float(end["coverage_pct"]),
        time_to_90_s=threshold_time(samples, 90), time_to_97_s=threshold_time(samples, 97),
        path_m=float(end["path_length_total_m"]), stalls=int(end["stuck_events"]),
        near_clearance_entries=int(end["near_collision_events"]),
        visual_redirects=result["visual_door_redirects"],
        visual_crossings=result["verified_visual_crossings"])


def report(directory):
    manifest_path = directory / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    if manifest["stage"] != "reserved" or len(manifest["runs"]) != 12:
        raise ValueError("Expected the complete six-layout reserved protocol")
    evidence = manifest["historical_and_world_inputs"]
    models = evidence["smoke_door"]["models"]
    records = [load_trial(directory, run, models) for run in manifest["runs"]]
    pairs = []
    for seed in sorted({row["seed"] for row in records}):
        members = {row["condition"]: row for row in records if row["seed"] == seed}
        if set(members) != {"lidar", "registered"}:
            raise ValueError(f"Incomplete pair {seed}")
        lidar, visual = members["lidar"], members["registered"]
        if lidar["mask"] != visual["mask"] or lidar["scene"] != visual["scene"]:
            raise ValueError(f"World or coverage mask differs within pair {seed}")
        if lidar["visual_redirects"] or lidar["visual_crossings"]:
            raise ValueError(f"Visual redirection leaked into LiDAR pair {seed}")
        metrics = ("capped_crossing_s", "robots_crossing", "coverage_pct", "path_m",
                   "stalls", "near_clearance_entries")
        pairs.append(dict(seed=seed, lidar=lidar, visual=visual,
                          difference={key: visual[key] - lidar[key] for key in metrics}))
    tests = {key: paired_test([row["difference"][key] for row in pairs])
             for key in ("capped_crossing_s", "coverage_pct")}
    visual_cases = sum(row["visual"]["visual_crossings"] != 0 for row in pairs)
    primary = tests["capped_crossing_s"]
    return dict(manifest_sha256=digest(manifest_path), paired_runs=pairs, tests=tests,
                visual_cases_with_verified_crossing=visual_cases,
                primary_ci_supports_faster_crossing=primary["ci95_high"] < 0,
                repeated_visual_crossing=visual_cases >= 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    preserve_json(args.report, report(args.runs))


if __name__ == "__main__":
    main()
