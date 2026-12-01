"""Locate divergence in repeated evaluations of the frozen 64-update policy."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
from statistics import mean

from run_clearance_study import digest, preserve_json
from run_frontier_release_study import schedule as passage_schedule
from run_matched_vision_training import csv_rows, run_name, write_csv
from run_policy_goal_retention import read_json_lines
from run_wait_aligned_training import schedule


def identify(run):
    return run["seed"], run["scene"], run["environment_seed"]


def read_runs(directory, case_labels):
    for marker in sorted(directory.glob("eval_*.complete.json")):
        record = json.loads(marker.read_text())
        run = record["result"]
        if run["case_label"] in case_labels:
            if marker.name != run_name(run) + ".complete.json":
                raise ValueError(f"Run marker differs from its metadata in {marker}")
            yield run, directory / record["directory"]


def opening_approach(samples, geometry, deadline):
    wall = geometry["wall_y"]
    openings = geometry["openings"]
    for row in samples:
        time = float(row["elapsed_sim_s"])
        if time > deadline:
            break
        positions = json.loads(row["robot_positions_json"])
        if any(wall <= y <= wall + 0.8 and
               any(left - 0.15 <= x <= right + 0.15 for left, right in openings)
               for x, y in positions.values()):
            return time
    return None


def decision_features(events, geometry, deadline):
    wall = geometry["wall_y"]
    assigns = {e["attempt_id"]: e for e in events if e["event"] == "assigned"}
    first_targets = {}
    for event in assigns.values():
        first_targets.setdefault(event["robot"], event["selected_xy"])
    far_goals = {i for i, e in assigns.items()
                 if e["selected_xy"][1] <= wall - 0.55 and e["elapsed_sim_s"] <= deadline}
    outcomes = Counter(e["outcome"] for e in events if e["event"] == "outcome"
                       and e["attempt_id"] in far_goals and e["elapsed_sim_s"] <= deadline)
    early_clear_waits = sum(
        e["event"] == "policy_wait" and e["elapsed_sim_s"] <= deadline
        and e["active_frontier_id"] is not None and not e["keep"]
        and e["goal_age_s"] is not None and e["goal_age_s"] < 3.0
        and e["clearance_m"] is not None and e["clearance_m"] > 0.25 for e in events)
    return dict(first_assigned_goal_xy_json=json.dumps(first_targets, sort_keys=True),
                far_goals_before_crossing=len(far_goals),
                first_far_goal_s=min((assigns[i]["elapsed_sim_s"] for i in far_goals), default=None),
                far_goal_waits_before_crossing=outcomes["wait"],
                far_goal_stuck_before_crossing=outcomes["stuck"],
                far_goal_blocked_before_crossing=outcomes["blocked"],
                early_clear_waits_before_crossing=early_clear_waits)


def analyse(run, directory, geometry, source):
    metrics = csv_rows(directory / "metrics.csv")
    events = read_json_lines(directory / "decisions.jsonl")
    first_crossing = run["first_crossing_s"]
    deadline = first_crossing if first_crossing is not None else run["horizon"]
    approach = opening_approach(metrics, geometry, deadline)
    gain_30s = None
    if first_crossing is not None:
        phase = "crossed_by_60s" if first_crossing <= 60.0 else "crossed_after_60s"
        cutoff = first_crossing + 30.0
        if cutoff <= run["horizon"]:
            at_cutoff = max(float(r["coverage_pct"]) for r in metrics if float(r["elapsed_sim_s"]) <= cutoff)
            gain_30s = at_cutoff - run["coverage_at_crossing_pct"]
    else:
        phase = "approached_no_crossing" if approach is not None else "no_recorded_approach"
    return dict(source=source, seed=run["seed"], scene=run["scene"], environment_seed=run["environment_seed"],
                repeat=run.get("repeat"), checkpoint_sha256=run["checkpoint_sha256"],
                coverage_mask_sha256=run["coverage_mask_sha256"], phase=phase,
                coverage_pct=run["coverage_pct"], first_approach_s=approach,
                first_crossing_s=first_crossing, robots_crossing=run["robots_crossing"],
                coverage_at_crossing_pct=run["coverage_at_crossing_pct"],
                first_30s_after_crossing_gain_pp=gain_30s,
                post_crossing_gain_pp=run["post_crossing_gain_pp"],
                time_to_90_s=run["time_to_90_s"], time_to_97_s=run["time_to_97_s"],
                reached_90_by_budget=(run["time_to_90_s"] is not None
                                      and run["time_to_90_s"] <= run["horizon"]),
                goals_reached=run["goals_reached"], goals_abandoned=run["goals_abandoned"],
                stuck_events=run["stuck_events"], **decision_features(events, geometry, deadline))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("original", type=Path)
    parser.add_argument("earlier_retest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    baseline = dict(original=args.original, earlier_retest=args.earlier_retest)
    manifest_path = args.runs / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    expected = {(identify(run), run["repeat"]): run for run in schedule("repeat64")}
    new_runs = list(read_runs(args.runs, ("repeat_1", "repeat_2")))
    if (manifest["runs"] != list(schedule("repeat64"))
            or len(new_runs) != len(expected)
            or {(identify(run), run["repeat"]) for run, _ in new_runs} != expected.keys()):
        raise ValueError("The completed runs differ from the frozen repeat plan")
    for run, _ in new_runs:
        if any(run[key] != value for key, value in expected[identify(run), run["repeat"]].items()):
            raise ValueError("An accepted repeat has different launch conditions")

    _, geometries = passage_schedule("formal")
    groups = defaultdict(list)
    for run, directory in new_runs:
        groups[identify(run)].append(analyse(run, directory, geometries[run["scene"]], "new_repeat"))
    for source, directory in baseline.items():
        prior = json.loads((directory / "experiment_manifest.json").read_text())
        if (prior["source_tree"] != manifest["source_tree"]
                or any(prior["inputs"][key] != manifest["inputs"][key] for key in ("ddpg", "rgb"))
                or any(prior["inputs"]["runtime_worlds"][scene] != manifest["inputs"]["runtime_worlds"][scene]
                       for _, scene, _ in groups)):
            raise ValueError(f"Source, model or evaluation geometry differs in {source}")
        historical = list(read_runs(directory, ("aligned_64",)))
        if len(historical) != len(groups) or {identify(run) for run, _ in historical} != groups.keys():
            raise ValueError(f"Missing or duplicate historical blocks in {source}")
        for run, raw in historical:
            groups[identify(run)].append(analyse(run, raw, geometries[run["scene"]], source))

    summary, rows = [], []
    for (seed, scene, environment), blocks in sorted(groups.items()):
        checkpoint = manifest["inputs"]["legacy"][str(seed)]
        if ({e["checkpoint_sha256"] for e in blocks} != {checkpoint}
                or len({e["coverage_mask_sha256"] for e in blocks}) != 1):
            raise ValueError(f"Checkpoint or coverage mask differs for seed {environment}")
        new = [r for r in blocks if r["source"] == "new_repeat"]
        coverage = [r["coverage_pct"] for r in blocks]
        initial_goals = [json.loads(r["first_assigned_goal_xy_json"]) for r in new]
        summary.append(dict(seed=seed, scene=scene, environment_seed=environment,
                            new_abs_difference_pp=abs(new[0]["coverage_pct"] - new[1]["coverage_pct"]),
                            new_initial_goals_differ=initial_goals[0] != initial_goals[1],
                            all_runs_mean_pct=mean(coverage), all_runs_min_pct=min(coverage),
                            all_runs_max_pct=max(coverage),
                            new_runs_crossing=sum(r["robots_crossing"] > 0 for r in new),
                            all_runs_crossing=sum(r["robots_crossing"] > 0 for r in blocks),
                            new_runs_90=sum(r["time_to_90_s"] is not None for r in new),
                            all_runs_90=sum(r["time_to_90_s"] is not None for r in blocks),
                            new_runs_90_by_budget=sum(r["reached_90_by_budget"] for r in new),
                            all_runs_90_by_budget=sum(r["reached_90_by_budget"] for r in blocks)))
        rows.extend(blocks)
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / "run_diagnostics.csv", rows)
    write_csv(args.output / "seed_blocks.csv", summary)
    preserve_json(args.output / "analysis_manifest.json", dict(
        new_manifest_sha256=digest(manifest_path),
        historical_manifest_sha256={label: digest(path / "experiment_manifest.json")
                                    for label, path in baseline.items()}))


if __name__ == "__main__":
    main()
