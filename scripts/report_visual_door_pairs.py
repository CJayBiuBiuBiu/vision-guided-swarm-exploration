"""Link audited paired doorway trajectories to their visual assignments."""

import argparse
from bisect import bisect_right
from collections import Counter
import json
from pathlib import Path

from run_clearance_study import digest, preserve_json
from run_matched_vision_training import csv_rows, threshold_time
from run_policy_goal_retention import read_json_lines


def passage_crossings(rows, geometry):
    """Interpolate the wall crossing and require arrival 0.55 m beyond it."""
    wall = geometry["wall_y"]
    previous, candidates, stable_side, crossings = {}, {}, {}, []
    for row in rows:
        t = float(row["elapsed_sim_s"])
        for robot, (x, y) in json.loads(row["robot_positions_json"]).items():
            side = 1 if y >= wall else -1
            if abs(y - wall) >= 0.55 and robot not in stable_side:
                stable_side[robot] = side
            if robot in previous and robot in stable_side:
                px, py, pt = previous[robot]
                prior_side = 1 if py >= wall else -1
                if prior_side != side:
                    candidates.pop(robot, None)
                    if prior_side == stable_side[robot]:
                        fraction = (wall - py) / (y - py)
                        wall_x = px + fraction * (x - px)
                        for gate, (left, right) in enumerate(geometry["openings"]):
                            if left <= wall_x <= right:
                                candidates[robot] = dict(robot=robot, gate=gate,
                                                         direction="north_to_south" if prior_side > 0 else "south_to_north",
                                                         wall_time_s=pt + fraction * (t - pt), wall_x_m=wall_x)
                                break
                if abs(y - wall) >= 0.55 and side != stable_side[robot]:
                    if robot in candidates:
                        crossings.append(dict(candidates.pop(robot), far_side_time_s=t))
                    stable_side[robot] = side
            previous[robot] = x, y, t
    return crossings


def linked_assignments(events, crossings, horizon):
    pending, active, records = {}, {}, []
    for row in events:
        t = row.get("elapsed_sim_s", 0.0)
        if t > horizon:
            continue
        event, robot = row["event"], row.get("robot")
        if ((event == "gain_passage_decision" and row["preferred"] != row["selected"])
                or (event == "gain_inspection_result" and row["reason"] == "redirected")):
            pending[robot] = row["selected"]
        elif event == "assigned" and robot in pending:
            if row["selected_frontier_id"] != pending.pop(robot):
                raise ValueError("The issued goal differs from the visual selection")
            record = dict(attempt_id=row["attempt_id"], robot=robot, assigned_s=t, target_xy=row["selected_xy"])
            records.append(record)
            active[robot] = record
        elif robot in active and event == "policy_recheck_continue":
            active[robot]["last_recheck_reason"] = row["reason"]
            active[robot]["last_recheck_clearance_m"] = row["clearance_m"]
        elif robot in active and event == "outcome" and row["attempt_id"] == active[robot]["attempt_id"]:
            record = active.pop(robot)
            record.update(outcome=row["outcome"], outcome_s=t)
    for record in records:
        record["crossings"] = [crossing for crossing in crossings if crossing["robot"] == record["robot"]
                               and record["assigned_s"] <= crossing["wall_time_s"]
                               <= crossing["far_side_time_s"] <= record.get("outcome_s", horizon)]
    return records


def classify_targets(attempts, rows, geometry):
    """Compare the target side with the last sampled pose before assignment."""
    timings = [float(row["elapsed_sim_s"]) for row in rows]
    wall = geometry["wall_y"]
    for record in attempts:
        index = bisect_right(timings, record["assigned_s"]) - 1
        if index < 0:
            record["target_side"] = "unknown"
            continue
        y = json.loads(rows[index]["robot_positions_json"])[record["robot"]][1]
        side = 1 if y >= wall else -1
        signed_distance = side * (record["target_xy"][1] - wall)
        record.update(assignment_position_sample_s=timings[index], assignment_position_y_m=y,
                      target_side="same_side" if signed_distance >= 0 else
                      "opposite_within_0.55_m" if signed_distance > -0.55 else "far_side")


def summarize(directory, source):
    manifest_path = directory / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    matching = {}
    for stage in ("smoke", "confirmation"):
        archive_manifest = source / stage / "experiment_manifest.json"
        for name, evidence in manifest["historical_inputs"].items():
            if digest(archive_manifest) == evidence["manifest_sha256"]:
                matching[name] = json.loads(archive_manifest.read_text())["worlds"][name]["geometry"]
    summaries = []
    for run in manifest["runs"]:
        seed, condition, horizon = run["environment_seed"], run["case_label"], run["horizon"]
        marker = directory / f"eval_{run['seed']}_{condition}_{seed}.complete.json"
        record = json.loads(marker.read_text())
        result = record["result"]
        if (any(result[key] != value for key, value in run.items())
                or result["checkpoint_sha256"] != manifest["historical_inputs"][run["scene"]]["models"]["actor"]):
            raise ValueError(f"Audited trial fingerprint differs in {marker}")
        raw = directory / record["directory"]
        metrics = csv_rows(raw / "metrics.csv")
        rows = [row for row in metrics if float(row["elapsed_sim_s"]) <= horizon]
        if not rows or float(metrics[-1]["elapsed_sim_s"]) < horizon:
            raise ValueError(f"Incomplete trajectory in {raw}")
        last = rows[-1]
        crossings = passage_crossings(rows, matching[run["scene"]])
        attempts = linked_assignments(read_json_lines(raw / "decisions.jsonl"), crossings, horizon)
        classify_targets(attempts, rows, matching[run["scene"]])
        if (len(attempts) != result["redirects"]
                or sum(row.get("outcome") == "reached" for row in attempts) != result["redirects_reached"]):
            raise ValueError(f"Independent visual assignment audit differs in {raw}")
        summaries.append(dict(seed=seed, condition=condition, run=record["directory"], crossings=crossings,
                              first_crossing_s=result["first_crossing_s"], robots_crossing=result["robots_crossing"],
                              coverage_pct=float(last["coverage_pct"]), path_m=float(last["path_length_total_m"]),
                              stalls=int(last["stuck_events"]), near_clearance_entries=int(last["near_collision_events"]),
                              time_to_90_s=threshold_time(rows, 90), time_to_97_s=threshold_time(rows, 97),
                              visual_assignments=attempts,
                              altered_assignments_with_crossing=sum(bool(row["crossings"]) for row in attempts)))
    return dict(manifest_sha256=digest(manifest_path), runs=summaries)


def summarize_confirmation(directory):
    manifest_path = directory / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    cases = []
    for run in manifest["runs"]:
        if run["family"] != "door" or run["case_label"] != "registered":
            continue
        seed, horizon = run["environment_seed"], run["horizon"]
        marker = directory / f"eval_{run['seed']}_registered_{seed}.complete.json"
        result = json.loads(marker.read_text())
        if any(result["result"][key] != value for key, value in run.items()):
            raise ValueError(f"Confirmation trial differs in {marker}")
        path = directory / result["directory"]
        world = manifest["worlds"][run["scene"]]["geometry"]
        rows = [row for row in csv_rows(path / "metrics.csv") if float(row["elapsed_sim_s"]) <= horizon]
        attempts = linked_assignments(read_json_lines(path / "decisions.jsonl"),
                                      passage_crossings(rows, world), horizon)
        classify_targets(attempts, rows, world)
        cases.append(dict(seed=seed, directory=path.name, wall_y_m=world["wall_y"], assignments=attempts))
    cases.sort(key=lambda case: case["seed"])
    located = [(row, case["wall_y_m"]) for case in cases for row in case["assignments"]
               if row["target_side"] != "unknown"]
    all_attempts = [row for case in cases for row in case["assignments"]]
    return dict(
        manifest_sha256=digest(manifest_path), cases=cases,
        categories=dict(Counter(row["target_side"] for row in all_attempts)),
        outcomes=dict(Counter(row.get("outcome", "open") for row in all_attempts)),
        max_sample_age_s=max(row["assigned_s"] - row["assignment_position_sample_s"] for row, _ in located),
        min_pose_distance_from_wall_m=min(abs(row["assignment_position_y_m"] - wall) for row, wall in located),
        assignments_with_crossing=sum(bool(row["crossings"]) for row in all_attempts))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("report", type=Path)
    parser.add_argument("--source", type=Path, help="Historical visual study used by the matched retest")
    args = parser.parse_args()
    report = (summarize_confirmation(args.runs) if args.source is None else summarize(args.runs, args.source))
    preserve_json(args.report, report)


if __name__ == "__main__":
    main()
