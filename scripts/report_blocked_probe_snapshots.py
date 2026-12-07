"""Measure route loss and subsequent map changes after a cancelled opening probe."""

import argparse
import json
from pathlib import Path
import sys

from replay_blocked_opening_probes import blocked_evidence
from run_clearance_study import digest, preserve_json
from run_matched_vision_training import write_csv
from run_policy_goal_retention import read_json_lines
from run_wait_aligned_training import BLOCK_SNAPSHOT_STAGE, schedule
from summarize_repeat64 import read_runs


OBSERVATION_WINDOW_S = 4.0


def route_changes(run, directory):
    from exploration_coordinator import GRID_RES, astar_grid
    from opening_probe import Opening, RETRY_MAX_ROUTE_M, openings, probe_route
    from passage_information import restore_map

    trace = directory / "decisions.jsonl"
    events = read_json_lines(trace)
    probes = {item["frontier_id"]: item for item in events if item["event"] == "opening_probe_start"}
    snapshots = {item["frontier_id"]: item for item in events if item["event"] == "opening_probe_blocked_map"}
    for row in blocked_evidence(events, directory):
        probe = probes[row["probe_id"]]
        baseline = snapshots[row["probe_id"]]
        opening = Opening(tuple(probe["gate"]), tuple(probe["normal"]),
                          tuple(tuple(cell) for cell in probe["stem"]))
        start = tuple(baseline["origin_cell"])

        def route(grid, opening):
            grid = grid.copy()
            grid[start[1], start[0]] = 1
            return probe_route(grid, start, opening, astar_grid, GRID_RES, RETRY_MAX_ROUTE_M)

        blocked, _, _ = restore_map(baseline["map"])
        alternate = sum(route(blocked, candidate) is not None
                        for candidate in openings(blocked, start, GRID_RES, RETRY_MAX_ROUTE_M))
        earlier = [item for item in events if item["event"] == "waypoint_visibility"
                   and item["frontier_id"] == row["probe_id"]
                   and item["control_stamp"] < baseline["control_stamp"]]
        last_age, last_route = None, None
        if earlier:
            last = earlier[-1]
            previous, _, _ = restore_map(last["map"])
            last_age = baseline["control_stamp"] - last["control_stamp"]
            last_route = route(previous, opening) is not None
        checked = set()
        restored_delay = None
        for item in events:
            if item["event"] != "waypoint_visibility":
                continue
            stamp = item["control_stamp"]
            delay = stamp - baseline["control_stamp"]
            if not 0 < delay <= OBSERVATION_WINDOW_S or stamp in checked:
                continue
            checked.add(stamp)
            later, _, _ = restore_map(item["map"])
            if route(later, opening) is not None:
                restored_delay = delay
                break
        yield dict(repeat=run["repeat"], environment_seed=run["environment_seed"],
                   trace_sha256=digest(trace), **row, valid_on_previous_map=last_route,
                   previous_map_age_s=last_age, feasible_alternate_probes=alternate,
                   subsequent_map_ticks_checked=len(checked), route_restored_after_s=restored_delay)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.ros_project / "turtlebot_ddpg/scripts/voronoi_exploration"))
    manifest = args.runs / "experiment_manifest.json"
    expected = list(schedule(BLOCK_SNAPSHOT_STAGE))
    plan = json.loads(manifest.read_text())
    if plan["stage"] != BLOCK_SNAPSHOT_STAGE or plan["runs"] != expected:
        raise ValueError("Snapshot report requires the frozen opening-block snapshot experiment")
    accepted = list(read_runs(args.runs, [run["case_label"] for run in expected]))
    if len(accepted) != len(expected) or any(
            any(run[key] != value for key, value in specification.items())
            for (run, _), specification in zip(accepted, expected)):
        raise ValueError("Snapshot report requires every planned repeat and matching metadata")
    rows = [row for run, directory in accepted for row in route_changes(run, directory)]
    if len(rows) != sum(run["blocked_probe_maps"] for run, _ in accepted):
        raise ValueError("Archived blocked cases differ from the audited run markers")
    args.output.mkdir(parents=True, exist_ok=True)
    if rows:
        write_csv(args.output / "blocked_routes.csv", rows)
    preserve_json(args.output / "summary.json", dict(
        experiment_manifest_sha256=digest(manifest), observation_window_s=OBSERVATION_WINDOW_S,
        repeats=[dict(repeat=r["repeat"], coverage_pct=r["coverage_pct"],
                      first_crossing_s=r["first_crossing_s"],
                      opening_probe_starts=r["opening_probe_starts"],
                      blocked_probe_maps=r["blocked_probe_maps"]) for r, _ in accepted],
        classified_blockages=len(rows),
        restored_within_observation_window=sum(row["route_restored_after_s"] is not None for row in rows)))


if __name__ == "__main__":
    main()
