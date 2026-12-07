"""Reconstruct the last recorded routes of opening probes marked blocked."""

import argparse
import math
from pathlib import Path
import sys

from run_clearance_study import digest
from run_frontier_release_study import schedule as passage_schedule
from run_matched_vision_training import write_csv
from run_policy_goal_retention import read_json_lines
from summarize_repeat64 import read_runs


def replay(run, directory, geometry):
    from exploration_coordinator import GRID_RES, astar_grid
    from opening_probe import Opening, RETRY_MAX_ROUTE_M, probe_route
    from passage_information import restore_map

    trace = directory / "decisions.jsonl"
    events = read_json_lines(trace)
    starts, last_waypoint = {}, {}
    for event in events:
        kind = event["event"]
        key = (event.get("robot"), event.get("frontier_id"))
        if kind == "opening_probe_start":
            starts[key] = event
        elif kind == "waypoint_visibility" and key in starts:
            last_waypoint[key] = event
        elif kind == "opening_probe_end":
            start = starts.pop(key)
            last = last_waypoint.pop(key, None)
            if event["reason"] != "blocked":
                continue
            opening = Opening(tuple(start["gate"]), tuple(start["normal"]),
                              tuple(tuple(cell) for cell in start["stem"]))
            gate_col, gate_row = opening.gate
            grid, xs, ys = restore_map((last or start)["map"])
            gate_x, gate_y = float(xs[gate_col]), float(ys[gate_row])
            x, y = event["xy"]
            cell = (math.floor((x - xs[0] + GRID_RES / 2) / GRID_RES),
                    math.floor((y - ys[0] + GRID_RES / 2) / GRID_RES))
            grid = grid.copy()
            grid[cell[1], cell[0]] = 1
            route = probe_route(grid, cell, opening, astar_grid, GRID_RES, RETRY_MAX_ROUTE_M)
            route_m = (sum(math.dist(a, b) for a, b in zip(route, route[1:])) * GRID_RES
                       if route else None)
            at_divider = (opening.out == (0, -1)
                          and abs(gate_y - geometry["wall_y"]) <= GRID_RES + 0.05
                          and any(lo <= gate_x <= hi for lo, hi in geometry["openings"]))
            yield dict(environment_seed=run["environment_seed"], arm=run["case_label"],
                       robot=key[0], probe_id=key[1], trace_sha256=digest(trace),
                       start_s=start["elapsed_sim_s"], stop_s=event["elapsed_sim_s"],
                       last_map_age_s=event["elapsed_sim_s"] - (last or start)["elapsed_sim_s"],
                       gate_x=gate_x, gate_y=gate_y, normal_x=opening.out[0],
                       normal_y=opening.out[1], aligned_with_designated_divider=at_divider,
                       exit_x=x, exit_y=y, blocked_cells_on_stem=sum(grid[j, i] == 2 for i, j in opening.stem),
                       replanned_route_m_on_last_snapshot=route_m)


def blocked_evidence(events, directory):
    from exploration_coordinator import GRID_RES, astar_grid
    from opening_probe import Opening, RETRY_MAX_ROUTE_M, probe_route
    from passage_information import restore_map

    started, snapshots = {}, {}
    for event in events:
        kind = event["event"]
        key = event.get("robot"), event.get("frontier_id")
        if kind == "opening_probe_start":
            started[key] = event
        elif kind == "opening_probe_blocked_map":
            if key not in started or key in snapshots:
                raise ValueError(f"Blocked snapshot has no unique active probe in {directory}")
            snapshots[key] = event
        elif kind == "opening_probe_end":
            probe = started.pop(key)
            evidence = snapshots.pop(key, None)
            if (event["reason"] == "blocked") != (evidence is not None):
                raise ValueError(f"Blocked exit and map evidence differ in {directory}")
            if evidence is None:
                continue
            if event["control_stamp"] != evidence["control_stamp"]:
                raise ValueError(f"Blocked map is not from the terminating tick in {directory}")
            grid, xs, ys = restore_map(evidence["map"])
            start = tuple(evidence["origin_cell"])
            opening = Opening(tuple(probe["gate"]), tuple(probe["normal"]),
                              tuple(tuple(cell) for cell in probe["stem"]))
            gate_x, gate_y = opening.gate
            target_x, target_y = opening.stem[-1]
            crossed_plane = sum((v - g) * n for v, g, n in zip(start, opening.gate, opening.out)) >= 0
            if probe_route(grid, start, opening, astar_grid, GRID_RES, RETRY_MAX_ROUTE_M) is not None:
                raise ValueError(f"Blocked decision has an executable route in {directory}")
            occupied_stem = [(x, y) for x, y in opening.stem if grid[y, x] == 2]
            if grid[target_y, target_x] == 2:
                reason = "target_occupied"
            elif crossed_plane:
                reason = "no_route_after_gate"
            elif grid[gate_y, gate_x] != 1:
                reason = "gate_not_free"
            elif occupied_stem:
                reason = "stem_occupied"
            elif astar_grid(grid, start, opening.gate, avoid_occupied_corners=True):
                reason = "route_length_limit"
            else:
                reason = "no_known_approach"
            yield dict(robot=key[0], probe_id=key[1], probe_start_s=probe["elapsed_sim_s"],
                       stop_s=event["elapsed_sim_s"], clearance_m=evidence["clearance_m"],
                       exit_x=event["xy"][0], exit_y=event["xy"][1],
                       gate_x=float(xs[gate_x]), gate_y=float(ys[gate_y]),
                       gate_value=int(grid[gate_y, gate_x]),
                       target_value=int(grid[target_y, target_x]),
                       occupied_stem_cells=len(occupied_stem), failure=reason)
    if snapshots:
        raise ValueError(f"Unmatched blocked maps in {directory}")


def audit_blocked_maps(events, directory):
    from collections import Counter

    rows = list(blocked_evidence(events, directory))
    counts = Counter(row["failure"] for row in rows)
    return dict(blocked_probe_maps=len(rows), **{
        "blocked_" + reason: counts[reason] for reason in (
            "target_occupied", "no_route_after_gate", "gate_not_free", "stem_occupied",
            "route_length_limit", "no_known_approach")})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("archived_region_runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.ros_project / "turtlebot_ddpg/scripts/voronoi_exploration"))
    _, geometries = passage_schedule("formal")
    runs = list(read_runs(args.archived_region_runs, ("region_off", "region_on")))
    if len(runs) != 6:
        raise ValueError("Expected the complete archived region follow-up study")
    results = [row for run, directory in runs for row in replay(run, directory, geometries[run["scene"]])]
    if not results:
        raise ValueError("No blocked opening probes to replay")
    write_csv(args.output, results)


if __name__ == "__main__":
    main()
