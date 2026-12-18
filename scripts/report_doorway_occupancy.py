"""Replay the exact LiDAR inputs used by the coordinator at a doorway veto."""

import argparse
import json
from pathlib import Path

import numpy as np

from run_clearance_study import digest, preserve_json
from run_policy_goal_retention import read_json_lines


def replay(scan_file, targets, arena, resolution, shape):
    from scan_mapping import clear_robot_footprints, update_grid_from_scan

    actual = np.zeros(shape, dtype=np.uint8)
    actual[[0, -1], :] = 2
    actual[:, [0, -1]] = 2
    endpoints = actual.copy()
    latest_target = max(targets)
    with scan_file.open() as stream:
        for index, line in enumerate(stream, 1):
            sample = json.loads(line)
            if sample["index"] != index:
                raise ValueError(f"Lost or reordered mapping input at scan {index}")
            stride = sample["stride"]
            # Reinsert skipped beams so the replay uses the original angular indices.
            ranges = np.full(len(sample["ranges"]) * stride, np.nan)
            ranges[::stride] = sample["ranges"]
            inputs = (sample["xy"], sample["yaw"], ranges, sample["angle_min"],
                      sample["angle_increment"], sample["range_min"], sample["range_max"],
                      arena, resolution)
            for grid, inflation in ((actual, sample["inflation"]), (endpoints, 0)):
                update_grid_from_scan(grid, *inputs, ray_stride=stride, inflation_cells=inflation)
                clear_robot_footprints(grid, sample["footprints"], arena, resolution,
                                       radius_cells=max(1, sample["inflation"]))
            if index in targets:
                yield index, actual.copy(), endpoints.copy()
            if index == latest_target:
                break


def assess(directory, geometry):
    from doorway_traversal import confirmed_exit_waypoint, recenter_approach
    from exploration_coordinator import Coordinator, GRID_RES, astar_grid, configure_world
    from passage_information import restore_map
    from waypoint_visibility import passage_clearance_grid

    configure_world("passage_audit")
    locate = Coordinator.__new__(Coordinator)._cell_index
    decisions = directory / "decisions.jsonl"
    scans = directory / "mapping_scans.jsonl"
    active, snapshots = {}, {}
    for event in read_json_lines(decisions):
        kind = event["event"]
        if kind == "door_attempt_start":
            active[event["robot"]] = event
        elif kind == "door_lane_recentred":
            active[event["robot"]] = dict(active[event["robot"]], gate_xy=event["gate_xy"],
                                           exit_xy=event["exit_xy"])
        elif kind == "door_exit_unconfirmed":
            saved, _, _ = restore_map(event["map"])
            snapshots.setdefault(event["mapping_scan_index"], []).append(
                (event, active[event["robot"]], saved))
        elif kind == "door_attempt_end":
            active.pop(event["robot"])

    results = []
    arena = geometry["arena"]
    if snapshots:
        shape = next(iter(snapshots.values()))[0][2].shape
        xs = arena[0] + (np.arange(shape[1]) + .5) * GRID_RES
        ys = arena[1] + (np.arange(shape[0]) + .5) * GRID_RES
        for index, actual, endpoints in replay(scans, snapshots, arena, GRID_RES, shape):
            for event, start, saved in snapshots[index]:
                if not np.array_equal(actual, saved):
                    raise ValueError(f"Recorded occupancy was not reproduced at scan {index}")
                origin, gate, normal, exit_point = map(
                    np.asarray, (event["xy"], start["gate_xy"], start["normal"], start["exit_xy"]))
                robot_cell = locate(*origin)
                padded = passage_clearance_grid(actual, robot_cell)
                endpoint_padded = passage_clearance_grid(endpoints, robot_cell)
                opening = next((pair for pair in geometry["openings"] if pair[0] <= gate[0] <= pair[1]), None)
                bounds = opening or (gate[0] - GRID_RES, gate[0] + GRID_RES)
                cells = [dict(x=round(float(x), 3), y=round(float(y), 3),
                              endpoint=int(endpoints[j, i]), mapping=int(actual[j, i]),
                              passage=int(padded[j, i]))
                         for j, y in enumerate(ys) if abs(y - geometry["wall_y"]) <= GRID_RES
                         for i, x in enumerate(xs) if bounds[0] - 1e-9 <= x <= bounds[1] + 1e-9]
                options = {}
                for label, grid in (("endpoints", endpoints), ("mapping", actual), ("passage", padded),
                                    ("endpoint_passage", endpoint_padded)):
                    waypoint = confirmed_exit_waypoint(grid, locate, origin, gate, normal, exit_point, GRID_RES)
                    options[label] = None if waypoint is None else waypoint.tolist()
                shift = recenter_approach(actual, padded, xs, ys, origin, gate, normal, locate,
                                          astar_grid, GRID_RES, lambda _: True)
                results.append(dict(robot=event["robot"], goal_id=event["goal_id"],
                                    phase=event["phase"], time_s=event["elapsed_sim_s"],
                                    visual_redirect=start["visual_redirect"], scan_index=index,
                                    physical_opening_x=opening, origin_xy=origin.tolist(),
                                    gate_xy=gate.tolist(), cells=cells, next_waypoints=options,
                                    supported_lane_ignoring_reservations=(
                                        None if shift is None else [v.tolist() for v in shift])))
        if len(results) != sum(map(len, snapshots.values())):
            raise ValueError("Mapping input ended before a recorded veto")
    return dict(decisions_sha256=digest(decisions), mapping_scans_sha256=digest(scans), vetoes=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    manifest = args.runs / "experiment_manifest.json"
    record = json.loads(manifest.read_text())
    results = []
    for run in record["runs"]:
        marker = args.runs / f"eval_{run['seed']}_{run['case_label']}_{run['environment_seed']}.complete.json"
        completed = json.loads(marker.read_text())
        geometry = record["historical_and_world_inputs"][run["scene"]]["geometry"]
        results.append(dict(seed=run["environment_seed"], arm=run["case_label"],
                            **assess(args.runs / completed["directory"], geometry)))
    preserve_json(args.output, dict(manifest_sha256=digest(manifest), results=results))


if __name__ == "__main__":
    main()
